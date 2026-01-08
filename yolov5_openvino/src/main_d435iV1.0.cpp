/*
 * @Description: 主程序：得到ProcessImage.cpp中的yolo检测结果，对球进行拟合，发布球的位置 
*/
#include "PCLFunction/R2Camera.hpp"
#include "rclcpp/rclcpp.hpp"
#include "Openvino/yolo_openvino.hpp"
#include "yolov5_openvino/msg/yoloimg.hpp"
#include "PCLFunction/pcl_function.hpp"
#include <sensor_msgs/image_encodings.hpp>
#include <pcl/segmentation/sac_segmentation.h> // SACSegmentation类头文件
#include <pcl/filters/extract_indices.h> // 提取索引头文件
#include <yaml-cpp/yaml.h>
#include "comlib_pkg/msg/chassis2_pc.hpp"
#include "yolov5_openvino/msg/granarystate.hpp"
#include "yolov5_openvino/msg/d435i_start.hpp"
// 参数文件路径三
std::string config_file_path = "/home/hust-robocon/Robocon/HUST_R3_ROS2/src/yolov5_openvino/config/vision_config.yaml";
const bool save_pic = false;
const bool ifprintfimg = true; // 是否打印图像
int pic_num = 115;

// 显示点云
const bool show_pointcloud = false; // 是否显示点云，用于观察点云的拟合效果
const bool debug_pointcloud = true; // 是否单步刷新点云
pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_org;   // 记录原始点云
pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_final; // 记录最后保存的点云
struct_ballparam ballparam_final; // 记录最后保存的球拟合结果
pcl::visualization::PCLVisualizer::Ptr cloud_viewer;

// * 调试选项
int mode = 0; // 0: 靜止快速 1：静止慢速 2：动态
int ballin_threshold = 10; // 球在框内的阈值
int ballout_threshold = 10; // 球不在框内的阈值
int ballchange_threshold = 10; // 球在框内的阈值


int tick_num = 0;
float fps = 0;
bool newimage = false;

// 从yolo接受到的图像和检测框
cv::Mat rgb_near;
cv::Mat depth_near;
std::vector<Object> objects_near;

// 从底盘接受到的信息
float ChassisPoseRead[3] = {0, 0, 0};
// 框的状态
int granary_state[5][4]; // 五个框，每个框的数据位分别是：数量 从下往上的球的种类：红，蓝，无
int granary_state_next[5][4]; // 可能将要变动的下一个状态
float granary_state_now[5][4] = {0}; // 当前帧的状态
int change_ticknum[5] = {0};
float granary_pos[5] = {10050-1500, 10050-750, 10050, 10050+750, 10050+1500}; // 五个框的位置 mm
float granary_threshold = 300; // 球在框位置位置的变动阈值 mm
// 当前帧得到的框内球的坐标
std::vector<std::vector<struct_ballparam>> ball_ingranary(5);
// 定义框内球的变动情况
enum ball_state
{
    no_change = 0,
    ball_in = 1,
    ball_out = 2,
    ball_change = 3,  // 和当前状态不同
};
// 接受图片和yolo检测框
void yoloCallback(const yolov5_openvino::msg::Yoloimg::ConstPtr& msg)
{
    newimage = true;
    rgb_near = cv_bridge::toCvCopy(msg->rgb_image, sensor_msgs::image_encodings::BGR8)->image;
    depth_near = cv_bridge::toCvCopy(msg->depth_image, sensor_msgs::image_encodings::MONO16)->image;
    objects_near.clear();
    ChassisPoseRead[0] = msg->pos_x;
    ChassisPoseRead[1] = msg->pos_y;
    ChassisPoseRead[2] = msg->pose;
    for(int i = 0; i < msg->label.size(); i++)
    {
        Object object;
        object.label = msg->label[i];
        object.probability = msg->probability[i];
        object.rect.x = msg->rect[i*4];
        object.rect.y = msg->rect[i*4+1];
        object.rect.width = msg->rect[i*4+2];
        object.rect.height = msg->rect[i*4+3];
        objects_near.push_back(object);
    }
}

//刷新一下image_count
int image_count = 0;// 图像计数
void D435iStartCallback(const yolov5_openvino::msg::D435iStart::ConstPtr& msg)
{
    if(msg->able == false)
        image_count = 0;
}

rclcpp::Node::SharedPtr node;
int main(int argc, char *argv[]) 
{
    // * 读取配置文件
    YAML::Node config_data = YAML::LoadFile(config_file_path);
    // * ROS相关
    rclcpp::init(argc, argv);
    node = rclcpp::Node::make_shared("yolov5_main");
    rclcpp::Subscription<yolov5_openvino::msg::Yoloimg>::SharedPtr yoloimageSub;
    // yolo回调
    yoloimageSub = node->create_subscription<yolov5_openvino::msg::Yoloimg>(
    "yolov5_openvino/yoloimageD435i", 
    1, 
    yoloCallback
    );
    auto MCTSAskSub = node->create_subscription<yolov5_openvino::msg::D435iStart>("D435iStart", 1, D435iStartCallback);
    auto granary_statePub = node->create_publisher<yolov5_openvino::msg::Granarystate>("granarystate", 1);

    if(mode == 0)
    {
        ballin_threshold = 2;
        ballout_threshold = 4;
        ballchange_threshold = 4;
    }

    if(mode == 1)
    {
        ballin_threshold = 5;
        ballout_threshold = 15;
        ballchange_threshold = 5;
    }
    if(mode == 2)
    {
        ballin_threshold = 15;
        ballout_threshold = 25;
        ballchange_threshold = 15;
    }

    char control = 0;
    auto Start = std::chrono::high_resolution_clock::now();
    while(control != 'q' && rclcpp::ok())
    {   
        rclcpp::spin_some(node);
        // 判断有新的图像进来，以免重复对一张图像处理
        if(!newimage) 
        {
            // std::cout<<"没有新的图像"<<std::endl;
            continue;
        }
        else 
        {
            newimage = false;
            image_count++;
            // std::cout<<"有新的图像"<<std::endl;
        }
        tick_num++;
        char tmp = get_char();
        control = tmp!=0?tmp:control;
        centers.clear();
        //-----------------------------------算球心坐标------------------------------------//

        for (const auto& object : objects_near) {
            if(object.label==3) continue; // 框
            // 估计球心坐标
            float object_edgelength = object.rect.width > object.rect.height ? object.rect.width : object.rect.height;
            float depth_estimate = 190.0 / (object_edgelength / intrinsics_d435i_rgb[0]);
            float ball_x = (object.rect.x + object_edgelength / 2 - intrinsics_d435i_rgb[2]) / intrinsics_d435i_rgb[0] * depth_estimate;
            float ball_y = (object.rect.y + object_edgelength / 2 - intrinsics_d435i_rgb[6]) / intrinsics_d435i_rgb[5] * depth_estimate;
            float ball_z = depth_estimate;
            // 外参转换
            float ball_x_robot = extrinsics_d435i_rgb[0] * ball_x + extrinsics_d435i_rgb[1] * ball_y + extrinsics_d435i_rgb[2] * ball_z + extrinsics_d435i_rgb[3];
            float ball_y_robot = extrinsics_d435i_rgb[4] * ball_x + extrinsics_d435i_rgb[5] * ball_y + extrinsics_d435i_rgb[6] * ball_z + extrinsics_d435i_rgb[7];
            float ball_z_robot = extrinsics_d435i_rgb[8] * ball_x + extrinsics_d435i_rgb[9] * ball_y + extrinsics_d435i_rgb[10] * ball_z + extrinsics_d435i_rgb[11];

            float ball_x_world = ball_x_robot * cos(ChassisPoseRead[2]) - ball_y_robot * sin(ChassisPoseRead[2]) + ChassisPoseRead[0];
            float ball_y_world = ball_x_robot * sin(ChassisPoseRead[2]) + ball_y_robot * cos(ChassisPoseRead[2]) + ChassisPoseRead[1];
            float ball_z_world = ball_z_robot;

            // 保存球心坐标
            struct_ballparam center;
            center.x = ball_x_world;
            center.y = ball_y_world;
            center.z = ball_z_world;
            center.id = object.label;
            centers.push_back(center);
        }

        // 将当前的所有球分配到五个框中或者不在框中
        for (int i = 0; i < 5; i++)
            ball_ingranary[i].clear();
        for (int i = 0; i < centers.size(); i++)
        {
            std::cout<<"球的坐标："<<centers[i].x<<"  ,  "<<centers[i].y<<"  ,  "<<centers[i].z<<std::endl;
            for (int j = 0; j < 5; j++)
            {
                if (fabs(centers[i].y - granary_pos[j]) < granary_threshold)// && fabs(centers[i].x) < 400)//! 
                // if (fabs(centers[i].y - granary_pos[j]) < granary_threshold && fabs(centers[i].x) < 400)//! 
                {
                    ball_ingranary[j].push_back(centers[i]); // 将匹配的球存进对应的框内
                    // centers.erase(centers.begin() + i); // 删除已经分配的球
                    break;
                }
            }
        }

        
        // 将ball_ingranary按照高度排序
        for (int i = 0; i < 5; i++) 
        {
            std::sort(ball_ingranary[i].begin(), ball_ingranary[i].end(), [](struct_ballparam a, struct_ballparam b) { return a.z < b.z; });
        }

        bool ifchanging = true; //状态是否和next相同
        // 改变框的状态
        for (int i = 0; i < 5;i++)
        {
            // 根据球的种类编码
            if(ball_ingranary[i].size() != 0) // 只记有球的框，防止看不到球而改变状态
            {
                granary_state_now[i][0] = ball_ingranary[i].size(); // now是当前一帧的情况
                for (int j = 0; j < ball_ingranary[i].size(); j++)
                {
                    granary_state_now[i][j+1] = ball_ingranary[i][j].id;
                }
                for(int j=ball_ingranary[i].size()+1; j<4; j++) // 将空余位补为0
                {
                    granary_state_now[i][j] = 0;
                }
            }
            if(ball_ingranary[i].size() == 0) // 没有框到球则将预期状态设为当前状态，防止改变
            {
                for (int j = 0; j < 4; j++)
                {
                    granary_state_next[i][j] = granary_state[i][j];
                }
            }
            // 和granary_state比较
            ball_state ballstate = no_change;
            int minnum = granary_state_now[i][0] < granary_state[i][0] ? granary_state_now[i][0] : granary_state[i][0];
            // 比较共有的几个球是否类型相同，不同则为change
            for (int j = 1; j < minnum; j++)
            {
                if (granary_state_now[i][j] != granary_state[i][j])
                {
                    ballstate = ball_change;
                    break;
                }
            }
            // 比较球的数量，判断是in或者out
            if (ballstate == no_change && granary_state_now[i][0] != granary_state[i][0])
            {
                if (granary_state_now[i][0] > granary_state[i][0])
                { 
                    ballstate = ball_in;
                }
                else
                {
                    ballstate = ball_out;
                }
            }

            // 更新状态
            switch (ballstate)
            {
            case no_change:
                for (int j = 0; j < 4; j++)
                {
                    granary_state_next[i][j] = granary_state_now[i][j];
                }
                change_ticknum[i] = 0;
                break;
            case ball_in:
                // 判断是否和next相同
                for (int j = 0; j < 4; j++)
                {
                    if(granary_state_next[i][j] != granary_state_now[i][j])
                    {
                        ifchanging = false;
                        granary_state_next[i][j] = granary_state_now[i][j];
                    }
                    if(ifchanging) change_ticknum[i]++;
                    else {
                        change_ticknum[i] = 0;
                    }
                    if(change_ticknum[i] >= ballin_threshold) // 15帧之后才认为是稳定的
                    {
                        for (int j = 0; j < 4; j++)
                        {
                            granary_state[i][j] = granary_state_next[i][j];
                        }
                        change_ticknum[i] = 0;
                    }
                }
                break;
            case ball_out:
                // 判断是否和next相同
                for (int j = 0; j < 4; j++)
                {
                    if(granary_state_next[i][j] != granary_state_now[i][j])
                    {
                        ifchanging = false;
                        granary_state_next[i][j] = granary_state_now[i][j];
                    }
                    if(ifchanging) change_ticknum[i]++;
                    else {
                        change_ticknum[i] = 0;
                    }
                }
                if(change_ticknum[i] >= ballchange_threshold) //! 15帧之后才认为是稳定的
                {
                    for (int j = 0; j < 4; j++)
                    {
                        granary_state[i][j] = granary_state_next[i][j];
                    }
                    change_ticknum[i] = 0;
                }
                break;

            case ball_change:
                // 判断是否和next相同
                for (int j = 0; j < 4; j++)
                {
                    if(granary_state_next[i][j] != granary_state_now[i][j])
                    {
                        ifchanging = false;
                        granary_state_next[i][j] = granary_state_now[i][j];
                    }
                    if(ifchanging) change_ticknum[i]++;
                    else {
                        change_ticknum[i] = 0;
                    }
                }
                if(change_ticknum[i] >= ballout_threshold) //! 5帧之后才认为是稳定的
                {
                    for (int j = 0; j < 4; j++)
                    {
                        granary_state[i][j] = granary_state_next[i][j];
                    }
                    change_ticknum[i] = 0;
                }
                break;
            }
        }


        // 打印一些图片
        if (ifprintfimg)
        {
            if (!rgb_near.empty())
                cv::imshow("kinect", rgb_near);
            else
                ;
            // std::cout << "rgb_near is empty" << std::endl;
            cv::waitKey(1);
        }

        std::cout << "************当前底盘位置：  ************" << std::endl;
        std::cout << " ( " << ChassisPoseRead[0] << " , " << ChassisPoseRead[1] << " , " << ChassisPoseRead[2] << " )" << std::endl;

        std::cout << "*************************************" << std::endl;
        std::cout << "************五个框的实际情况************" << std::endl;
        std::cout<<"第一个框：    "<< granary_state_now[0][0]<<"  ,  " << granary_state_now[0][1] << "  ,  " << granary_state_now[0][2] << "  ,  " << granary_state_now[0][3] << std::endl;
        std::cout<<"第二个框：    "<< granary_state_now[1][0]<<"  ,  " << granary_state_now[1][1] << "  ,  " << granary_state_now[1][2] << "  ,  " << granary_state_now[1][3] << std::endl;
        std::cout<<"第三个框：    "<< granary_state_now[2][0]<<"  ,  " << granary_state_now[2][1] << "  ,  " << granary_state_now[2][2] << "  ,  " << granary_state_now[2][3] << std::endl;
        std::cout<<"第四个框：    "<< granary_state_now[3][0]<<"  ,  " << granary_state_now[3][1] << "  ,  " << granary_state_now[3][2] << "  ,  " << granary_state_now[3][3] << std::endl; 
        std::cout<<"第五个框：    "<< granary_state_now[4][0]<<"  ,  " << granary_state_now[4][1] << "  ,  " << granary_state_now[4][2] << "  ,  " << granary_state_now[4][3] << std::endl;
        std::cout << "*************************************" << std::endl;

        std::cout << "************五个框的发布情况************" << std::endl;
        std::cout<<"第一个框：    "<< granary_state[0][0]<<"  ,  " << granary_state[0][1] << "  ,  " << granary_state[0][2] << "  ,  " << granary_state[0][3] << std::endl;
        std::cout<<"第二个框：    "<< granary_state[1][0]<<"  ,  " << granary_state[1][1] << "  ,  " << granary_state[1][2] << "  ,  " << granary_state[1][3] << std::endl;
        std::cout<<"第三个框：    "<< granary_state[2][0]<<"  ,  " << granary_state[2][1] << "  ,  " << granary_state[2][2] << "  ,  " << granary_state[2][3] << std::endl;
        std::cout<<"第四个框：    "<< granary_state[3][0]<<"  ,  " << granary_state[3][1] << "  ,  " << granary_state[3][2] << "  ,  " << granary_state[3][3] << std::endl; 
        std::cout<<"第五个框：    "<< granary_state[4][0]<<"  ,  " << granary_state[4][1] << "  ,  " << granary_state[4][2] << "  ,  " << granary_state[4][3] << std::endl;
        std::cout << "*************************************" << std::endl;

        auto End = std::chrono::high_resolution_clock::now();
        if(End - Start > std::chrono::seconds(1))
        {
            std::chrono::duration<double> diff = End-Start;
            fps = tick_num/diff.count();
            // std::cout<<"fps: "<<tick_num/diff.count()<<std::endl;
            Start = End;
            tick_num = 0;
        }
        // std::cout<<"******fps: "<<fps<<std::endl;
        // std::cout<<"******tick_num: "<<tick_num<<std::endl;

        if(image_count >= 5)
        {
            image_count = 0;
            auto msg = std::make_shared<yolov5_openvino::msg::Granarystate>();
            msg->granary.resize(15);
            for (int i = 0; i < 5;i++)
            {
                msg->granary[i*3] = granary_state[i][1] == 1? -1:granary_state[i][1];
                msg->granary[i * 3] = granary_state[i][1] == 2 ? 1 : msg->granary[i * 3];

                msg->granary[i*3+1] = granary_state[i][2] == 1? -1:granary_state[i][2];
                msg->granary[i*3+1] = granary_state[i][2] == 2? 1:msg->granary[i*3+1];

                msg->granary[i*3+2] = granary_state[i][3] == 1? -1:granary_state[i][3];
                msg->granary[i*3+2] = granary_state[i][3] == 2? 1:msg->granary[i*3+2];
            }
            granary_statePub->publish(*msg);
            std::cout << "**********已经发布当前状态**********" << std::endl;
        }
    }
        
    return 0;
}

char get_char()
{
    fd_set rfds;
    struct timeval tv;
    int ch = 0;
    FD_ZERO(&rfds);
    FD_SET(0, &rfds);
    tv.tv_sec = 0;
    tv.tv_usec = 5; 
    if (select(1, &rfds, NULL, NULL, &tv) > 0) 
    {
        ch = getchar(); 
    }
    return ch;
};
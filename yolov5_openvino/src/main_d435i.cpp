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
cv::Mat org_rgb;
std::vector<Object> objects_near;

// 从底盘接受到的信息
float ChassisPoseRead[3] = {0, 0, 0};
// 框的状态
int granary_state[5][4]; // 五个框，每个框的数据位分别是：数量 从下往上的球的种类：红，蓝，无
int granary_state_next[5][4]; // 可能将要变动的下一个状态
float granary_state_now[5][4] = {0}; // 当前帧的状态
int change_ticknum[5] = {0};
float granary_pos[5] = {10050-1500, 10050-750, 10050, 10050+750, 10050+1500}; // 五个框的位置 mm
// float granary_pos[5] = {8550, 9300, 10050, 10800, 11550}; // 五个框的位置 mm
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

struct granary_read
{
    int ballnum; // 框中球的数量
    cv::Rect granary_picpos; // 图像中的rect位置
    float granary_realpos[3]; // 世界坐标系下的位置
    float confidence;
};

// 根据框内的rgb值判断框内是否有球、是那种颜色的球。球的种类是红、蓝、紫
void detectBall(cv::Mat &image, cv::Rect &rect, int8_t &ball_color)
{
    const float count_threshold = 0.2;
    // 提取对应框的图像
    cv::Mat roi = image(rect);
    if(roi.empty())
    {
        ball_color = 0;
        return;
    }

    cv::Mat hsv;
    // 转换为hsv
    cv::cvtColor(roi, hsv, cv::COLOR_BGR2HSV);

    // 红色掩码
    cv::Mat red_mask1, red_mask2, red_mask;
    cv::inRange(hsv, cv::Scalar(0, 43, 46), cv::Scalar(10, 255, 255), red_mask1);
    cv::inRange(hsv, cv::Scalar(156, 43, 46), cv::Scalar(180, 255, 255), red_mask2);
    red_mask = red_mask1 | red_mask2;

    // 蓝色掩码
    cv::Mat blue_mask;
    cv::inRange(hsv, cv::Scalar(100, 43, 46), cv::Scalar(124, 255, 255), blue_mask);

    // 紫色掩码
    cv::Mat purple_mask;
    cv::inRange(hsv, cv::Scalar(125, 43, 46), cv::Scalar(155, 255, 255), purple_mask);

    // 判断球的颜色
    float purple_count = (float)cv::countNonZero(purple_mask) / roi.total() ;
    float blue_count = (float)cv::countNonZero(blue_mask) / roi.total() ;
    float red_count = (float)cv::countNonZero(red_mask) / roi.total() ;

    if(blue_count > red_count)
        ball_color = 1; 
    else
        ball_color = 2;

    // if(blue_count > count_threshold && blue_count > red_count)
    // {
    //     ball_color = 1;

    // }
    // else if(red_count > count_threshold && red_count > blue_count)
    // {
    //     ball_color = 2;
    // }
    // else
    // {
    //     ball_color = 0;
    // }
    // std::cout << red_count << std::endl;
}

float caculate_iou(cv::Rect rect1, cv::Rect rect2)
{
    int x1 = std::max(rect1.x, rect2.x);
    int y1 = std::max(rect1.y, rect2.y);
    int x2 = std::min(rect1.x + rect1.width, rect2.x + rect2.width);
    int y2 = std::min(rect1.y + rect1.height, rect2.y + rect2.height);
    int w = std::max(0, x2 - x1);
    int h = std::max(0, y2 - y1);
    float overlap = w * h;
    float iou = overlap / (rect1.width * rect1.height + rect2.width * rect2.height - overlap);
    return iou;
}

// 接受图片和yolo检测框
void yoloCallback(const yolov5_openvino::msg::Yoloimg::ConstPtr& msg)
{
    newimage = true;
    // 检查图像编码格式
    if (msg->rgb_image.encoding == sensor_msgs::image_encodings::BGR8)
        rgb_near = cv_bridge::toCvCopy(msg->rgb_image, sensor_msgs::image_encodings::BGR8)->image;
    if (msg->depth_image.encoding == sensor_msgs::image_encodings::MONO16)
        depth_near = cv_bridge::toCvCopy(msg->depth_image, sensor_msgs::image_encodings::MONO16)->image;
    if (msg->org_rgb_image.encoding == sensor_msgs::image_encodings::BGR8)
        org_rgb = cv_bridge::toCvCopy(msg->org_rgb_image, sensor_msgs::image_encodings::BGR8)->image;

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
        
        // 算球心坐标
        for (const auto& object : objects_near) {
            if(object.label>=3) continue; // 框
            if(object.rect.height / object.rect.width > 1.5 || object.rect.width / object.rect.height > 1.5) continue; // 高宽比 continue; // 高宽比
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
            center.rect = object.rect;
            centers.push_back(center);
        }

        // 清空框的状态
        granary_read GranaryState[5] = {0};
        // 算框位置
        std::vector<granary_read> GranaryState_tmp = {};
        for (const auto &object : objects_near)
        {
            if(object.label<3) continue; // 球
            // 估计深度
            float depth_estimate = 250.0 / (object.rect.width / intrinsics_d435i_rgb[0]);
            // 计算框中心的坐标
            float granary_x = (object.rect.x + object.rect.width / 2.0 - intrinsics_d435i_rgb[2]) / intrinsics_d435i_rgb[0] * depth_estimate;
            float granary_y = (object.rect.y + object.rect.height / 2.0 - intrinsics_d435i_rgb[6]) / intrinsics_d435i_rgb[5] * depth_estimate;
            float granary_z = depth_estimate;

            // 转换到机器人坐标系
            float granary_x_robot = extrinsics_d435i_rgb[0] * granary_x + extrinsics_d435i_rgb[1] * granary_y + extrinsics_d435i_rgb[2] * granary_z + extrinsics_d435i_rgb[3];
            float granary_y_robot = extrinsics_d435i_rgb[4] * granary_x + extrinsics_d435i_rgb[5] * granary_y + extrinsics_d435i_rgb[6] * granary_z + extrinsics_d435i_rgb[7];
            float granary_z_robot = extrinsics_d435i_rgb[8] * granary_x + extrinsics_d435i_rgb[9] * granary_y + extrinsics_d435i_rgb[10] * granary_z + extrinsics_d435i_rgb[11];
            // 转换到世界坐标系
            float granary_x_world = granary_x_robot * cos(ChassisPoseRead[2]) - granary_y_robot * sin(ChassisPoseRead[2]) + ChassisPoseRead[0];
            float granary_y_world = granary_x_robot * sin(ChassisPoseRead[2]) + granary_y_robot * cos(ChassisPoseRead[2]) + ChassisPoseRead[1];
            float granary_z_world = granary_z_robot;

            granary_read granary_read_tmp;
            granary_read_tmp.ballnum = object.label - 3;
            granary_read_tmp.granary_picpos = object.rect;
            granary_read_tmp.granary_realpos[0] = granary_x_world;
            granary_read_tmp.granary_realpos[1] = granary_y_world;
            granary_read_tmp.granary_realpos[2] = granary_z_world;
            granary_read_tmp.confidence = object.probability;
            if((float)granary_read_tmp.granary_picpos.height / (float)granary_read_tmp.granary_picpos.width > 1.5)
            GranaryState_tmp.push_back(granary_read_tmp);
        }

        std::cout<<"************1. 得到的框的状态**** ********"<<std::endl;
        for (int i = 0; i < GranaryState_tmp.size();i++)
        {
            std::cout<<"第"<<i<<"个框：  "<<GranaryState_tmp[i].granary_realpos[0]<<"  ,  "<<GranaryState_tmp[i].granary_realpos[1]<<"  ,  "<<GranaryState_tmp[i].granary_realpos[2]<<"  ,  "<<GranaryState_tmp[i].confidence<<"  ,  "<<GranaryState_tmp[i].ballnum<<std::endl;
        }
        std::cout<<"***************************************"<<std::endl;

        // 存储框的信息
        //! 考虑距离比较远的时候，角度误差影响很大，考虑其他分配方法
        if(GranaryState_tmp.size() == 5)
        {
            // 按rect的x像素值排序
            std::sort(GranaryState_tmp.begin(), GranaryState_tmp.end(), [](granary_read a, granary_read b) { return a.granary_picpos.x < b.granary_picpos.x; });
            for (int i = 0; i < 5; i++)
            {
                GranaryState[i] = GranaryState_tmp[i];
            }
        }
        
        else
        {
            // 考虑到距离比较近的时候，角度误差影响小
            for (int i = 0; i < GranaryState_tmp.size();i++)
            {
                for (int j = 0; j < 5; j++)
                {
                    if(fabs(GranaryState_tmp[i].granary_realpos[1] - granary_pos[j]) < granary_threshold)
                    {
                        if(GranaryState[j].confidence < 0.1f) GranaryState[j] = GranaryState_tmp[i]; // 如果检测出重复的框，将其置为不可信 //! 或者留最多球的框
                        else
                            {
                                GranaryState[j].confidence = 0.0f;
                                GranaryState[j].ballnum = 0;
                            }
                    }
                }
            }
        }

        // 打印框的信息
        std::cout<<"**********2. 分配后瞬时框的情况**********"<<std::endl;
        for (int i = 0; i < 5;i++)
        {   
            std::cout<<"第"<<i<<"个框：  "<<GranaryState[i].granary_realpos[0]<<"  ,  "<<GranaryState[i].granary_realpos[1]<<"  ,  "<<GranaryState[i].granary_realpos[2]<<"  ,  "<<GranaryState[i].confidence<<"  ,  "<<GranaryState[i].ballnum<<std::endl;
        }
        std::cout<<"**************************************"<<std::endl;
        
        //! 距离远的时候采用与框的IOU?
        //! 筛选一下可能的敌方球 平均位置？
        // 将当前的所有球分配到五个框中或者不在框中
        std::cout<<"*****************3. yolo球检测后瞬时球的状态*****************"<<std::endl;
        for (int i = 0; i < 5; i++)
            ball_ingranary[i].clear();
        for (int i = 0; i < centers.size(); i++)
        {
            std::cout<<"球的坐标："<<centers[i].x<<"  ,  "<<centers[i].y<<"  ,  "<<centers[i].z<<"  ,  "<<(int)centers[i].id<<std::endl;
            for (int j = 0; j < 5; j++)
            {
                if (fabs(centers[i].y - granary_pos[j]) < granary_threshold)// && fabs(centers[i].x) < 400)//!  //! 是否要利用检测框的信息？
                // if (fabs(centers[i].y - granary_pos[j]) < granary_threshold && fabs(centers[i].x) < 400)//! 
                {
                    ball_ingranary[j].push_back(centers[i]); // 将匹配的球存进对应的框内
                    // centers.erase(centers.begin() + i); // 删除已经分配的球
                    break;
                }
            }
        }
        std::cout<<"**********************************************************"<<std::endl;

        
        // 将ball_ingranary按照高度排序
        for (int i = 0; i < 5; i++) 
        {
            std::sort(ball_ingranary[i].begin(), ball_ingranary[i].end(), [](struct_ballparam a, struct_ballparam b) { return a.z < b.z; });
        }

        std::cout<<"*********4. 排序后瞬时框内球的状态*********"<<std::endl;
        for (int i = 0; i < 5;i++)
        {
            std::cout << "第" << i << "个框：" << ball_ingranary[i].size()<< "  ,  ";
            for (int j = 0; j < ball_ingranary[i].size(); j++)
            {
                std::cout << (int)ball_ingranary[i][j].id << "  ,  ";
            }
            std::cout << std::endl;
        }
        std::cout << "*********************************************" << std::endl;

        // 检查框的状态
        for (int i = 0; i < 5;i++)
        {
            // 如果分类检测出来的球的数量多于识别的数量，根据上下两个框的距离来判断是否删除最上面的框
            if(GranaryState[i].confidence > 0.5f) // 如果框是可信的
            {
                if(ball_ingranary[i].size() > GranaryState[i].ballnum)  // 如果检测出来的球的数量多于识别的数量
                {
                    std::cout<<"********5. 检测是否有错检的球*********"<<std::endl;
                    // 如果多于yolo直接识别的数量，考虑是把对面还未放入的球当作了框中的球 
                    for (int j = 0; j < ball_ingranary[i].size();j++)
                    {
                        // 计算前后球的框和球框的框在图像上x方向上的交叉度(如果是在同一个框内，图像上x方向应类似)
                        float x_cross_start = ball_ingranary[i][j].rect.x > GranaryState[i].granary_picpos.x ? ball_ingranary[i][j].rect.x : GranaryState[i].granary_picpos.x ;
                        float x_cross_end = ball_ingranary[i][j].rect.x + ball_ingranary[i][j].rect.width < GranaryState[i].granary_picpos.x + GranaryState[i].granary_picpos.width ? ball_ingranary[i][j].rect.x + ball_ingranary[i][j].rect.width : GranaryState[i].granary_picpos.x + GranaryState[i].granary_picpos.width;
                        float x_cross = x_cross_end - x_cross_start > 0 ? x_cross_end - x_cross_start : 0;
                        float y_cross_start = ball_ingranary[i][j].rect.y > GranaryState[i].granary_picpos.y ? ball_ingranary[i][j].rect.y : GranaryState[i].granary_picpos.y ;
                        float y_cross_end = ball_ingranary[i][j].rect.y + ball_ingranary[i][j].rect.height < GranaryState[i].granary_picpos.y + GranaryState[i].granary_picpos.height ? ball_ingranary[i][j].rect.y + ball_ingranary[i][j].rect.height : GranaryState[i].granary_picpos.y + GranaryState[i].granary_picpos.height;
                        float y_cross = y_cross_end - y_cross_start > 0 ? y_cross_end - y_cross_start : 0;
                        std::cout << "x_cross:  " << x_cross << "y_cross:  " << y_cross << std::endl;
                        if (x_cross / ball_ingranary[i][j].rect.width < 0.5 || y_cross / ball_ingranary[i][j].rect.height < 0.5) // 如果交叉度小于0.5，说明是其他框的球
                        {
                            ball_ingranary[i].erase(ball_ingranary[i].begin() + j);
                            j--;
                        }

                    }   
                }

                // 如果分类检测出来的球的数量少于识别的数量，需要额外检测yolo可能没有框出来的球
                // 此时可以信任 框大致是准的
                if(ball_ingranary[i].size() < GranaryState[i].ballnum)
                {
                    std::cout<<"********6. 检测是否有漏检的球*********"<<std::endl;
                    // 从上往下得到预期框的位置
                    cv::Rect rect_ref[3];
                    int missing_ballnum = 0b000;
                    for (int j = 0; j < GranaryState[i].ballnum; j++)
                    {
                        rect_ref[j].x = GranaryState[i].granary_picpos.x;
                        if(rect_ref[j].x < 0)
                            rect_ref[j].x = 0;
                        rect_ref[j].y = GranaryState[i].granary_picpos.y + GranaryState[i].granary_picpos.height / GranaryState[i].ballnum * (GranaryState[i].ballnum - j - 1);
                        rect_ref[j].width = GranaryState[i].granary_picpos.width;
                        rect_ref[j].height = GranaryState[i].granary_picpos.height / GranaryState[i].ballnum;
                        // std::cout<<"预期框的位置： "<<rect_ref[j].x<<"  ,  "<<rect_ref[j].y<<"  ,  "<<rect_ref[j].width<<"  ,  "<<rect_ref[j].height<<std::endl;
                        // 将预期框的位置与实际检测到的球框进行IOU匹配，得到缺失的未检测到的框
                        for (int k = 0; k < ball_ingranary[i].size(); k++)
                        {
                            cv::Rect rect_ball;
                            float iou = caculate_iou(rect_ref[j], ball_ingranary[i][k].rect);
                            std::cout<<"第"<<i<<"个球框中"<<"第"<<j<<"个框和第"<<k<<"个球的IOU："<<iou<<std::endl;
                            if(iou > 0.35)
                            {
                                missing_ballnum = missing_ballnum | (1 << j); 
                                break;
                            }
                        }
                    }
                    // 为0的位表示检测缺失
                    // 检测缺失的球
                    for (int k = 0;k<GranaryState[i].ballnum;k++)
                    {
                        if((missing_ballnum & (1 << k)) == 0)
                        {
                            std::cout<<"第"<<i<<"个框中的第"<<k<<"个球缺失"<<std::endl;
                            struct_ballparam ball;
                            detectBall(org_rgb, rect_ref[k], ball.id);
                            ball.probability = 1.0;
                            // 首先看是否有检测框相交
                            for(int i=0;i<centers.size();i++)
                            {
                                if(caculate_iou(centers[i].rect, rect_ref[k]) > 0.3)
                                {
                                    ball = centers[i];
                                    break;
                                }
                            }
                            std::cout<<"新增第"<<i<<"个框中的第"<<k<<"个球的颜色："<<(int)ball.id<<std::endl;
                            
                            //! 没有给位置赋值
                            // 插入ball_ingranary中，注意后面的往后移一位
                            ball_ingranary[i].insert(ball_ingranary[i].begin() + k, ball);
                        }
                    }
                }
                std::cout<<"**************************************"<<std::endl;
            }
        }

        bool ifchanging = true; // 状态是否和next相同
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
            // std::cout << "**********已经发布当前状态**********" << std::endl;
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
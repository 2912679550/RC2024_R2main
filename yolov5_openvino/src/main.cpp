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


// 参数文件路径三
std::string config_file_path = "/home/hust-robocon/Robocon/HUST_R3_ROS2/src/yolov5_openvino/config/vision_config.yaml";
const bool save_pic = false;
const bool ifprintfimg = true; // 是否打印图像
int pic_num = 115;

// * 调试选项
// const float filter_minz = 20;ballparam_final
// const float filter_maxz = 110; // 直通滤波的高度
// 近场相机和远场相机的频率
int picnum_now = 0; // 记录当前周期内的图像数量
int picnum_max = 10; // 记录当前周期内的最大图像数量
int target_label = 0; // 目标球的标签
bool save_pointcloud__flag = false;
int pointclouds_num = 0;

int tick_num = 0;
float fps = 0;
bool newboxes = false; // 有新的带框的图像
bool newimage = false; // 有新的不带框的图像
// 从底盘接受到的信息
float ChassisPoseRead[3] = {0, 0, 0};

std::vector<Object> objects_near;
std::vector<Objectbine> objects_combine;

cv::Mat rgb_near;
cv::Mat depth_near;

// 调试参数
float ransac_tre;
int ransac_tre_1000 = 500;
int method;
int meanK;
float point_tre;
int MaxIterations;

void yoloCallback(const yolov5_openvino::msg::Yoloimg::ConstPtr& msg)
{
    ChassisPoseRead[0] = msg->pos_x;
    ChassisPoseRead[1] = msg->pos_y;
    ChassisPoseRead[2] = msg->pose;
    if(msg->label[0] != 99)
    {
        newboxes = true;
        rgb_near = cv_bridge::toCvCopy(msg->rgb_image, sensor_msgs::image_encodings::BGR8)->image;
        depth_near = cv_bridge::toCvCopy(msg->depth_image, sensor_msgs::image_encodings::MONO16)->image;
        objects_near.clear();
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
    else
    {
        newimage = true;
        rgb_near = cv_bridge::toCvCopy(msg->rgb_image, sensor_msgs::image_encodings::BGR8)->image;
        depth_near = cv_bridge::toCvCopy(msg->depth_image, sensor_msgs::image_encodings::MONO16)->image;
    }

}

rclcpp::Node::SharedPtr node;
int main(int argc, char *argv[]) {
    // * 读取配置文件
    YAML::Node config_data = YAML::LoadFile(config_file_path);
    float Iou_threshold = config_data["Iou_threshold"].as<float>();
    float ransac_tre = config_data["ransac_tre"].as<float>();
    int method = config_data["method"].as<int>();
    int meanK = config_data["meanK"].as<int>();
    float point_tre = config_data["point_tre"].as<float>();
    int MaxIterations = config_data["MaxIterations"].as<float>();
    int stride = config_data["stride"].as<int>();
    

    // * ROS相关
    rclcpp::init(argc, argv);
    node = rclcpp::Node::make_shared("yolov5_main");
    sleep(5);

    rclcpp::Publisher<yolov5_openvino::msg::Ballpos>::SharedPtr BallposPub;
    rclcpp::Subscription<yolov5_openvino::msg::Yoloimg>::SharedPtr yoloimageSub;

    yoloimageSub = node->create_subscription<yolov5_openvino::msg::Yoloimg>(
    "yolov5_openvino/yoloimage", 
    1, 
    yoloCallback
    );

    BallposPub = node->create_publisher<yolov5_openvino::msg::Ballpos>(YoloPosCH, 1);
    // PCL的一些函数类
    PCLFuction pcl_function(false,false);

    char control = 0;
    auto Start = std::chrono::high_resolution_clock::now();

    cv::namedWindow("kinect", 1);
    cv::createTrackbar("ransac内点距离阈值", "kinect", &ransac_tre_1000, 2000);
    cv::createTrackbar("迭代次数", "kinect", &MaxIterations, 2000);
    while(control != 'q' && rclcpp::ok())
    {   
        rclcpp::spin_some(node);
        if(newimage){
            cv::imshow("kinect", rgb_near);
            cv::waitKey(1);
            newimage = false;
            continue;
        }
        // 判断有新的图像进来，以免重复对一张图像处理
        if(!newboxes) 
        {
            // std::cout<<"没有新的图像"<<std::endl;
            continue;
        }
        else 
        {
            newboxes = false;
            // std::cout<<"有新的图像"<<std::endl;
        }
        tick_num++;
        char tmp = get_char();
        control = tmp!=0?tmp:control;
        // 每次循环清空数据
        centers.clear();
        angles.clear();
        dists.clear();

        //-----------------------------------算球心坐标------------------------------------//
        // 遍历每个框
        pcl::PointXYZ point;
        pcl::PointXYZ point_temp;
        // 计算object_combine
        objects_combine.clear();
        Object object_last;
        bool hascombine = false;
        
        // 判断一遍每个球的点云是否与其他点云遮挡太严重
        for (int i = 0; i < objects_near.size(); i++) {
            for (int j = i + 1; j < objects_near.size(); j++) {
                if(pcl_function.calculate_iou(objects_near[i], objects_near[j]) > Iou_threshold){
                    hascombine = true;

                    // 重叠部分的框
                    Objectbine object_temp;
                    object_temp.label = objects_near[i].label;
                    object_temp.probability = objects_near[i].probability;
                    object_temp.rect.x = std::max(objects_near[i].rect.x, objects_near[j].rect.x);
                    object_temp.rect.y = std::max(objects_near[i].rect.y, objects_near[j].rect.y);
                    object_temp.rect.width = std::min(objects_near[i].rect.x + objects_near[i].rect.width, objects_near[j].rect.x + objects_near[j].rect.width) - object_temp.rect.x;
                    object_temp.rect.height = std::min(objects_near[i].rect.y + objects_near[i].rect.height, objects_near[j].rect.y + objects_near[j].rect.height) - object_temp.rect.y;
                    
                    // 重叠中心
                    int combine_x = object_temp.rect.x + object_temp.rect.width / 2;
                    int combine_y = object_temp.rect.y + object_temp.rect.height / 2;
                    float combine_depth = pcl_function.calculate_depth(depth_near, combine_x, combine_y, 3);
                    object_temp.depth = combine_depth;
                    objects_combine.push_back(object_temp);
                    // 将object_temp画在图上，并标出IOU值与深度值
                    cv::rectangle(rgb_near, cv::Rect(object_temp.rect.x, object_temp.rect.y, object_temp.rect.width, object_temp.rect.height), cv::Scalar(255, 255, 0), 2);
                    cv::putText(rgb_near, std::to_string(pcl_function.calculate_iou(objects_near[i], objects_near[j])), cv::Point(object_temp.rect.x, object_temp.rect.y), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 0), 2);
                    cv::putText(rgb_near, std::to_string(combine_depth), cv::Point(object_temp.rect.x, object_temp.rect.y + 20), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 0), 2);
                }
            }
        }
        
        // 计算球心
        
        for (const auto& object : objects_near) {
            // * 获得点云
            pcl_function.cloud->clear();
            int getball_pointnum = 0; // 大于阈值的点数
            int point_num = 0; // 降采样后的框内的点云数量
            int yolo_centerX = object.rect.x + object.rect.width / 2; // 球框中心
            int yolo_centerY = object.rect.y + object.rect.height / 2;
            int yolo_radius = std::min(object.rect.width, object.rect.height) / 2;
            float current_depth = pcl_function.calculate_depth(depth_near, yolo_centerX, yolo_centerY, 3);
            int stride = object.rect.width * object.rect.height / 8000 + 1 > 8000? 8000:object.rect.width * object.rect.height / 8000 + 1 ; // 每个框都保存8000个点云
            // 将框中心的深度显示出来
            cv::putText(rgb_near, std::to_string(current_depth), cv::Point(object.rect.x, object.rect.y + object.rect.height), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 1);

            for(int i = object.rect.x ; i < object.rect.x +  object.rect.width; i = i+stride){
                for(int j = object.rect.y ; j < object.rect.y +  object.rect.height; j = j+stride){
                    if ((i - yolo_centerX) * (i - yolo_centerX) + (j - yolo_centerY) * (j - yolo_centerY) <= yolo_radius * yolo_radius) {
                        // 若点云在object_combine中，则不加入这部分点云
                        bool flag = false;
                        if (hascombine){
                            for (const auto& object_combine : objects_combine) {
                                // 在框中并且被遮挡的情况
                                if(current_depth > object_combine.depth && i >= object_combine.rect.x && i <= object_combine.rect.x + object_combine.rect.width && j >= object_combine.rect.y && j <= object_combine.rect.y + object_combine.rect.height){
                                    flag = true;
                                    break;
                                }
                            }
                        }
                        if(flag) continue;
                        uint16_t tmp= depth_near.at<uint16_t>(j, i); //注意(j, i)和Point<i, j>等效
                        if(tmp !=  0){        
                            // 内参转换
                            point_temp.z = tmp;
                            point_temp.x = (i - intrinsics_near_rgb[2]) / intrinsics_near_rgb[0] * point_temp.z;
                            point_temp.y = (j - intrinsics_near_rgb[6]) / intrinsics_near_rgb[5] * point_temp.z;
                            // 外参转换
                            point.x = extrinsics_near_rgb[0] * point_temp.x + extrinsics_near_rgb[1] * point_temp.y + extrinsics_near_rgb[2] * point_temp.z + extrinsics_near_rgb[3];
                            point.y = extrinsics_near_rgb[4] * point_temp.x + extrinsics_near_rgb[5] * point_temp.y + extrinsics_near_rgb[6] * point_temp.z + extrinsics_near_rgb[7];
                            point.z = extrinsics_near_rgb[8] * point_temp.x + extrinsics_near_rgb[9] * point_temp.y + extrinsics_near_rgb[10] * point_temp.z + extrinsics_near_rgb[11];
                            pcl_function.cloud->push_back(point);
                            // pcl_function.cloud->push_back(point_temp);
                            point_num++;
                        }
                    }
                }
            }
            
            // * 点云聚类
            // pcl_function.curvature_cluster(pcl_function.cloud, false, false);
            // pcl_function.euclidean_cluster(pcl_function.cloud, false, false);

            // * 删除超出z阈值的点云
            // int  z_num= 0;
            // for(int i = 0;i < pcl_function.cloud->size() ; i++){
            //     // if (pcl_function.cloud->points[i].z > z_max) z_max = pcl_function.cloud->points[i].z;
            //     if(pcl_function.cloud->points[i].z > filter_maxz || pcl_function.cloud->points[i].z < filter_minz){
            //         pcl_function.cloud->points.erase(pcl_function.cloud->points.begin() + i);
            //         i--;
            //         z_num++;
            //     }
            // }
            // std::cout << "z_max: " << z_max << std::endl;

            // 创建SACSegmentation对象
            pcl::SACSegmentation<pcl::PointXYZ> seg;
            pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
            pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);

            

            // 执行拟合,通过config_data选择具体方法
            struct_ballparam ballparam; //拟合获得的数据，包括球心和半径
            struct_ballparam center;


            
                float depth_estimate = 0;
                float ball_x = 0;   
                float ball_y = 0;
                float ball_z = 0;
                float ball_x_robot = 0;
                float ball_y_robot = 0;
                float ball_z_robot = 0;
                switch (method)
                {
                case 1:
                    // if(pcl_function.cloud->size() > point_tre)
                    
                    
                    if(pcl_function.cloud->size()>=point_tre) ballparam = pcl_function.sac_ransac_ball(pcl_function.cloud, false, false, ransac_tre, MaxIterations, meanK);
                    
                    if (ballparam.r < 40 || ballparam.r > 140 || pcl_function.cloud->size()<point_tre)
                    {
                    // 点云的数量太少
                    // if(pcl_function.cloud->size() <= point_tre || ballparam.r < 20 || ballparam.r > 160)
                    // {
                        // if(pcl_function.cloud->size() <= point_tre || ballparam.r < 60 || ballparam.r > 120){
                        // if(pcl_function.cloud->size() <= point_tre || ballparam.r < 40 || ballparam.r > 150 || ballparam.z < 40 || ballparam.z > 150){
                        depth_estimate = 190.0 / (object.rect.width / intrinsics_near_rgb[0]);
                        ball_x = (object.rect.x + object.rect.width / 2 - intrinsics_near_rgb[2]) / intrinsics_near_rgb[0] * depth_estimate;
                        ball_y = (object.rect.y + object.rect.width / 2 - intrinsics_near_rgb[6]) / intrinsics_near_rgb[5] * depth_estimate;
                        ball_z = depth_estimate;
                        ball_x_robot = extrinsics_near_rgb[0] * ball_x + extrinsics_near_rgb[1] * ball_y + extrinsics_near_rgb[2] * ball_z + extrinsics_near_rgb[3];
                        ball_y_robot = extrinsics_near_rgb[4] * ball_x + extrinsics_near_rgb[5] * ball_y + extrinsics_near_rgb[6] * ball_z + extrinsics_near_rgb[7];
                        ball_z_robot = extrinsics_near_rgb[8] * ball_x + extrinsics_near_rgb[9] * ball_y + extrinsics_near_rgb[10] * ball_z + extrinsics_near_rgb[11];
                        ballparam.x = ball_x_robot;
                        ballparam.y = ball_y_robot;
                        ballparam.z = ball_z_robot;
                        ballparam.r = 95;
                        // }
                    }
                    break;
                case 2:
                    ballparam = pcl_function.con_leasts_ball(pcl_function.cloud, false, true);
                    break;
                case 3:
                    ballparam = pcl_function.least_squares_ball(pcl_function.cloud, false, true);
                    break;
                case 4:
                    depth_estimate = 190.0 / (object.rect.width / intrinsics_near_rgb[0]);
                    ball_x = (object.rect.x + object.rect.width / 2 - intrinsics_near_rgb[2]) / intrinsics_near_rgb[0] * depth_estimate;
                    ball_y = (object.rect.y + object.rect.width / 2 - intrinsics_near_rgb[6]) / intrinsics_near_rgb[5] * depth_estimate;
                    ball_z = depth_estimate;
                    ball_x_robot = extrinsics_near_rgb[0] * ball_x + extrinsics_near_rgb[1] * ball_y + extrinsics_near_rgb[2] * ball_z + extrinsics_near_rgb[3];
                    ball_y_robot = extrinsics_near_rgb[4] * ball_x + extrinsics_near_rgb[5] * ball_y + extrinsics_near_rgb[6] * ball_z + extrinsics_near_rgb[7];
                    ball_z_robot = extrinsics_near_rgb[8] * ball_x + extrinsics_near_rgb[9] * ball_y + extrinsics_near_rgb[10] * ball_z + extrinsics_near_rgb[11];
                    ballparam.x = ball_x_robot;
                    ballparam.y = ball_y_robot;
                    ballparam.z = ball_z_robot;
                    ballparam.r = 95;
                    break;
                default:
                    break;
                }

                
        
            
            // }

            // 转换到机器人坐标系
            float robot_x = ballparam.x * cos(ANGLE_ROBOT2CAM) - ballparam.y * sin(ANGLE_ROBOT2CAM) + CAM_X_IN_ROBOT;
            float robot_y = ballparam.x * sin(ANGLE_ROBOT2CAM) + ballparam.y * cos(ANGLE_ROBOT2CAM) + CAM_Y_IN_ROBOT;
            float robot_z = ballparam.z;

            // 将球的坐标从机器人坐标系i转换到世界坐标系下
            float ball_x_world = robot_x * cos(ChassisPoseRead[2]) - robot_y * sin(ChassisPoseRead[2]) + ChassisPoseRead[0];
            float ball_y_world = robot_x * sin(ChassisPoseRead[2]) + robot_y * cos(ChassisPoseRead[2]) + ChassisPoseRead[1];
            float ball_z_world = robot_z;

            center.x = ball_x_world;
            center.y = ball_y_world;
            center.z = ball_z_world;
            center.r = ballparam.r;
            center.id = object.label;
            center.probability = object.probability;
            centers.push_back(center);
            clouds.push_back(pcl_function.cloud);
            
        }

        //-----------------------------------发布球心坐标------------------------------------//
        // 初始化消息
        auto ballposmsgs = std::make_shared<yolov5_openvino::msg::Ballpos>();
        if(objects_near.size() != 0)
        {
            ballposmsgs->num = centers.size();
            ballposmsgs->x.resize(centers.size());
            ballposmsgs->y.resize(centers.size());
            ballposmsgs->z.resize(centers.size());
            ballposmsgs->r.resize(centers.size());
            ballposmsgs->id.resize(centers.size());
            ballposmsgs->probability.resize(centers.size());

            // 填充数据
            for(int i = 0; i < centers.size(); i++){
                struct_ballparam center = centers[i];
                ballposmsgs->x[i] = center.x;
                ballposmsgs->y[i] = center.y;
                ballposmsgs->z[i] = center.z;
                ballposmsgs->r[i] = center.r;
                ballposmsgs->id[i] = center.id;
                ballposmsgs->probability[i] = center.probability;
            }

            // 发布消息
            BallposPub->publish(*ballposmsgs);

            // std::cout << "Detected " << objects_near.size() << " objects" << std::endl;
            // for (size_t i=0;i<objects_near.size();i++) {
            //     std::cout <<"object"<<i<< " label:  " << objects_near[i].label<<"    "<<"("<<centers[i].x<<","<<centers[i].y<<","<<centers[i].z<<")"<<"   " <<"r:  " <<centers[i].r<<std::endl;
            // }
        }
            
        // 近场相机没有球
        if(objects_near.size() == 0)
        {
            auto ballposmsg = std::make_shared<yolov5_openvino::msg::Ballpos>();
            ballposmsg->num = 0;
            ballposmsg->x.resize(1);
            ballposmsg->y.resize(1);
            ballposmsg->z.resize(1);
            ballposmsg->r.resize(1);
            ballposmsg->id.resize(1);
            ballposmsg->probability.resize(1);
            ballposmsg->x[0] = -700;
            ballposmsg->y[0] = -700;
            ballposmsg->z[0] = -700;
            ballposmsg->r[0] = 90;
            ballposmsg->id[0] = 10;
            ballposmsg->probability[0] = 0;
            BallposPub->publish(*ballposmsg);
        }

        // 打印一些图片
        if(ifprintfimg)
        {
            
            if (!rgb_near.empty())
                cv::imshow("kinect", rgb_near);
            else std::cout << "rgb_near is empty" << std::endl;
            
            ransac_tre = ransac_tre_1000 / 1000.0;
            cv::waitKey(10);
        }

        
        auto End = std::chrono::high_resolution_clock::now();
        if(End - Start > std::chrono::seconds(1))
        {
            std::chrono::duration<double> diff = End-Start;
            fps = tick_num/diff.count();
            std::cout<<"fps: "<<fps<<std::endl;
            Start = End;
            tick_num = 0;
        }
        std::cout<<"fps: "<<fps<<std::endl;
        std::cout<<"******tick_num: "<<tick_num<<std::endl;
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
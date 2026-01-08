/*
 * @Description: D435i主程序测试，根据底盘位姿画出球框应该的位置，然后检测是否有球
*/
/*
直线在一个面上的投影也是直线。所以对于三维的框，只需要确定其8个顶点的投影位置，在图像中，选择最外侧的四个点连成一个四边形即可。
*/

#include <iostream>
#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>
#include "rclcpp/rclcpp.hpp"
#include "yolov5_openvino/msg/yoloimg_d435i.hpp"
#include "yolov5_openvino/msg/img.hpp"
#include <cv_bridge/cv_bridge.h>

// 从底盘接受到的信息,分别是机器人的x，y,theta
float ChassisPoseRead[3] = {2450, 10000, -1.57}; 
const float ROBOT_WIDTH = 600.0; // 机器人的宽度600mm
// 底盘的完整位姿信息。分别是机器人的x，y，z，theta，pitch，roll
float ChassisPose[6] = {0, 0, 0, 0, 0, 0};
// 相机的内外参数，将机器人坐标转化到相机坐标和像素坐标
float intrinsics_d435i_rgb[12] = {898.2761, 0, 660.4790, 0,
                            0, 898.0934, 365.3695, 0, 
                            0, 0, 1, 0};
float extrinsics_d435i_rgb[16] = {-1,0,0,0,
                                0,0,-1,-290,
                                0,-1,0,551,
                                0,0,0,1};
// 第一个框在世界坐标系中的八个点的位置
float granary_centerPos[5] = {10050-1500, 10050-750, 10050, 10050+750, 10050+1500}; // 五个框的中心位置 mm
float granary_size[3] = {250, 250, 190}; // 长宽高 mm 长是框的直径，高是球的直径
float granary_z_org = 100 + 100; // 框的起始高度。100是黄色地面的高度，100是框底离黄色地面的高度




// 参数文件路径
std::string config_file_path = "/home/hust-robocon/Robocon/HUST_R3_ROS2/src/yolov5_openvino/config/vision_config.yaml";
bool which_camera = false; // 相机选择
bool is_image_ready = false; // 图像是否准备好
cv::Mat resized_image; 
cv::Mat org_image; 
cv::Mat depth_image;
// 计算框的位置， 输入框的编号和球的编号，输出框的位置
/*
    高
    4   5
    6   7
    低
    0   1
    2   3

*/ 
// granary_num:0-4    ball_num:0-2
void getGranaryPos(int granary_num, int ball_num, cv::Point3f granary_pos[8])
{   
    granary_pos[0].x = -granary_size[0] / 2.0;
    granary_pos[0].y =  granary_centerPos[granary_num] - granary_size[1] / 2.0;
    granary_pos[0].z =  granary_z_org;

    granary_pos[1].x = -granary_size[0] / 2.0;
    granary_pos[1].y =  granary_centerPos[granary_num] + granary_size[1] / 2.0;
    granary_pos[1].z =  granary_z_org;

    granary_pos[2].x =  granary_size[0] / 2.0;
    granary_pos[2].y =  granary_centerPos[granary_num] - granary_size[1] / 2.0;
    granary_pos[2].z =  granary_z_org;

    granary_pos[3].x =  granary_size[0] / 2.0;
    granary_pos[3].y =  granary_centerPos[granary_num] + granary_size[1] / 2.0;
    granary_pos[3].z =  granary_z_org;

    for(int i=4;i<8;i++)
    {
        granary_pos[i].x = granary_pos[i-4].x;
        granary_pos[i].y = granary_pos[i-4].y;
        granary_pos[i].z = granary_z_org + granary_size[2];
    }

    for(int i=0;i<8;i++)
    {
        granary_pos[i].z += ball_num * granary_size[2];
    }
}


void getChassisPose(float* ChassisPoseRead, float* ChassisPose)
{
    ChassisPose[0] = ChassisPoseRead[0];
    ChassisPose[1] = ChassisPoseRead[1];
    // if(ChassisPose[0] > 3750 + ROBOT_WIDTH / 2.0) // 在绿区
    if(ChassisPose[0] > 3750) // 在绿区
    {
        ChassisPose[2] = 70;
        ChassisPose[3] = ChassisPoseRead[2];
        ChassisPose[4] = 0;
        ChassisPose[5] = 0;
    }
    // else if(ChassisPose[0] < 2750 - ROBOT_WIDTH / 2.0) // 在黄区
    else if(ChassisPose[0] < 2750) // 在黄区
    {
        ChassisPose[2] = 150;
        ChassisPose[3] = ChassisPoseRead[2];
        ChassisPose[4] = 0;
        ChassisPose[5] = 0;
    }
    else //! 在斜坡上 
    {
        ChassisPose[2] = 100 * ((ChassisPose[0] - 2750) / 1000);
        ChassisPose[3] = ChassisPoseRead[2];
        ChassisPose[4] = 0;
        ChassisPose[5] = 0;
    }
}

// 获得世界坐标系转换到机器人坐标系的变换矩阵
void getT_world2base(float* ChassisPose, cv::Mat &T_world2base)
{
    // 位置向量
    cv::Mat t = (cv::Mat_<float>(3,1) << ChassisPose[0], ChassisPose[1], ChassisPose[2]);


    // 旋转矩阵
    cv::Mat R_x = (cv::Mat_<float>(3,3) <<
                1,       0,              0,
                0,       cos(ChassisPose[5]),   -sin(ChassisPose[5]),
                0,       sin(ChassisPose[5]),   cos(ChassisPose[5]));

    cv::Mat R_y = (cv::Mat_<float>(3,3) <<
                cos(ChassisPose[4]),   0,      sin(ChassisPose[4]),
                0,                      1,      0,
                -sin(ChassisPose[4]),  0,      cos(ChassisPose[4]));

    cv::Mat R_z = (cv::Mat_<float>(3,3) <<
                cos(ChassisPose[3]),   -sin(ChassisPose[3]),  0,
                sin(ChassisPose[3]),   cos(ChassisPose[3]),   0,
                0,                     0,                     1);

    cv::Mat R = R_z * R_y * R_x;

    // 变换矩阵
    cv::Mat T_base2world = cv::Mat::eye(4, 4, CV_32F);
    R.copyTo(T_base2world(cv::Rect(0, 0, 3, 3)));
    t.copyTo(T_base2world(cv::Rect(3, 0, 1, 3)));
    T_world2base = T_base2world.inv(); 
}

// 获得机器人坐标系到相机坐标系的变换矩阵
void getT_base2camera( cv::Mat &T_base2camera)
{
    cv::Mat T_camera2base = cv::Mat(4, 4, CV_32F, extrinsics_d435i_rgb).clone();
    T_base2camera = T_camera2base.inv(); 
}

// 世界坐标系转换到机器人坐标系
void world2base(const cv::Mat &T, const cv::Point3f &p, cv::Point3f &pb)
{
    cv::Mat p_homogeneous = (cv::Mat_<float>(4,1) << p.x, p.y, p.z, 1.0);
    cv::Mat pb_homogeneous = T * p_homogeneous;
    pb.x = pb_homogeneous.at<float>(0) / pb_homogeneous.at<float>(3);
    pb.y = pb_homogeneous.at<float>(1) / pb_homogeneous.at<float>(3);
    pb.z = pb_homogeneous.at<float>(2) / pb_homogeneous.at<float>(3);
}

// 从机器人坐标系转换到相机坐标系
void base2camera(const cv::Mat &T_base2camera, const cv::Point3f &pb, cv::Point3f &pc)
{
    cv::Mat pb_homogeneous = (cv::Mat_<float>(4,1) << pb.x, pb.y, pb.z, 1.0);
    cv::Mat pc_homogeneous = T_base2camera * pb_homogeneous;
    pc.x = pc_homogeneous.at<float>(0) / pc_homogeneous.at<float>(3);
    pc.y = pc_homogeneous.at<float>(1) / pc_homogeneous.at<float>(3);
    pc.z = pc_homogeneous.at<float>(2) / pc_homogeneous.at<float>(3);
}

// 相机坐标系转换到像素坐标系
void camera2pixel(const cv::Mat &K, const cv::Point3f &pc, cv::Point2f &pi)
{
    pi.x = pc.x * K.at<float>(0, 0) / pc.z + K.at<float>(0, 2);
    pi.y = pc.y * K.at<float>(1, 1) / pc.z + K.at<float>(1, 2);
}

void getimage_Callback(const yolov5_openvino::msg::Img::SharedPtr msg)
{
    // auto start = std::chrono::high_resolution_clock::now();  一次回调0-1ms
    which_camera = msg->which_camera;
    // 使用cv_bridge将ROS图像消息转换为cv::Mat
    cv_bridge::CvImagePtr cv_ptr_rgb;
    cv_bridge::CvImagePtr cv_ptr_resized;
    cv_bridge::CvImagePtr cv_ptr_depth;

    try
    {
        cv_ptr_rgb = cv_bridge::toCvCopy(msg->rgb_image, sensor_msgs::image_encodings::BGR8);
        cv_ptr_resized = cv_bridge::toCvCopy(msg->resized_image, sensor_msgs::image_encodings::BGR8);
        cv_ptr_depth = cv_bridge::toCvCopy(msg->depth_image, sensor_msgs::image_encodings::MONO16);
    }
    catch (cv_bridge::Exception& e)
    {
        // RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        return;
    }
    
    // 获取cv::Mat图像
    org_image = cv_ptr_rgb->image;
    resized_image = cv_ptr_resized->image;
    depth_image = cv_ptr_depth->image;
    
    if(org_image.empty() || resized_image.empty() || depth_image.empty())
    {
        return;
    }
    is_image_ready = true;

    ChassisPoseRead[0] = msg->pos_x; //!!!!! 记得取消注释
    ChassisPoseRead[1] = msg->pos_y;
    ChassisPoseRead[2] = msg->pose;
    // auto end = std::chrono::high_resolution_clock::now();
    // std::cout << "getimage_Callback: " << std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count() << "ms" << std::endl;
    
}

// 根据框内的rgb值判断框内是否有球、是那种颜色的球。球的种类是红、蓝、紫
void detectBall(cv::Mat &image, cv::Rect &rect, int &ball_color)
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

    if(blue_count > count_threshold && blue_count > red_count)
    {
        ball_color = 1;

    }
    else if(red_count > count_threshold && red_count > blue_count)
    {
        ball_color = 2;
    }
    else
    {
        ball_color = 0;
    }
    // std::cout << red_count << std::endl;
}

rclcpp::Subscription<yolov5_openvino::msg::Img>::SharedPtr imageSub;  
rclcpp::Node::SharedPtr node;
int main(int argc, char *argv[]) 
{
    // * 读取配置文件
    YAML::Node config_data = YAML::LoadFile(config_file_path);
    // * ROS相关
    rclcpp::init(argc, argv);
    node = rclcpp::Node::make_shared("yolov5_main");
    imageSub = node->create_subscription<yolov5_openvino::msg::Img>("/yolov5_openvino/image", 1, getimage_Callback);
    cv::Point3f granary_pos[15][8]; // 15个球，每个球八个位置，每个位置3个坐标   世界坐标
    cv::Point3f granary_pos_base[15][8]; // 15个球，每个球八个位置，每个位置3个坐标  机器人坐标
    cv::Point3f granary_pos_camera[15][8]; // 15个球，每个球八个位置，每个位置3个坐标  相机坐标
    cv::Point2f granary_pos_pixel[15][8]; // 15个球，每个球八个位置，每个位置2个坐标  像素坐标
    
    cv::Rect granary_rect[15];
    cv::Mat intrinsics_d435i_rgb_mat(3, 4, CV_32F, intrinsics_d435i_rgb); // 内参Mat
    while (rclcpp::ok())
    {
        rclcpp::spin_some(node);
        if(org_image.empty()) continue;
        if(which_camera == true)
        {
            // 将框在图中画出来
            cv::Mat T_world2base;
            cv::Mat T_base2camera;

            // 获取底盘位姿矩阵
            getChassisPose(ChassisPoseRead, ChassisPose);
            // 获取各变换矩阵
            getT_world2base(ChassisPose, T_world2base);
            getT_base2camera(T_base2camera);
            // 获取第一个框的实际位置
            for (int j = 0; j < 15;j++)
            {
                getGranaryPos(j/3, j%3, granary_pos[j]);
                // 获取框的八个角的相机坐标
                for (int i = 0; i < 8;i++)
                {
                    // std::cout<<"T_world2base: "<<T_world2base<<std::endl;
                    // std::cout << "ChassisPoseRead: " << ChassisPoseRead[0] << std::endl;
                    // std::cout <<"    " << i << "   "<< "granary_pos[j][i]: " << granary_pos[0][i] << std::endl;
                    world2base(T_world2base, granary_pos[j][i], granary_pos_base[j][i]);
                    // std::cout<<"    " << i << "   "<<granary_pos_base[0][i]<<std::endl;
                    base2camera(T_base2camera, granary_pos_base[j][i], granary_pos_camera[j][i]);
                    camera2pixel(intrinsics_d435i_rgb_mat, granary_pos_camera[j][i], granary_pos_pixel[j][i]);
                    // std::cout << " j: " << granary_pos_pixel[j][i] << std::endl;
                }

                float granary_box[15][4]; // 筛选出来框的像素位置
                granary_box[j][0] = 9999;
                granary_box[j][1] = 9999;
                granary_box[j][2] = -9999;
                granary_box[j][3] = -9999;

                for (int i = 0; i < 8; i++)
                {
                    granary_box[j][0] = std::min(granary_box[j][0], granary_pos_pixel[j][i].x);
                    granary_box[j][1] = std::min(granary_box[j][1], granary_pos_pixel[j][i].y);
                    granary_box[j][2] = std::max(granary_box[j][2], granary_pos_pixel[j][i].x);
                    granary_box[j][3] = std::max(granary_box[j][3], granary_pos_pixel[j][i].y);
                }

                granary_rect[j].x = std::max(0.0f, std::min(1280.0f, granary_box[j][0]));
                granary_rect[j].y = std::max(0.0f, std::min(720.0f, granary_box[j][1]));
                granary_rect[j].width = std::max(0.0f, std::min(1280.0f, granary_box[j][2])) - granary_rect[j].x;
                granary_rect[j].height = std::max(0.0f, std::min(720.0f, granary_box[j][3])) - granary_rect[j].y;
                // std::cout<<"granary_box"<<granary_box[j][0]<<","<<granary_box[j][1]<<","<<granary_box[j][2]<<","<<granary_box[j][3]<<std::endl;
                // std::cout<<"granary_rect"<<granary_rect[j]<<std::endl;
                // 画出框
                cv::rectangle(org_image, cv::Point(granary_box[j][0], granary_box[j][1]), cv::Point(granary_box[j][2], granary_box[j][3]), cv::Scalar(0, 255, 0), 2);


                for (int i = 0; i < 8; i++)
                {
                    cv::circle(org_image, cv::Point(granary_pos_pixel[j][i].x, granary_pos_pixel[j][i].y), 5, cv::Scalar(0, 0, 255), -1);
                }
            }
                
            cv::imshow("rgb", org_image);
            cv::waitKey(1);

            // 检测球的颜色
            int ball_color[15];
            for (int j = 0; j < 15;j++)
            {
                detectBall(org_image, granary_rect[j], ball_color[j]);
            }
            std::cout << "************五个框的实际情况************" << std::endl;
            std::cout << "第一个框：    " << ball_color[0] << "  ,  " << ball_color[1] << "  ,  " << ball_color[2] << std::endl;
            std::cout << "第二个框：    " << ball_color[3] << "  ,  " << ball_color[4] << "  ,  " << ball_color[5] << std::endl;
            std::cout << "第三个框：    " << ball_color[6] << "  ,  " << ball_color[7] << "  ,  " << ball_color[8] << std::endl;
            std::cout << "第四个框：    " << ball_color[9] << "  ,  " << ball_color[10] << "  ,  " << ball_color[11] << std::endl;
            std::cout << "第五个框：    " << ball_color[12] << "  ,  " << ball_color[13] << "  ,  " << ball_color[14] << std::endl;
            std::cout << "***************************************" << std::endl;

            // 将每个rect的图像存下来
            if(cv::waitKey(10) == 's')
            {
                for (int j = 0; j < 15;j++)
                {
                    cv::Mat roi = org_image(granary_rect[j]);
                    cv::imwrite("granary_" + std::to_string(j) + ".png", roi);
                }
            }
            
        }
    }
}
/*
 * @Description: 初始化kinect相机，对图像进行resized并且发布imagePub图像
*/
#include "Kinect/kinect.hpp"
#include "rclcpp/rclcpp.hpp"
#include <cv_bridge/cv_bridge.h>
#include "sensor_msgs/msg/image.hpp"
#include "D435i/D435i.hpp"
#include "yolov5_openvino/msg/img.hpp"
#include "yolov5_openvino/msg/mcts_ask.hpp"
#include "yolov5_openvino/msg/d435i_start.hpp"
#include "comlib_pkg/msg/chassis2_pc.hpp"
std::vector<float> paddings(3);       //scale, half_h, half_w
std::vector<int> new_shape = {640, 640};
rclcpp::Node::SharedPtr node;
rclcpp::Publisher<yolov5_openvino::msg::Img>::SharedPtr imagePub;
bool ifcalibrate = false;
int calib_picnum = 0;
// 从底盘接受到的信息
float ChassisPose[3] = {0, 0, 0};
// 读取图像的时候保存的底盘信息
float ChassisPoseRead[3] = {0, 0, 0};
cv::Mat letterbox(cv::Mat &img)
{
    // Get current image shape [height, width]
    // Refer to https://github.com/ultralytics/yolov5_openvino/blob/master/utils/augmentations.py#L111

    int img_h = img.rows; 
    int img_w = img.cols;

    // Compute scale ratio(new / old) and target resized shape
    float scale = std::min(new_shape[1] * 1.0 / img_h, new_shape[0] * 1.0 / img_w);
    int resize_h = int(round(img_h * scale));
    int resize_w = int(round(img_w * scale));
    paddings[0] = scale;

    // Compute padding
    int pad_h = new_shape[1] - resize_h;
    int pad_w = new_shape[0] - resize_w;

    // Resize and pad image while meeting stride-multiple constraints
    cv::Mat resized_img;
    cv::resize(img, resized_img, cv::Size(resize_w, resize_h));

    // divide padding into 2 sides
    float half_h = pad_h * 1.0 / 2.0;
    float half_w = pad_w * 1.0 / 2.0;
    paddings[1] = half_h;
    paddings[2] = half_w;

    // Compute padding boarder
    int top = int(round(half_h - 0.1));
    int bottom = int(round(half_h + 0.1));
    int left = int(round(half_w - 0.1));
    int right = int(round(half_w + 0.1));
 
    // Add border
    cv::copyMakeBorder(resized_img, resized_img, top, bottom, left, right, 0, cv::Scalar(114, 114, 114));

    // std::cout<<"padding: "<<paddings[0]<<", "<<paddings[1]<<", "<<paddings[2]<<std::endl;
    return resized_img;
}

// 是否看框
bool ifStart = false;
// 接受开始看框的指令
void D435iStartCallback(const yolov5_openvino::msg::D435iStart::ConstPtr& msg)
{
    ifStart = msg->able;
}

// 接受底盘信息
rclcpp::Subscription<comlib_pkg::msg::Chassis2Pc>::SharedPtr chassis_stm2pc_sub;

void chassisCallback(const comlib_pkg::msg::Chassis2Pc::SharedPtr msg)
{
    ChassisPose[0] = msg->pos_x;
    ChassisPose[1] = msg->pos_y;
    ChassisPose[2] = msg->pose;
    // std::cout<<"当前位姿：   "<<ChassisPose[0]<<"  ,  "<<ChassisPose[1]<<"  ,  "<<ChassisPose[2]<<std::endl;
}

// 相机内参
float intrinsics[12] = {610.145630, 0, 637.081116, 0,
                        0, 610.043396, 365.700623, 0, 
                        0, 0, 1, 0};
// 相机外参
float extrinsics[16] = {-0.0064,    0.7960,   -0.6053,  430.5236,
                        -1.0000,   -0.0062,    0.0024,  120.6925,
                        -0.0018,    0.6053,    0.7960, -601.2681,
                        0      ,   0      ,   0      ,   1.0000};

// 畸变矫正
cv::Mat cameraMatrix = (cv::Mat_<float>(3,3) << 714.520089240604, 0, 709.177143030829,
                                                    0, 713.085961748931, 321.764124119196,
                                                    0,  0,  1);
cv::Mat distCoeffs = (cv::Mat_<float>(1,5) << 0.0907, -0.0526, 0, 0.0012, -0.0058);
int main(int argc, char *argv[]) {

    // ros::init(argc, argv, "yolov5_openvino");
    // imagePub = nh.advertise<yolov5_openvino::msg::Img>("/yolov5_openvino/image", 1);
    rclcpp::init(argc, argv);
    node = rclcpp::Node::make_shared("yolov5_openvino");
    imagePub = node->create_publisher<yolov5_openvino::msg::Img>("/yolov5_openvino/image", 1);
    auto MCTSAskSub = node->create_subscription<yolov5_openvino::msg::D435iStart>("D435iStart", 1, D435iStartCallback);
    // 底盘信息回调
    chassis_stm2pc_sub = node->create_subscription<comlib_pkg::msg::Chassis2Pc>(
    "chassis_stm2pc",
    1,
    chassisCallback
    );
    KinectCamera kinect; 
    kinect.init(intrinsics, extrinsics);
    D435iCam d435i;
    sleep(0.5);
    // 以一定的频率发布图像
    // ros::Rate loop_rate(28);
    rclcpp::WallRate loop_rate(28);

    while (rclcpp::ok()) {
        cv::Mat rgb_img;
        cv::Mat depth_img;
        // 获取图像 不看框的时候获取kinect图像，看框的时候获取d435i图像
        if (ifStart == false) // kinect
        {
            kinect.get_image();
            ChassisPoseRead[0] = ChassisPose[0];
            ChassisPoseRead[1] = ChassisPose[1];
            ChassisPoseRead[2] = ChassisPose[2];
            kinect.depth_transformation();
            rgb_img = kinect.cv_rgbImage;
            // cv::Mat undistortedImage;
            // cv::undistort(rgb_img, undistortedImage, cameraMatrix, distCoeffs);
            // rgb_img = undistortedImage;
            depth_img = kinect.cv_depthImage;
        }
        else{ // d435i
            d435i.get_image();
            ChassisPoseRead[0] = ChassisPose[0];
            ChassisPoseRead[1] = ChassisPose[1];
            ChassisPoseRead[2] = ChassisPose[2];
            rgb_img = d435i.cv_rgbImage;
            depth_img = d435i.cv_depthImage;
        }
        // cv::imshow("rgb", rgb_img);
        // 预处理
        cv::Mat resized_img = letterbox(rgb_img);
        cv::imshow("resized", resized_img);
        // cv::imshow("depth_img", depth_img);
        cv::waitKey(1);
        if(ifcalibrate)
        {
            // 存储rgb图像
            if(cv::waitKey(10) == 's')
            {
            cv::imwrite("rgb_" + std::to_string(calib_picnum++) + ".png", rgb_img);
            std::cout<<"已经存储第"<<calib_picnum<<"张rgb图像"<<std::endl;
            }
            
        }
        

        // 发布原始图像
        auto msg = std::make_shared<yolov5_openvino::msg::Img>();
        msg->which_camera = ifStart;
        msg->rgb_image = *cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", rgb_img).toImageMsg();
        msg->resized_image = *cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", resized_img).toImageMsg();
        msg->depth_image = *cv_bridge::CvImage(std_msgs::msg::Header(), "mono16", depth_img).toImageMsg();
        msg->pos_x = ChassisPoseRead[0];
        msg->pos_y = ChassisPoseRead[1];
        msg->pose = ChassisPoseRead[2];
        imagePub->publish(*msg);
        rclcpp::spin_some(node);
        loop_rate.sleep();
    }



}
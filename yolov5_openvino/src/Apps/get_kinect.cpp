/*
 * @Description: 使用kinect相机保存原始RGB图/resizedRGB图/深度图/点云图
*/
#include "Kinect/kinect.hpp"
#include "rclcpp/rclcpp.hpp"
#include <cv_bridge/cv_bridge.h>
#include "sensor_msgs/msg/image.hpp"
#include "yolov5_openvino/msg/img.hpp"
#include "PCLFunction/pcl_function.hpp"

// resized图像参数设置
std::vector<float> paddings(3);
std::vector<int> new_shape = {640, 640};
// 功能选择
bool save_rgb = false;
bool save_resized = false;
bool save_depth = false;
bool save_pointcloud = false;
int rgb_num = 0;
int resized_num = 0;    
int depth_num = 0;
int pointcloud_num = 0;
// 点云范围
int cloud_y = 50;
int cloud_x = 50;
// 保存一段视频
bool save_video = true;
// 保存视频参数
std::string video_name = "kinect_video.mp4";
int video_width = 1280;
int video_height = 720;
int video_fps = 30;

// resized图像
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

// 相机内参
float intrinsics[12] = {610.145630, 0, 637.081116, 0,
                        0, 610.043396, 365.700623, 0, 
                        0, 0, 1, 0};
// 相机外参
float extrinsics[16] = {-0.0064,    0.7960,   -0.6053,  430.5236,
                        -1.0000,   -0.0062,    0.0024,  120.6925,
                        -0.0018,    0.6053,    0.7960, -601.2681,
                        0      ,   0      ,   0      ,   1.0000};

int main(){
    // kinect相机初始化
    KinectCamera kinect(0); 
    kinect.init(intrinsics, extrinsics);
    sleep(0.5);
    // cv::VideoWriter video;
    // video.open("kinect_video.mp4", 0x7634706d, video_fps, cv::Size(video_width, video_height));
    // cv::VideoWriter video("output.avi", cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), 30, cv::Size(video_width, video_height));
    cv::VideoWriter video("output.mp4", cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), 30, cv::Size(video_width, video_height));
    // 主循环
    while (true) {
        
        // 获取图像
        kinect.get_image();
        kinect.depth_transformation();
        cv::Mat rgb_img = kinect.cv_rgbImage;
        cv::Mat depth_img = kinect.cv_depthImage;
        // 预处理
        cv::Mat resized_img = letterbox(rgb_img);
        // 显示图像
        cv::imshow("rgb", rgb_img);
        cv::imshow("resized", resized_img);
        cv::imshow("depth_img", depth_img);
        cv::waitKey(1);
        // 点云计算
        PCLFuction pcl_function(false,false);\
        int point_num = 0;
        for(int i = rgb_img.rows/2 - cloud_y; i < rgb_img.rows/2 + cloud_y; i++)
        {
            for(int j = rgb_img.cols/2 - cloud_x; j < rgb_img.cols/2 + cloud_x; j++)
            {
                // 通过深度图计算点云
                uint16_t depth = depth_img.at<uint16_t>(i, j);
                if(depth == 0) continue;
                // 通过内参外参计算点云
                float x = (j - intrinsics[2]) * depth / intrinsics[0];
                float y = (i - intrinsics[6]) * depth / intrinsics[5];
                float z = depth;
                pcl::PointXYZ point;
                point.x = extrinsics[0] * x + extrinsics[1] * y + extrinsics[2] * z + extrinsics[3];
                point.y = extrinsics[4] * x + extrinsics[5] * y + extrinsics[6] * z + extrinsics[7];
                point.z = extrinsics[8] * x + extrinsics[9] * y + extrinsics[10] * z + extrinsics[11];
                pcl_function.cloud->points.push_back(point);
                point_num++;
            }
        }   
        if(cv::waitKey(1) == 's')
        {
            if(save_rgb){
                cv::imwrite("rgb_" + std::to_string(rgb_num++) + ".png", rgb_img);
                std::cout<<"已经存储第"<<rgb_num<<"张rgb图像"<<std::endl;
            }
            if(save_resized){
                cv::imwrite("resized_" + std::to_string(resized_num++) + ".png", resized_img);
                std::cout<<"已经存储第"<<resized_num<<"张resized图像"<<std::endl;
            }
            if(save_depth){
                cv::imwrite("depth_" + std::to_string(depth_num++) + ".png", depth_img);
                std::cout<<"已经存储第"<<depth_num<<"张深度图像"<<std::endl;
            }
            if(save_pointcloud){
                pcl_function.cloud->height = 1;
                pcl_function.cloud->width = point_num;
                pcl::io::savePCDFileASCII("pointcloud_" + std::to_string(pointcloud_num++) + ".pcd", *pcl_function.cloud);
                std::cout<<"已经存储第"<<pointcloud_num<<"张点云图像"<<std::endl;
            }
            
        }
        if(save_video){

            video.write(rgb_img);
            if(cv::waitKey(10) == 'q') break;
        }
    }
    video.release();

}
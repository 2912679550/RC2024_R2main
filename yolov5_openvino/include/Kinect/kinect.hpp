#ifndef KINECT_HPP
#define KINECT_HPP

#include <k4a/k4a.hpp>
#include <k4a/k4a.h>
// #include <k4arecord/playback.hpp>
// #include <k4arecord/record.hpp>
using namespace k4a;

#include <opencv2/opencv.hpp>


class KinectCamera
{
    public:


        //相机内参
        /*
                fx    0     u0      0
                0     fy    v0      0
                0     0      1      0
        */
        //相机外参
        /*
                r11   r12   r13   tx
                r21   r22   r23   ty
                r31   r32   r33   tz
                0     0     0     1
        */
        // 内参
        float* intrinsics;
        // 外参
        float* extrinsics;
        
        
        KinectCamera(); // 一个相机时
        KinectCamera(uint32_t index); // 多个相机
        ~KinectCamera();
        void get_image();
        void depth_transformation();
        std::string get_serialnum();
        void init(float* Intrinsics, float* Extrinsics);
        void get_point_cloud(cv::Mat &point_cloud);
        //rgb
        image rgbImage;   
        cv::Mat cv_rgbImage;
        //rgba
        image rgbImage_with_alpha; 
        cv::Mat cv_rgbImage_with_alpha; 
        //未对齐的深度图
        image depthImage;
        cv::Mat cv_depthImage;
        //ir图像
        image irIamge;
        cv::Mat cv_irImage;
        //对齐后的深度图
        image transformed_depthImage;
        cv::Mat cv_transformed_depthImage;
        //对齐后的彩色图
        image transformed_colorImage;
        cv::Mat cv_transformed_colorImage;
        //设备
        device kinect_device;
        k4a_device_configuration_t config;
        //对齐
        calibration k4aCalibration;
        transformation *k4aTransformation;
        //capture im_capture;
        int number;
        // record recorder;
        // playback player;
        double start_time,end_time;
        cv::Mat point_cloud;
    private:
        

    
};

#endif

    

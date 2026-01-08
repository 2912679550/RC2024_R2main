#include "Kinect/kinect.hpp"
#include <iostream>
#include <unistd.h>
using namespace cv;
using namespace k4a;
KinectCamera::KinectCamera(){
    //获得设备数量
    uint32_t count = k4a_device_get_installed_count();
    if (count == 0)
    {
        printf("Error: No K4A devices found\n");
        exit(0);
    }else {
        printf("Found %d connected devices:\n",count);
    }

    //打开设备
    kinect_device = device::open(K4A_DEVICE_DEFAULT);

    //配置并启动设备
    config = K4A_DEVICE_CONFIG_INIT_DISABLE_ALL;
    config.camera_fps = K4A_FRAMES_PER_SECOND_30;  //彩色和深度相机的帧率
    config.color_format = K4A_IMAGE_FORMAT_COLOR_BGRA32; //RGBA更耗时
    config.color_resolution = K4A_COLOR_RESOLUTION_720P;  //图像分辨率

    config.depth_mode = K4A_DEPTH_MODE_NFOV_UNBINNED;  //捕获模式
    config.depth_delay_off_color_usec = 333;  //正为深度图比颜色图后捕获的时间，负相反
    config.synchronized_images_only = true;  //捕获的时候同时捕获深度图和颜色图
    kinect_device.start_cameras(&config);//打开设备
    sleep (1);
}


KinectCamera::KinectCamera(uint32_t index){
    //获得设备数量
    uint32_t count = k4a_device_get_installed_count();
    if (count == 0)
    {
        printf("Error: No K4A devices found\n");
        exit(0);
    }else {
        printf("Found %d connected devices:\n",count);
    }

    //打开设备
    kinect_device = device::open(index);

    //配置并启动设备
    config = K4A_DEVICE_CONFIG_INIT_DISABLE_ALL;
    config.camera_fps = K4A_FRAMES_PER_SECOND_30;  //彩色和深度相机的帧率
    config.color_format = K4A_IMAGE_FORMAT_COLOR_BGRA32; //RGBA更耗时
    config.color_resolution = K4A_COLOR_RESOLUTION_720P;  //图像分辨率

    config.depth_mode = K4A_DEPTH_MODE_NFOV_UNBINNED;  //捕获模式
    config.depth_delay_off_color_usec = 333;  //正为深度图比颜色图后捕获的时间，负相反
    config.synchronized_images_only = true;  //捕获的时候同时捕获深度图和颜色图
    kinect_device.start_cameras(&config);//打开设备
    sleep (1);
}


void KinectCamera::init(float* Intrinsics, float* Extrinsics){
    // 载入内外参
    intrinsics = Intrinsics;
    extrinsics = Extrinsics;
    // 设备稳定
    int num = 0;
    capture my_capture = NULL;
    while(true){
        if(num == 30) break;
        if(kinect_device.get_capture(&my_capture)){
            num ++;
        }else{
            printf("Failed to get capture\n");
        }
    }
    // 一些初始化
    k4aCalibration = kinect_device.get_calibration(config.depth_mode, config.color_resolution);
    k4aTransformation = new transformation(k4aCalibration); 
    // 设置曝光时间
    // irIamge.set_exposure_time(std::chrono::microseconds(10));
    // irIamge.set_white_balance(10);
}

std::string KinectCamera::get_serialnum()
{
    return kinect_device.get_serialnum();
}

KinectCamera::~KinectCamera(){
    kinect_device.stop_cameras(); //停止设备
    kinect_device.close(); //关闭设备
}


void KinectCamera::get_image(){
    auto start = std::chrono::high_resolution_clock::now();  // 等待时间基本为0
    capture my_capture = NULL;
    if(kinect_device.get_capture(&my_capture)){
        rgbImage_with_alpha = my_capture.get_color_image();
        std::chrono::microseconds rgb_timestamp = rgbImage_with_alpha.get_device_timestamp();
        depthImage = my_capture.get_depth_image();
        std::chrono::microseconds depth_timestamp = depthImage.get_device_timestamp();
        // std::cout << "rgb_timestamp - depth_timestamp: " << rgb_timestamp.count() - depth_timestamp.count() << std::endl; // 不同图像之间的时间差为设置的333us
        irIamge = my_capture.get_ir_image();
        if(rgbImage_with_alpha == NULL || depthImage == NULL){
            printf("Failed to get capture\n");
            exit(0);
        }
    }
    auto end = std::chrono::high_resolution_clock::now();
    // std::cout << "get_image: " << std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count() << "ms" << std::endl;
}

void KinectCamera::depth_transformation(){
    // auto start = std::chrono::high_resolution_clock::now(); // 对齐时间 5-10ms
    // 颜色图
    if(rgbImage_with_alpha!=NULL) cv_rgbImage_with_alpha =  Mat(rgbImage_with_alpha.get_height_pixels(), rgbImage_with_alpha.get_width_pixels(), CV_8UC4, (void*)rgbImage_with_alpha.get_buffer());
    // 提取RGB通道
    cv_rgbImage.create(cv_rgbImage_with_alpha.rows, cv_rgbImage_with_alpha.cols, CV_8UC3);
    int fromTo[] = {0, 0, 1, 1, 2, 2};
    cv::mixChannels(&cv_rgbImage_with_alpha, 1, &cv_rgbImage, 1, fromTo, 3);
    // 深度图
    if(depthImage!=NULL) cv_depthImage =  Mat(depthImage.get_height_pixels(), depthImage.get_width_pixels(), CV_16U, (void *)depthImage.get_buffer(), static_cast<size_t>(depthImage.get_stride_bytes()));
    cv_depthImage.convertTo(cv_depthImage , CV_8U, 1 );// opencv灰度仅支持八位
    // 红外图
    // if(irIamge!=NULL) cv_irImage =  Mat(irIamge.get_height_pixels(), irIamge.get_width_pixels(), CV_16U, (void *)irIamge.get_buffer(), static_cast<size_t>(irIamge.get_stride_bytes()));
    // cv_irImage.convertTo(cv_irImage , CV_8U, 1 );// opencv灰度仅支持八位

    //深度图和颜色图配准
    depthImage = k4aTransformation->depth_image_to_color_camera(depthImage);
    cv_depthImage = Mat(depthImage.get_height_pixels(), depthImage.get_width_pixels(), CV_16U, (void *)depthImage.get_buffer(), static_cast<size_t>(depthImage.get_stride_bytes()));
    cv_transformed_depthImage = cv_depthImage;
    cv::Mat cv_colored_depthImage;
    cv::normalize(cv_transformed_depthImage, cv_transformed_depthImage, 0, 255, cv::NORM_MINMAX, CV_8U);
    cv::applyColorMap(cv_transformed_depthImage, cv_colored_depthImage, cv::COLORMAP_JET);
    // auto end = std::chrono::high_resolution_clock::now();
    // std::cout << "depth_transformation: " << std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count() << "ms" << std::endl;
}

void KinectCamera::get_point_cloud(Mat &point_cloud){
    point_cloud = Mat::zeros(cv_transformed_depthImage.rows, cv_transformed_depthImage.cols, CV_16SC3);
    for(int i = 1; i < cv_transformed_depthImage.rows; i++){
        for(int j = 0; j < cv_transformed_depthImage.cols; j++){
            int depthvalue = cv_transformed_depthImage.at<int16_t>(i,j);
            /*自带内参*/ 
            //https://blog.csdn.net/u012423865/article/details/78036543
            //cos里面的角度是什么？
            //逆透视投影
            point_cloud.at<Vec3s>(i,j)[0] = depthvalue*(j - intrinsics[2]) / intrinsics[0];
            point_cloud.at<Vec3s>(i,j)[1] = depthvalue*(i - intrinsics[6])/ intrinsics[5];
            point_cloud.at<Vec3s>(i,j)[1] = point_cloud.at<Vec3s>(i,j)[1]*cos(0.104719758)+depthvalue*sin(0.104719758);
            point_cloud.at<Vec3s>(i,j)[2] = depthvalue*cos(0.104719758);
        }
    }
}
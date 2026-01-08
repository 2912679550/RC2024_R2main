#ifndef MINI_CAMERA_HPP
#define MINI_CAMERA_HPP
#endif

#include <iostream>
#include "rclcpp/rclcpp.hpp"
#include <opencv2/opencv.hpp>
#include "public_function/public.hpp"
#include "public_function/Timer.hpp"
#include "r2_main/msg/cam_b_use.hpp"
#include "channel.hpp"

#define IMG_WIDTH 640
#define IMG_HEIGHT 480

// 定义h值范围
const float RED[2] = {155.0, 179.0};
const float PURPLE[2] = {110.0, 135.0};
const float BLUE[2] = {95.0, 130.0};
const float RED2[2] = {0.0, 15.0};
// 定义判定阈值
const float RED_THRES = 85;
const float BLUE_THRES = 85;
const float PURPLE_THRES = 70;
// 定义判定次数，连续判定JUDGE_TIMES次才判定为该颜色
const int JUDGE_TIMES = 10;



class IMG_PROCESS{
    public:
        IMG_PROCESS(cv::Mat *imgIn);
        cv::Mat *oriImg;
        cv::Mat hsvImg;

        float purpleOrEmptyConfidence = 0;
        float redConfidence = 0;
        float blueConfidence = 0;

        void load_img(std::string path, std::string name);
        void rgb2hsv();
        void rgb2hsv(cv::Mat *imgIn, cv::Mat *imgOut);
        cv::Mat get_hsv_mean(int sampleStep = 10 ,bool printFlag =false);
        cv::Mat get_hsv_mean(cv::Mat *imgIn , int sampleStep = 10 ,bool printFlag =false);
    private:
};

class MINI_CAM{
    public:
        // MINI_CAM(std::string channel_pub, std::string camDevPort);
        MINI_CAM(std::string channel_pub);

        cv::Mat originRGB;
        IMG_PROCESS processer =IMG_PROCESS(&originRGB);;
        int cameraCtrl = 0;
        void get_image(bool printFlag);
        void save_image(std::string path);
        void typeJudge();

        void ros_spin_some(){ rclcpp::spin_some(node); };

    private:
        rclcpp::Node::SharedPtr node;
        rclcpp::Publisher<r2_main::msg::CamBUse>::SharedPtr camPub;
        cv::VideoCapture cap;
};






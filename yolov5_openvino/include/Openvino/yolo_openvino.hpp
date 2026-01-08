#ifndef YOLO_OPENVINO_HPP
#define YOLO_OPENVINO_HPP

#include <iostream>
#include <string>

#include <openvino/openvino.hpp> //include openvino runtime header files
#include <opencv2/opencv.hpp>    //opencv header file

#include <pthread.h>  
#include <unistd.h>
#include <iostream>

#include <cv_bridge/cv_bridge.h>
#include "sensor_msgs/msg/image.hpp"
#include "yolov5_openvino/msg/yoloimg.hpp"
#include "yolov5_openvino/msg/img.hpp"

// 模型文件路径
// std::string model_file_kinect = "model/yoloball0124.xml";
// std::string model_file_usb = "model/best_usbcam_0413.xml";

// 配置结构
struct Configuration
{
	public: 
	float confThreshold; // Confidence threshold
	float nmsThreshold;  // Non-maximum suppression threshold
	float objThreshold;  //Object Confidence threshold
	std::string modelpath;
};

// 返回值
struct Object {
    // 标签
    int label{};
    // 概率
    float probability{};
    // 矩形框
    cv::Rect_<float> rect;
};
// 继承Object
struct Objectbine : Object
{
    // 深度
    float depth{};
};

class detect_result
{
public:
    int classId;
    float confidence;
    cv::Rect_<float> box;
};

class yolo_openvino
{

    public:
        yolo_openvino(std::string model_file, int label_mode);
        void openvino_init(Configuration config);
        std::vector<Object> detect(cv::Mat org_image_tmp, cv::Mat resized_image_tmp);
        // yolo预处理，最好是在获取图片之后直接进行预处理
        // void letterbox(std::vector<float>& paddings, std::vector<int> newshape);

        int yolo_num = 0;

        std::vector<detect_result> detect();
        // yolo预处理，最好是在获取图片之后直接进行预处理
        // void letterbox(std::vector<float>& paddings, std::vector<int> newshape);

        float thre = 0.9;
        cv::Mat resized_image; 
        cv::Mat org_image; 
        cv::Mat depth_image; 

    private:
        std::vector<float> paddings; 
        float conf_threshold;
        float nms_threshold;

        std::vector<std::string> class_names;

        ov::CompiledModel compiled_model;
        ov::Output<const ov::Node> input_port;
        ov::InferRequest infer_request;
        

};

#endif
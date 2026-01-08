#ifndef YOLOV7_OPENVINO_HPP
#define YOLOV7_OPENVINO_HPP

#include <math.h>
#include <stdlib.h>
#include <algorithm>
#include <cmath>
#include <opencv2/core/core.hpp>
#include <opencv2/dnn/dnn.hpp>
#include <opencv2/opencv.hpp>
#include <openvino/core/preprocess/pre_post_process.hpp>
#include <openvino/openvino.hpp>
#include <string>
#include <vector>
#include "time.h"

using namespace std;

struct Object
{
    cv::Rect_<float> rect;
    int label;
    float prob;
};

// class detect_result
// {
// public:
//     int classId;
//     float confidence;
//     cv::Rect_<float> box;
// };

const std::vector<std::string> class_names = {
    "purple_box", "blue_box", "red_box", "granary"};

const std::vector<cv::Scalar> COLORS = {
    cv::Scalar(128, 0, 128),  // Purple
    cv::Scalar(255, 0, 0),    // Blue
    cv::Scalar(0, 0, 255),    // Red
    cv::Scalar(255, 255, 0),  // Cyan
    // cv::Scalar(0, 255, 0),    // Green
    // cv::Scalar(255, 0, 255),  // Magenta
    // cv::Scalar(0, 255, 255),  // Yellow
    // cv::Scalar(128, 0, 0),    // Maroon
    // cv::Scalar(0, 128, 0),    // Olive
    // cv::Scalar(0, 0, 128),    // Navy
    // cv::Scalar(128, 128, 0),  // Teal
    // cv::Scalar(128, 0, 128),  // Purple
    // cv::Scalar(0, 128, 128)   // Aqua
};


class openvino_yolov7
{
public:
    openvino_yolov7(const std::string &model_path);
    static inline float sigmoid(float x);
    cv::Mat letterbox(cv::Mat &src, int h, int w, std::vector<float> &padding);
    cv::Rect scale_box(cv::Rect box, std::vector<float> &padding);
    void drawPred(int classId, float conf, cv::Rect& box, float ratio, float raw_h, float raw_w, cv::Mat &frame, const std::vector<std::string> &classes);
    static void generate_proposals(int stride, const float *feat, float prob_threshold, std::vector<Object> &objects);
    std::vector<Object> detect(cv::Mat image, cv::Mat& infed_image);
    // std::vector<detect_result> detect(cv::Mat image, cv::Mat& infed_image, int camera);

    ov::Output<const ov::Node> input_port;
    ov::InferRequest infer_request;
    int output_num;
private:
    ov::Core core;
    std::shared_ptr<ov::Model> model;
    // int output_num;
    ov::preprocess::PrePostProcessor prep;
    ov::CompiledModel compiled_model;
    // ov::Output<const ov::Node> input_port;
    // ov::InferRequest infer_request;

private:
    // 设置超参数
    int img_h = 640;
    int img_w = 640;
    int img_c = 3;
    int img_size = img_h * img_h * img_c;

    const float prob_threshold = 0.30f;
    const float nms_threshold = 0.80f;

};

#endif
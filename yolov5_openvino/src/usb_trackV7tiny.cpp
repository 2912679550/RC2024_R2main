/*
author:xia tian
date:2024-04-17
*/
// openvino cpu部署yolov5模型 bytetrack进行目标追踪
#include <fstream>
#include <sstream>
#include <opencv2/imgproc.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/dnn.hpp>
#include <opencv2/opencv.hpp>
#include "Track/BYTETracker.h" //bytetrack
// openvino
// #include "Openvino/yolo_openvino.hpp"
#include "Openvino/yolov7_openvino.hpp"
#include "Kinect/kinect.hpp"
#include "rclcpp/rclcpp.hpp"
#include "yolov5_openvino/msg/cam_a_count.hpp"
#include "yolov5_openvino/msg/cam_a_use.hpp"
#include "comlib_pkg/msg/chassis2_pc.hpp"
// 测帧率
#include <chrono>

#include <sched.h>
#include <unistd.h>
#include <stdint.h>

enum class_names{
    purple_box=0,
    blue_box,
    red_box,
    granary
};

// yoloUSBPub = node->create_publisher<yolov5_openvino::msg::Yoloimg>("/yolov5_openvino/yoloUSB", 1);
std::vector<STrack> purple_stracks;
std::vector<STrack> blue_stracks;
std::vector<STrack> red_stracks;
void ball_counting();
char get_char();
// 这次的信息
std::vector<int> inball_id; // 判断已经进入的球的id
std::vector<int> inball_class; // 判断已经进入的球的类别
// 上次的信息
std::vector<int> inball_id_new; // 判断已经进入的球的id
std::vector<int> inball_type_new;
std::vector<int> inball_class_new; // 判断已经进入的球的类别

// USB相机内参
float intrinsics_usb[12] = {711.6076, 0, 698.0748, 0,
                              0, 712.7727, 327.5886, 0, 
                            0, 0, 1, 0};
// USB相机外参
float extrinsics_usb[16] = {-0.0023, -0.7947,  0.6070, -97.1987,
                            -1.0000,  0.0012, -0.0023, -21.9923,
                             0.0011, -0.6070, -0.7947, 529.4687,
                             0.0000,  0.0000,  0.0000,   1.0000};

// * 坐标变换相关
const float PI = 3.1415926;
const float ROBOT_LENGTH = 600.0f;                      // 机器人长度
const float ANGLE_ROBOT2CAM = 0.5 * PI;             // 机器人坐标系旋转到相机坐标系的角度
const float CAM_Y_IN_ROBOT = 0.5 * ROBOT_LENGTH;    // 相机原点在机器人坐标系下的Y坐标
const float CAM_X_IN_ROBOT = 0.0;                   // 相机原点在机器人坐标系下的X坐标



void test_bytetrack(cv::Mat &frame, std::vector<detect_result> &results, BYTETracker &purple_tracker, BYTETracker &blue_tracker, BYTETracker &red_tracker)
{
    std::vector<detect_result> purple_boxes;
    std::vector<detect_result> blue_boxes;
    std::vector<detect_result> red_boxes;

    // 选择class的类别
    for (detect_result dr : results)
    {

        if(dr.classId == class_names::purple_box) 
        {
            purple_boxes.push_back(dr);
        }
        else if(dr.classId == class_names::blue_box) 
        {
            blue_boxes.push_back(dr);
        }
        else if(dr.classId == class_names::red_box) 
        {
            red_boxes.push_back(dr);
        }
    }

    purple_stracks = purple_tracker.update(purple_boxes);
    blue_stracks = blue_tracker.update(blue_boxes);
    red_stracks = red_tracker.update(red_boxes);

    for (unsigned long i = 0; i < purple_stracks.size(); i++)
    {
        std::vector<float> tlwh = purple_stracks[i].tlwh;
        bool vertical = tlwh[2] / tlwh[3] > 1.6;
        if (tlwh[2] * tlwh[3] > 20 && !vertical)
        {
            cv::Scalar s = purple_tracker.get_color(purple_stracks[i].track_id);
            cv::putText(frame, cv::format("%d", purple_stracks[i].track_id), cv::Point(tlwh[0], tlwh[1] - 5),
                    0, 0.6, s, 2, cv::LINE_AA);
            cv::rectangle(frame, cv::Rect(tlwh[0], tlwh[1], tlwh[2], tlwh[3]), s, 2);
        }
    }

    for (unsigned long i = 0; i < blue_stracks.size(); i++)
    {
        std::vector<float> tlwh = blue_stracks[i].tlwh;
        bool vertical = tlwh[2] / tlwh[3] > 1.6;
        if (tlwh[2] * tlwh[3] > 20 && !vertical)
        {
            cv::Scalar s = blue_tracker.get_color(blue_stracks[i].track_id);
            cv::putText(frame, cv::format("%d", blue_stracks[i].track_id), cv::Point(tlwh[0], tlwh[1] - 5),
                    0, 0.6, s, 2, cv::LINE_AA);
            cv::rectangle(frame, cv::Rect(tlwh[0], tlwh[1], tlwh[2], tlwh[3]), s, 2);
        }
    }

    for (unsigned long i = 0; i < red_stracks.size(); i++)
    {
        std::vector<float> tlwh = red_stracks[i].tlwh;
        bool vertical = tlwh[2] / tlwh[3] > 1.6;
        if (tlwh[2] * tlwh[3] > 20 && !vertical)
        {
            cv::Scalar s = red_tracker.get_color(red_stracks[i].track_id);
            cv::putText(frame, cv::format("%d", red_stracks[i].track_id), cv::Point(tlwh[0], tlwh[1] - 5),
                    0, 0.6, s, 2, cv::LINE_AA);
            cv::rectangle(frame, cv::Rect(tlwh[0], tlwh[1], tlwh[2], tlwh[3]), s, 2);
        }
    }



}


// 从底盘接受到的信息
float ChassisPose[3] = {0, 0, 0};
// 接受底盘信息
rclcpp::Subscription<comlib_pkg::msg::Chassis2Pc>::SharedPtr chassis_stm2pc_sub;
void chassisCallback(const comlib_pkg::msg::Chassis2Pc::SharedPtr msg)
{
    ChassisPose[0] = msg->pos_x;
    ChassisPose[1] = msg->pos_y;
    ChassisPose[2] = msg->pose;
    // std::cout<<"当前位姿：   "<<ChassisPose[0]<<"  ,  "<<ChassisPose[1]<<"  ,  "<<ChassisPose[2]<<std::endl;
}



std::vector<float> paddings(3);       //scale, half_h, half_w
std::vector<int> new_shape = {640, 640};
cv::Mat letterbox(cv::Mat& img)
{
    // Get current image shape [height, width]
    // Refer to https://github.com/ultralytics/yolov5/blob/master/utils/augmentations.py#L111
    // 显示一下img
    int img_h = img.rows; 
    int img_w = img.cols;
    // 检查图像是否为空
    if (img.empty())
    {
        std::cerr << "Error: Empty image" << std::endl;
        return img;
    }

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
    if (resize_w <= 0 || resize_h <= 0) {
        std::cout << "Invalid resize dimensions." << std::endl;
    }

    try {
        cv::resize(img, resized_img, cv::Size(resize_w, resize_h));
    } catch (cv::Exception& e) {
        std::cerr << "cv::resize error: " << e.what() << std::endl;
    }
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

bool save_iamge = false;
int save_image_num = 0;
std::vector<std::vector<float>> boxes; // 存储的符合条件检测框的位置 tlbr格式 
// cv::VideoWriter video_writer; // 写入视频
// std::string outputVideoPath = "output.avi";
rclcpp::Publisher<yolov5_openvino::msg::CamACount>::SharedPtr CamACount_Pub;
rclcpp::Publisher<yolov5_openvino::msg::CamAUse>::SharedPtr CamAUse_Pub;

// 畸变矫正
cv::Mat cameraMatrix = (cv::Mat_<float>(3,3) << 714.520089240604, 0, 709.177143030829,
                                                    0, 713.085961748931, 321.764124119196,
                                                    0,  0,  1);
cv::Mat distCoeffs = (cv::Mat_<float>(1,5) << -0.349859231106215, 0.176868176082069, 0, 0, -0.0565422101579413);
int main(int argc, char *argv[])
{
    // * ROS2相关
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("yolov5_openvino");
    CamACount_Pub = node->create_publisher<yolov5_openvino::msg::CamACount>("/yolov5_openvino/CamACount", 1);
    CamAUse_Pub = node->create_publisher<yolov5_openvino::msg::CamAUse>("/yolov5_openvino/CamAUse", 1);
    // 底盘信息回调
    chassis_stm2pc_sub = node->create_subscription<comlib_pkg::msg::Chassis2Pc>(
    "chassis_stm2pc",
    1,
    chassisCallback
    );

    // 绑定核心
    cpu_set_t set;
    CPU_ZERO(&set); // 置空
    uint32_t cpu_cnt = 0;
    // uint32_t cpu_bit_mask = 0b0000'0000'0001'0101'0100;
    // uint32_t cpu_bit_mask = 1;
    // uint32_t cpu_bit_mask = 0b1111'1111'1100'0000'0000;
    uint32_t cpu_bit_mask = 0b1111'1111'0000'0000'0000; //11hz
    // uint32_t cpu_bit_mask = 0b0000'0000'0000'0001'1100; // 10hz
    while (cpu_bit_mask > 0U)
    {
    if ((cpu_bit_mask & 0x1U) > 0)
    {
        CPU_SET(cpu_cnt, &set);//
    }
    cpu_bit_mask = (cpu_bit_mask >> 1U);
    cpu_cnt++;
    }
    //设置亲和力值
    if (sched_setaffinity(getpid(), sizeof(set), &set) == -1)//
    {
        printf("cpu set error");
        exit(0);
    }
    else
    {
        printf("cpu set successfully");
        // exit(0);
    }



    // video_writer.open(outputVideoPath, cv::VideoWriter::fourcc('M','J','P','G'), 10, cv::Size(1280, 720));
    int fps=10;
    BYTETracker purple_tracker(fps, 30);
    BYTETracker blue_tracker(fps, 30);
    BYTETracker red_tracker(fps, 30);
    //-----------------------------------------------------------------------
    // 加载类别名称
    std::vector<std::string> classes;
    std::string file="/home/hust-robocon/yolov5_track_ws/src/yolov5_openvino/config/ball_4_labels_list.txt";
    std::ifstream ifs(file);
    if (!ifs.is_open())
        CV_Error(cv::Error::StsError, "File " + file + " not found");
    std::string line;
    while (std::getline(ifs, line))
    {
        classes.push_back(line);
    }
    //-----------------------------------------------------------------------

    std::cout<<"classes:"<<classes.size();
    // std::shared_ptr<YOLOv5Detector> detector(new YOLOv5Detector());
    // detector->init(k_detect_model_path);save_iamge
    
    // std::string model_file_usb = "model/小相机best0528.xml";
    // // std::string model_file_usb = "model/best_usbcam_0413.xml";
    // yolo_openvino yolov5(model_file_usb);

    std::string model_file_kinect = "model/usb_yolov70601.xml";
    openvino_yolov7 ov_yolov7(model_file_kinect);

    // usb
    cv::VideoCapture camera0(10);
    camera0.set(cv::CAP_PROP_FRAME_WIDTH, 1280);
    camera0.set(cv::CAP_PROP_FRAME_HEIGHT,720);
    camera0.set(cv::CAP_PROP_FPS, 60);
    camera0.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
    // kinect
    // KinectCamera kinect_0(0);
    // kinect_0.init(0, 0);
    // 视频输入
    // std::cout<<"begin read video"<<std::endl;
    // cv::VideoCapture capture("../config/output.mp4");

    // if (!capture.isOpened()) {
    //     printf("could not read this video file...\n");
    //     return -1;
    // }
    // std::cout<<"end read video"<<std::endl;
    std::vector<detect_result> results;
    int num_frames = 0;
    std::cout << "FPS: " << camera0.get(cv::CAP_PROP_FPS) << std::endl;
    char control = 0;
    cv::Mat org_frame; // 用来处理和显示的原始图像
    // 畸变矫正后的图像
    cv::Mat undistortedImage;
    cv::Mat infered_img;    //推理后的图像
    control = 'r';
    while (rclcpp::ok() && control != 'q')
    {
        auto Start = std::chrono::system_clock::now();
        char tmp = get_char();
        control = tmp!=0?tmp:control;
        rclcpp::spin_some(node);
        switch (control)
        {
            case 'r':
            {
                
                // usb
                cv::Mat frame;
                camera0 >> frame;
                // kinect
                // kinect_0.get_image();
                // cv::Mat frame = kinect_0.cv_rgbImage;
                // 视频
                // capture >> frame;
                org_frame = frame.clone();
                if(frame.empty()) break;
                undistortedImage = org_frame;
                // cv::undistort(org_frame, undistortedImage, cameraMatrix, distCoeffs);
                num_frames ++;
                // 检查图像是否为空
                if (frame.empty())
                {
                    std::cerr << "Error: Empty image" << std::endl;
                    return -1;
                }
                // 将frame转换到640 * 640
                // yolov5.org_image = undistortedImage;
                // cv::Mat letterbox_frame = letterbox(yolov5.org_image);
                auto start = std::chrono::system_clock::now();
                // yolov5.resized_image = letterbox_frame;
                results = ov_yolov7.detect(undistortedImage, infered_img, 2);
                // detector->detect(frame, results);
                
                std::cout<<classes.size()<<":"<<results.size()<<":"<<num_frames<<std::endl;
                //test_deepsort(frame, results,mytracker);
                test_bytetrack(undistortedImage, results, purple_tracker, blue_tracker, red_tracker);

                ball_counting();
                auto end = std::chrono::system_clock::now();
                auto detect_time =std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();//ms

                

                auto End = std::chrono::system_clock::now();
                auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(End - Start).count();//ms
                // std::cout<<"detect time:"<<detect_time<<"ms"<<"  total time:"<<duration<<"ms"<<std::endl;

                if(save_iamge)
                {
                    if(cv::waitKey(1) == 's')
                    {
                        cv::imwrite("/home/hust-robocon/yolov5_track_ws/"+std::to_string(save_image_num++)+".jpg", undistortedImage);
                    }
                }
                // video_writer.write(undistortedImage);

                // 发布消息
                auto count_msg = yolov5_openvino::msg::CamACount();
                // 增量式的发送进的球
                int inball_num = inball_id_new.size();
                if(inball_num != 0)
                {
                    count_msg.type_in_body.resize(inball_num);
                    count_msg.type_out_body.resize(inball_num);
                    for(int i = 0; i < inball_num; i++)
                    {
                        count_msg.type_in_body[i] = inball_type_new[i];
                        count_msg.type_out_body[i] = 0;
                    }
                    CamACount_Pub->publish(count_msg);
                }

                // 发送检测结果的球的位置
                // 将yolo的信息发布出去
                auto msg = yolov5_openvino::msg::CamAUse();
                if(results.empty())
                {
                    msg.center_x.resize(1);
                    msg.center_y.resize(1);
                    msg.type.resize(1);
                    msg.center_x[0] = 0;
                    msg.center_y[0] = 0;
                    msg.type[0] = 10;
                    CamAUse_Pub->publish(msg);
                }
                else if (!results.empty())
                {
                    msg.center_x.resize(results.size());
                    msg.center_y.resize(results.size());
                    msg.type.resize(results.size());
                    std::cout << "*************result***************" << std::endl;
                    int object_num = results.size();
                    // msg->rgb_image = *cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", org_image).toImageMsg();
                    // msg->depth_image = *cv_bridge::CvImage(std_msgs::msg::Header(), "mono16", depth_image).toImageMsg();
                    for(int i=0;i<results.size();i++)
                    {
                        // 测试不用深度的效果,估计球心坐标
                        float depth_estimate = 190.0 / (results[i].box.width / intrinsics_usb[0]);
                        float ball_x = (results[i].box.x + results[i].box.width / 2 - intrinsics_usb[2]) / intrinsics_usb[0] * depth_estimate;
                        float ball_y = (results[i].box.y + results[i].box.width / 2 - intrinsics_usb[6]) / intrinsics_usb[5] * depth_estimate;
                        float ball_z = depth_estimate;
                        // 外参转换
                        float ball_x_robot = extrinsics_usb[0] * ball_x + extrinsics_usb[1] * ball_y + extrinsics_usb[2] * ball_z + extrinsics_usb[3];
                        float ball_y_robot = extrinsics_usb[4] * ball_x + extrinsics_usb[5] * ball_y + extrinsics_usb[6] * ball_z + extrinsics_usb[7];
                        float ball_z_robot = extrinsics_usb[8] * ball_x + extrinsics_usb[9] * ball_y + extrinsics_usb[10] * ball_z + extrinsics_usb[11];
                        
                        // 转换到机器人坐标系
                        float robot_x = ball_x_robot * cos(ANGLE_ROBOT2CAM) - ball_y_robot * sin(ANGLE_ROBOT2CAM) + CAM_X_IN_ROBOT;
                        float robot_y = ball_x_robot * sin(ANGLE_ROBOT2CAM) + ball_y_robot * cos(ANGLE_ROBOT2CAM) + CAM_Y_IN_ROBOT;
                        float robot_z = ball_z_robot;

                        // 将球的坐标从机器人坐标系i转换到世界坐标系下
                        float ball_x_world = robot_x * cos(ChassisPose[2]) - robot_y * sin(ChassisPose[2]) + ChassisPose[0];
                        float ball_y_world = robot_x * sin(ChassisPose[2]) + robot_y * cos(ChassisPose[2]) + ChassisPose[1];
                        float ball_z_world = robot_z;
                        
                        
                        // std::cout << "估计的球心坐标" << i <<  ":  "<< "(" << ball_x_world << "," << ball_y_world << "," << ball_z_world << ")" << std::endl;
                        msg.center_x[i] = ball_x_world;
                        msg.center_y[i] = ball_y_world;
                        msg.type[i] = results[i].classId;
                    }
                    CamAUse_Pub->publish(msg);
                }
                
                // UsbCam_Pub->publish(msg);
                inball_id_new.clear();
                inball_type_new.clear();
                inball_class_new.clear();

                results.clear();

                cv::Point text_origin(10, 50); // 文本的左下角，注意这是从图像的左上角开始计算的
                cv::putText(undistortedImage, "ms:   " + std::to_string(detect_time), cv::Point(10, 50), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(0, 0, 255), 2);// cv::Point text_origin(10, 50); // 文本的左下角，注意这是从图像的左上角开始计算的
                cv::putText(undistortedImage, "InputNum: " + std::to_string(inball_class.size()), cv::Point(10, 100), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(0, 0, 255), 2);// cv::Point text_origin(10, 50); // 文本的左下角，注意这是从图像的左上角开始计算的
                cv::imshow("USB_Track", undistortedImage);
                cv::waitKey(1);


            }


                break;

            case 'e':
            {
                // cv::destroyAllWindows();
                // 将存储的检测矿在原始图像上都显示出来
                cv::imshow("boxes", undistortedImage);
                for (std::vector<float> box : boxes)
                {
                    cv::rectangle(undistortedImage, cv::Rect(box[0], box[1], box[2]-box[0], box[3]-box[1]), cv::Scalar(0, 255, 0), 2);
                }
                cv::waitKey(1);
            }
            break;

            case 't':
            {
                boxes.clear();
                // video_writer.release();
            }

            default:
                break;
        }
        


    }
    // capture.release();
    cv::destroyAllWindows();


}


std::vector<float> entrance_box = {590, 530, 760, 710}; // 入口检测框的位置 tlbr格式  高阈值，可能会漏检
// std::vector<float> entrance_box = {590, 530, 760, 560}; // 入口检测框的位置 tlbr格式  低阈值，可能没进去就检测到
// 在入口检测到的次数阈值，认为已经吸进去了
int entrance_threshold = 0;
void ball_counting()
{
    std::cout << "----------------------------------------" << std::endl;
    std::cout << "---------------";
    std::cout << "inball_num:  " << inball_id.size();
    std::cout << "---------------" << std::endl;
    std::cout << "----------------------------------------" << std::endl;
    if(inball_class.size()!=0)
    {
        std::cout << "上一次检测吸进去的球：";
        std::cout << inball_class.back() << std::endl;
    }
    
    for (unsigned long i = 0; i < purple_stracks.size(); i++)
    {
        std::vector<float> tlbr = purple_stracks[i].tlbr;
        // if(tlbr[1] > entrance_box[1] && tlbr[0] > entrance_box[0])
        if(tlbr[0] < entrance_box[0] && tlbr[1] < entrance_box[1] && tlbr[2] > entrance_box[2] && tlbr[3] > entrance_box[3])
        {
            // 将该检测框丢入容器
            boxes.push_back(tlbr);
            if(purple_stracks[i].entrance_count ++ > entrance_threshold)
            {
                // 判断是否已经加入序列
                if(std::find(inball_id.begin(), inball_id.end(), purple_stracks[i].track_id) == inball_id.end())
                {
                    inball_id.push_back(purple_stracks[i].track_id);
                    inball_class.push_back(class_names::purple_box);
                    inball_id_new.push_back(purple_stracks[i].track_id);
                    inball_type_new.push_back(0);
                    inball_class_new.push_back(class_names::purple_box);
                    // purple_stracks[i].mark_removed();
                    return;
                }
            }
        }
    }
    for (unsigned long i = 0;i < blue_stracks.size(); i++)
    {
        std::vector<float> tlbr = blue_stracks[i].tlbr;
        KAL_MEAN maen = blue_stracks[i].mean;
        // if(tlbr[1] > entrance_box[1] && tlbr[0] > entrance_box[0])
        if(tlbr[0] < entrance_box[0] && tlbr[1] < entrance_box[1] && tlbr[2] > entrance_box[2] && tlbr[3] > entrance_box[3])
        {
            blue_stracks[i].entrance_count++;
            boxes.push_back(tlbr);
            if(blue_stracks[i].entrance_count > entrance_threshold)
            {
                // 判断是否已经加入序列
                if(std::find(inball_id.begin(), inball_id.end(), blue_stracks[i].track_id) == inball_id.end())
                {
                    inball_id.push_back(blue_stracks[i].track_id);
                    inball_class.push_back(class_names::blue_box);
                    inball_id_new.push_back(blue_stracks[i].track_id);
                    inball_type_new.push_back(1);
                    inball_class_new.push_back(class_names::blue_box);
                    // blue_stracks[i].mark_removed();
                    return;
                }
            }
        }
    }
    for (unsigned long i = 0;i < red_stracks.size(); i++)
    {
        std::vector<float> tlbr = red_stracks[i].tlbr;
        // if(tlbr[1] > entrance_box[1] && tlbr[0] > entrance_box[0])
        if(tlbr[0] < entrance_box[0] && tlbr[1] < entrance_box[1] && tlbr[2] > entrance_box[2] && tlbr[3] > entrance_box[3])
        {
            
            boxes.push_back(tlbr);
            red_stracks[i].entrance_count;
            if (red_stracks[i].entrance_count > entrance_threshold)
            {
                // 判断是否已经加入序列
                if(std::find(inball_id.begin(), inball_id.end(), red_stracks[i].track_id) == inball_id.end())
                {
                    inball_id.push_back(red_stracks[i].track_id);
                    inball_class.push_back(class_names::red_box);
                    inball_id_new.push_back(red_stracks[i].track_id);
                    inball_type_new.push_back(2);
                    inball_class_new.push_back(class_names::red_box);
                    // red_stracks[i].mark_removed();
                    return;
                }
            }
        }
    }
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
}
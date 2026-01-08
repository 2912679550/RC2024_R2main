/*
 * @Description: 订阅image_get_prepro.cpp中发布的imagePub图像消息，使用yolo检测，发布yoloimagePub处理结果
 * 
*/
#include "Openvino/yolo_openvino.hpp"
#include "rclcpp/rclcpp.hpp"
#include <chrono>
#include "yolov5_openvino/msg/yoloimg_d435i.hpp"

#include <sched.h>
#include <unistd.h>
#include <stdint.h>

cv::Mat resized_image; 
cv::Mat rgb_image; 
cv::Mat org_rgb_image; 
cv::Mat depth_image;

bool is_image_ready = false;
bool which_camera = false;
float ChassisPoseRead[3] = {0, 0, 0};
float fps ;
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
    rgb_image = cv_ptr_rgb->image;
    resized_image = cv_ptr_resized->image;
    depth_image = cv_ptr_depth->image;
    org_rgb_image = rgb_image.clone();
    
    if(rgb_image.empty() || resized_image.empty() || depth_image.empty())
    {
        return;
    }
    is_image_ready = true;

    ChassisPoseRead[0] = msg->pos_x;
    ChassisPoseRead[1] = msg->pos_y;
    ChassisPoseRead[2] = msg->pose;
    // auto end = std::chrono::high_resolution_clock::now();
    // std::cout << "getimage_Callback: " << std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count() << "ms" << std::endl;
    
}

rclcpp::Publisher<yolov5_openvino::msg::Yoloimg>::SharedPtr yoloimagePub;
rclcpp::Publisher<yolov5_openvino::msg::Yoloimg>::SharedPtr D435iyoloimagePub;
rclcpp::Subscription<yolov5_openvino::msg::Img>::SharedPtr imageSub;  
rclcpp::Node::SharedPtr node;
// yolo部署在CPU上，只有yolo并显示图像，没有算法
int main(int argc, char *argv[]) {

    // 绑定核心
    cpu_set_t set;
    CPU_ZERO(&set); // 置空
    uint32_t cpu_cnt = 0U;
    // uint32_t cpu_bit_mask = 1;
    // uint32_t cpu_bit_mask = 0b0000'0000'1011'1110'1010; // 20 0602-1

    uint32_t cpu_bit_mask = 0b1111'1111'0000'0000'0000; // 10 0602-2
    // uint32_t cpu_bit_mask = 0b0000'0000'1010'1010'1010; //17hz
    // uint32_t cpu_bit_mask = 0b0000'0000'1111'1100'0011; //15hz
    // uint32_t cpu_bit_mask = 1+4+16+64+256+1024;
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

    // ros::init(argc, argv, "R2Camera3_0"); 
    // ros::NodeHandle nh;
    rclcpp::init(argc, argv);
    node = rclcpp::Node::make_shared("R2Camera3_0");
    
    // std::string model_file_kinect = "model/yolov7_tiny.xml";
    std::string model_file_kinect = "model/kinect_best0528.xml";
    std::string model_file_d435i = "model/yolov5_label7_0605.xml";
    // std::string model_file_kinect = "model/yoloball0124.xml";
    yolo_openvino yolov5_openvino_label4(model_file_kinect, 4);
    yolo_openvino yolov5_openvino_label7(model_file_d435i, 7);
    yoloimagePub = node->create_publisher<yolov5_openvino::msg::Yoloimg>("/yolov5_openvino/yoloimage", 1);
    D435iyoloimagePub = node->create_publisher<yolov5_openvino::msg::Yoloimg>("/yolov5_openvino/yoloimageD435i", 1);
    imageSub = node->create_subscription<yolov5_openvino::msg::Img>("/yolov5_openvino/image", 1, getimage_Callback);
    rclcpp::WallRate loop_rate(30);
    auto start = std::chrono::high_resolution_clock::now();
    while (rclcpp::ok()) {
        auto Start = std::chrono::high_resolution_clock::now();
        rclcpp::spin_some(node);
        if(is_image_ready == false) continue;
        is_image_ready = false;
        // auto detect_start = std::chrono::high_resolution_clock::now();
        // auto detect_end = std::chrono::high_resolution_clock::now();
        // std::cout << "detect: " << std::chrono::duration_cast<std::chrono::milliseconds>(detect_end - detect_start).count() << "ms" << std::endl;
        // 将yolo的信息发布出去
        if(which_camera == false)  // kinect
        {   
            std::vector<Object> detected_objects = yolov5_openvino_label4.detect(rgb_image, resized_image);
            if(!detected_objects.empty())
            {
                int object_num = detected_objects.size();
                auto msg = std::make_shared<yolov5_openvino::msg::Yoloimg>();
                msg->label.resize(object_num);
                msg->probability.resize(object_num);
                msg->rect.resize(object_num*4);
                msg->rgb_image = *cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", rgb_image).toImageMsg();
                msg->depth_image = *cv_bridge::CvImage(std_msgs::msg::Header(), "mono16", depth_image).toImageMsg();
                msg->pos_x = ChassisPoseRead[0];
                msg->pos_y = ChassisPoseRead[1];
                msg->pose = ChassisPoseRead[2];
                for(int i=0;i<detected_objects.size();i++)
                {
                    msg->label[i] = detected_objects[i].label;
                    msg->probability[i] = detected_objects[i].probability;
                    msg->rect[i*4] = detected_objects[i].rect.x;
                    msg->rect[i*4+1] = detected_objects[i].rect.y;
                    msg->rect[i*4+2] = detected_objects[i].rect.width;
                    msg->rect[i*4+3] = detected_objects[i].rect.height;
                }
                yoloimagePub->publish(*msg);
            }
            else{
                auto msg = std::make_shared<yolov5_openvino::msg::Yoloimg>();
                msg->rgb_image = *cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", rgb_image).toImageMsg();
                msg->depth_image = *cv_bridge::CvImage(std_msgs::msg::Header(), "mono16", depth_image).toImageMsg();
                msg->label.resize(1);
                msg->label[0] = 99;
                msg->probability.resize(1);
                msg->rect.resize(1);
                msg->pos_x = ChassisPoseRead[0];
                msg->pos_y = ChassisPoseRead[1];
                msg->pose = ChassisPoseRead[2];
                yoloimagePub->publish(*msg);
            }
        }
        else // D435i
        {
            std::vector<Object> detected_objects = yolov5_openvino_label7.detect(rgb_image, resized_image);
           if(!detected_objects.empty()) 
            {
                int object_num = detected_objects.size();
                auto msg = std::make_shared<yolov5_openvino::msg::Yoloimg>();
                msg->label.resize(object_num);
                msg->probability.resize(object_num);
                msg->rect.resize(object_num*4);
                msg->rgb_image = *cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", rgb_image).toImageMsg();
                msg->depth_image = *cv_bridge::CvImage(std_msgs::msg::Header(), "mono16", depth_image).toImageMsg();
                msg->org_rgb_image = *cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", org_rgb_image).toImageMsg();
                msg->pos_x = ChassisPoseRead[0];
                msg->pos_y = ChassisPoseRead[1];
                msg->pose = ChassisPoseRead[2];
                for(int i=0;i<detected_objects.size();i++)
                {
                    msg->label[i] = detected_objects[i].label;
                    msg->probability[i] = detected_objects[i].probability;
                    msg->rect[i*4] = detected_objects[i].rect.x;
                    msg->rect[i*4+1] = detected_objects[i].rect.y;
                    msg->rect[i*4+2] = detected_objects[i].rect.width;
                    msg->rect[i*4+3] = detected_objects[i].rect.height;
                }
                D435iyoloimagePub->publish(*msg);
            }
            else{
                auto msg = std::make_shared<yolov5_openvino::msg::Yoloimg>();
                msg->label.resize(1);
                msg->label[0] = 99;
                msg->probability.resize(1);
                msg->rect.resize(1);
                msg->rgb_image = *cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", rgb_image).toImageMsg();
                msg->depth_image = *cv_bridge::CvImage(std_msgs::msg::Header(), "mono16", depth_image).toImageMsg();
                msg->pos_x = ChassisPoseRead[0];
                msg->pos_y = ChassisPoseRead[1];
                msg->pose = ChassisPoseRead[2];
                D435iyoloimagePub->publish(*msg);
            }
        }
        
        // 计算帧率
        auto end = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double> diff;
        
        if (end - start > std::chrono::seconds(1))
        {
            diff = end-start;
            fps = yolov5_openvino_label4.yolo_num/diff.count();
            std::cout<<"fps: "<<fps<<std::endl;
            start = end;
            yolov5_openvino_label4.yolo_num = 0;
        }

        cv::putText(rgb_image, "ms:   " + std::to_string(std::chrono::duration_cast<std::chrono::milliseconds>(end - Start).count()), cv::Point(10, 50), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(0, 0, 255), 2);
        cv::putText(rgb_image, "fps:  " + std::to_string(fps), cv::Point(10, 100), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(0, 0, 255), 2);
        cv::imshow("rgb", rgb_image);
        cv::waitKey(1);
        // loop_rate.                                                                                                                                                          sleep();
    }
}
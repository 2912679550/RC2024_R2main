#include "mini_camera/mini_camera.hpp"

#define IMG_PATH "/home/vulcan/Robocon/R2_robot/2024HUST_R3/imageTest/"

#define ROS_ONLINE
// #define CAM_TEST

#ifdef ROS_ONLINE
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    
    int frequency = 25;
    rclcpp::Rate loop_rate(frequency);

    // * 加载相机端口并实例化相机(0426 已迁移至类内部直接获取端口)

    // TODO 读取目标球种类
    // int ballType = 0;
    // if(nh.getParam("ballType", ballType)){ std::cout << "ballType: " << ballType << std::endl; }else{
    //     ROS_ERROR("Failed to get param 'ballType'");    }

    MINI_CAM myCam = MINI_CAM(CAM_B_USE);

    int ctrl = 0;

    #ifndef CAM_TEST
    while(rclcpp::ok() && ctrl != 'q'){    
        myCam.ros_spin_some();
        myCam.get_image(true);
        myCam.processer.rgb2hsv();
        myCam.processer.get_hsv_mean(5, false);
        myCam.typeJudge();
        ctrl = cv::waitKey(int(1000/frequency));
        loop_rate.sleep();
    }
    #else
    
    while(ctrl != 'q'){
        myCam.ros_spin_some();
        ctrl = cv::waitKey(1);
        myCam.get_image(true);
        // myCam.processer.rgb2hsv();
        // myCam.processer.get_hsv_mean(10, true);
        switch(ctrl){
            case 's':
                myCam.save_image("/home/vulcan/Robocon/R2_robot/HUST_R3_ROS2/imageTest/usb");
                // 只保存一次
                ctrl = 0;
                break;
            case 'q':
                break;
            case 'a':
                myCam.processer.rgb2hsv();
                myCam.processer.get_hsv_mean(10, true);
                break;
            default:
                break;
        }
    }
    #endif

    
}
#else
// TODO：读取保存的离线图像用来测试算法
int main(int argc, char **argv){
    int nameCount = 5;
    std::string nameBac = ".png";

    IMG_PROCESS processer;
    // // processer.load_img(IMG_PATH, std::to_string(nameCount) + nameBac);
    
    int ctrl = 'a';
    cv::Mat hsvMean;

    while(ctrl != 'q'){
        if(processer.oriImg.empty() == false) cv::imshow("oriImg", processer.oriImg);
        switch(ctrl){
            case 'a':
                nameCount++;
                processer.load_img(IMG_PATH, std::to_string(nameCount) + nameBac);
                processer.rgb2hsv(&processer.oriImg, &processer.hsvImg);
                hsvMean = processer.get_hsv_mean(&processer.hsvImg, 10, true);
                ctrl = 0;
                break;
            case 'q':
                break;
            default:
                // cout<<"ctrl: "<<ctrl<<endl;
                break;
        }
        ctrl = cv::waitKey(1);
    }
}

#endif


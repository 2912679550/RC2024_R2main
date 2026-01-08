#ifndef CHASSIS_CTRL_HPP
#define CHASSIS_CTRL_HPP

// * systeam header file
#include <iostream>
#include <vector>

// * user header file
#include "r2_chassis/chassisMathParam.hpp"
#include "channel.hpp"
#include "public_function/public.hpp"

// * ros2 header file
#include "rclcpp/rclcpp.hpp"

// * ros2 generated header file
#include "comlib_pkg/msg/pc2_chassis.hpp" 
#include "comlib_pkg/msg/chassis2_pc.hpp"
#include "yolov5_openvino/msg/ballpos.hpp"
#include "yolov5_openvino/msg/cam_a_use.hpp"

#define USBA_TARGET_BALL_COUNT 5 // 连续5次都没有目标球时才清空目标球容器，否则保存历史容器
#define TARGET_CHANGE_COUNT 80 //100  // 连续5次在上一次的目标之外时，才会更改阈值发送当先位置
#define TARGET_CHANGE_VALUE 200.0 // 目标位置坐标修改的距离阈值，当连续超过这个阈值时，才会发布新的期望位置
#define REQ_VIBRATE_VALUE 160.0  // 当前请求发布的目标位置在上一次发布的位置阈值之内时，进行计数并判断期望坐标是否振荡
#define REQ_VIBRATE_COUNT 50 // 80  // 连续5次在上一次的目标之内时，才会判断是否振荡

#define PLAN_SMOTH_KINECT
#define LINE_VALUE 1 // 1为计算去就价值函数时使用直线距离，0为使用贝塞尔曲线距离

// // * BTC header file
// #include "behaviortree_cpp/bt_factory.h"

// 公用的球信息
extern std::vector<BALL_INFO> purple_info_kinect;
extern std::vector<BALL_INFO> own_info_kinect;
extern std::vector<BALL_INFO> purple_info_camA;
extern std::vector<BALL_INFO> own_info_camA;
// 公用底盘位置与位姿信息
extern float chassis_pos_x;
extern float chassis_pos_y;
extern float chassis_pose;
extern bool chassis_nav_finish;

class CHASSIS_CTRL
{
public:
    CHASSIS_CTRL(int ballType);
    CHASSIS_CTRL(rclcpp::Node::SharedPtr nodeIn = nullptr);
    void ros_spin_some(){ rclcpp::spin_some(node); };
    int ownBallType = RED_BALL;

    float target_x = 0.0;
    float target_y = 0.0;
    float target_pose = 0.0;
    float target_dis = 0.0; // 目标位置与当前位置的距离,在taarget发布中更新
    bool targetPlanned = false;  // kinect规划中根据跑动距离实时调控规划终点的发布，当false时进行kinect的重新计算，目前计划在小相机视野中有球时将其置为false
    int target_nav_num = 0;

    POINT_XY targetBall; // 存储相机中筛选出的目标球（用以送入求解计算函数）

    // float target_x_last = 0.0;
    // float target_y_last = 0.0;
    // float target_pose_last = 0.0;
    
    bool target_plan_kinect(bool pub = true);
    bool target_plan_camA(bool pub = true);
    // 放球后清空kinect与usb相机的球缓存
    bool twoCamBallClean();

    void pubNavMsg(int navNum);
    void pubTargetPos(float x, float y, float pose,bool useStableJudge = true); // 发布目标位置与位姿信息
    void chassisTargetReset();

private:
    // 内部存储记录从kinect视野中选择到的期望球的坐标
    // float targetBallKinectX = 0.0;
    // float targetBallKinectY = 0.0;
    // bool kinectHadBall = false; // 记录kinect视野中是否出现过目标球

    rclcpp::Node::SharedPtr node;
    rclcpp::Publisher<comlib_pkg::msg::Pc2Chassis>::SharedPtr chassis_pc2stm_pub;
    rclcpp::Subscription<comlib_pkg::msg::Chassis2Pc>::SharedPtr chassis_stm2pc_sub;
    rclcpp::Subscription<yolov5_openvino::msg::Ballpos>::SharedPtr ball_pos_sub;
    rclcpp::Subscription<yolov5_openvino::msg::CamAUse>::SharedPtr camAUse_sub;

    void chassis_callback(const comlib_pkg::msg::Chassis2Pc::SharedPtr msg); // 底盘回传信息处理
    void ball_pos_callback(const yolov5_openvino::msg::Ballpos::SharedPtr msg);       // 球位置信息处理
    void camAUseCallback(const yolov5_openvino::msg::CamAUse::SharedPtr msg); // 小相机使用信息处理
    float ownBallTimeCost(BALL_INFO ball); // 计算取得选定的己方球的时间成本
    
    bool targetBallStable(POINT_XY ball); // 判断目标球是否振荡

    bool targetPosCal(bool pub);
};

#endif

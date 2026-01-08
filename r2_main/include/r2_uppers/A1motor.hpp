#ifndef A1MOTOR_HPP
#define A1MOTOR_HPP


#include <iostream>
#include "rclcpp/rclcpp.hpp"
#include "public_function/Timer.hpp"
#include "r2_uppers/Filter.hpp"
#include "r2_main/msg/motor_msg.hpp"
#include "r2_main/msg/motor_msg_back.hpp"
#include <string>
#include "public_function/public.hpp"
#include "channel.hpp"


#define REDUC_TATIO 9.1
#define POS_MODE 10
#define SPEED_MODE 10
#define MAX_TORQUE 250.0/9.1 //30.0
#define MAX_W 250.0 //30.0
#define MAX_KP 16.0 //30.0
#define MAX_KW 32.0 //30.0
#define MAX_POS 823549 //30.0


#define LOW_POS     0
#define MID_POS     1
#define HIGH_POS    2
const float speed2PosList[3][6] = {
    //0   1     2      3      4     5
    // 速度环
    // 速度，速度刚度，位置，位置P，位置D，速度切换位置阈值
    {1.5, 15.0, -0.05,  0.03, 0.15, 0.02},
    {1.5, 15.0 , -0.4 , 0.05, 0.15, 0.05},
    {2.5, 15.0 , -1.34 , 0.10, 0.15, 0.03}
};

// ! 用于定义存储电机的消息结构，按照A1的ID逻辑，一个容器最多可以存3个电机（3个id）
struct STATE{
    float pos = 0.0; //当前角度
    float speed = 0.0; //当前速度
    float torque = 0.0; //当前力矩
};

struct SINGLE_MOTOR{
    int dir = 1; // 电机方向
    float caliPos = 0.0; // 标定角度
    float zeroMath = 0.0; // 人为设定标定时在数学上的角度值，执行标定后，电机反馈的位置减去caliPos应该等于zeroMath
    bool caliFlag = false; // 标定标志
    STATE currentState;
    STATE lastState;
};

class A1_MOTORS_CONTROLLER
{
public:
    A1_MOTORS_CONTROLLER(){}; // 默认构造函数
    A1_MOTORS_CONTROLLER(std::string channel_pub, std::string channel_sub, rclcpp::Node::SharedPtr node = nullptr);
    SINGLE_MOTOR motors[2];

    // TODO ROS 处理
    void ros_spin_some();
    // TODO  跑速度环，小于阈值时，切换到位置控制,输入绝对速度、速度环Kd、位置、位置环Kp、位置环Kd以及位置阈值
    void set_speed2pos(int ctrlNum);
    void set_speed2pos(float absSpeed, float KdSpeed , float pos, float KpPos = 0.1, float KdPos = 0.05 , float threshold = 0.05); 

    void set_pos_both(float pos , float Kp, float Kd);          // TODO  设置两个电机的位置
    void set_speed_both(float speed, float Kd);                 // TODO  设置两个电机的速度
    void set_pos(int id , float pos, float Kp, float Kd);       // TODO  设置位置
    void set_speed(int id, float speed, float Kd);              // TODO  设置速度
    void set_torque(int id, float torque);                      // TODO  设置力矩
    void set_pose_torque(int id, float pos, float torque, 
                        float Kp, float Kd);                    // TODO  设置位置加力矩
    void set_damper(int id, float Kd);                          // TODO  设置阻尼
    void zero_torque(int id);                                   // TODO  零力矩

    void motor_calibrate();                                     // TODO  电机标定
    rclcpp::Node::SharedPtr node;   
    rclcpp::Publisher<r2_main::msg::MotorMsg>::SharedPtr motorPub;
    rclcpp::Subscription<r2_main::msg::MotorMsgBack>::SharedPtr motorSub;
private:

    MYTIMER motorTimer; // 计时器
    SinglePoleFilter LowPassFilter; // 低通滤波器
    KalmanFilter MyKalmanFilter;    // 卡尔曼滤波器

    
    void motor_callback(const r2_main::msg::MotorMsgBack::SharedPtr msg); // TODO  电机反馈回调函数

    // void motor_callback(const r2_main::motorMsgBack::ConstPtr &msg);
};

#endif

#ifndef TIMER_
#define TIMER_
// #define USE_ROS1
#define USE_ROS2

#ifdef USE_ROS1
#include "ros/ros.h"
#endif

#ifdef USE_ROS2
#include "rclcpp/rclcpp.hpp"
#endif

#include <iostream>
#include <time.h>


#define TTY_PATH            "/dev/tty"
#define STTY_US             "stty raw -echo -F "
#define STTY_DEF            "stty -raw echo -F "

using namespace std;

// 自定义定时器类，如果输入double类型，单位为ms的时间参数，
// // 则定时器会自动从 0～该时间 进行循环
// 如果输入值为-1，则定时器为开环计时状态，输出值为reset函数执行后到调用时的时间间隔，
//  // 需要在定时器外部设置循环等逻辑来reset定时器
class MYTIMER{
    public:
        MYTIMER(/* double input */);
        #ifdef USE_ROS2
        // ROS2下只能通过spin_some(node)来处理指定节点的消息，所以需要传入节点，这里采用重载函数的方式
        MYTIMER(rclcpp::Node::SharedPtr node);
        #endif
        double ResetTime = -1; //reset默认不使用
        void reset();
        int touchnum = 0;

        double get_ms();
        double get_sec();
        double get_us();
        double get_ms_duration(bool print = false); 

        void delay_ms(float DelayTime);
        void delay_us(float DelayTime);
         
    private:
        #ifdef USE_ROS2
        rclcpp::Node::SharedPtr node = nullptr;
        #endif
        double duration_last = 0;
        double duration_now = 0;
        double CurrentTime_ms = 0;
        double CurrentTime_sec = 0;
        double CurrentTime_us = 0;
        timespec Start;
        timespec End;
};



#endif
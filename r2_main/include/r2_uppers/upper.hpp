#ifndef UPPER_HPP
#define UPPER_HPP
#include "rclcpp/rclcpp.hpp"
#include <iostream>
#include <string>
#include "r2_uppers/A1motor.hpp"
#include "r2_main/msg/cam_b_use.hpp"
#include "comlib_pkg/msg/upper_pc2_stm.hpp"
#include "comlib_pkg/msg/upper_stm2_pc.hpp"

enum UPPER_STATE{
    DEFAULT = 0,
    GETING_BALL = 1,
    THROWING_BALL = 2,
    PUTTING_BALL = 3,
};

class UPPER_CTRL{
public:
    UPPER_CTRL(rclcpp::Node::SharedPtr nodeIn);
    UPPER_CTRL();
    // UPPER_CTRL(int ballType = RED_BALL);
    UPPER_STATE nowState = DEFAULT;
    // * 夹爪相关
    bool isBallInJaw = false;
    bool currentAble2Put = false;
    // * 球逻辑相关
    int ownBallType = EMPTY;
    int currentBallType = EMPTY;
    // 滚轮与摩擦带转速
    float expRollerSpeed = 0;
    float expTapeSpeed = 0;

    A1_MOTORS_CONTROLLER* motorCtrl;
    void set_roller_tape(float rollerSpeed, float tapeSpeed, bool autoSend = true);
    void send2stm();
    void upperRun();
    void ros_spin_some(){ 
        rclcpp::spin_some(node);
        motorCtrl->ros_spin_some();
    };

private:
    rclcpp::Node::SharedPtr node;
    rclcpp::Publisher<comlib_pkg::msg::UpperPc2Stm>::SharedPtr pc2stm;
    rclcpp::Subscription<comlib_pkg::msg::UpperStm2Pc>::SharedPtr stm2pc;
    rclcpp::Subscription<r2_main::msg::CamBUse>::SharedPtr miniCam;
    MYTIMER upperTimer;

    void stm2pcCallback(const comlib_pkg::msg::UpperStm2Pc::SharedPtr msg);
    void camBUseCallback(const r2_main::msg::CamBUse::SharedPtr msg);
};

#endif
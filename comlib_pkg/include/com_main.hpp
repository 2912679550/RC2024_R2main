#ifndef COM_MAIN_HPP
#define COM_MAIN_HPP

#include <iostream>
#include "rclcpp/rclcpp.hpp"
#include "MySerialPort.hpp"
#include "com_prop.hpp"
#include "comlib_pkg/msg/upper_pc2_stm.hpp"
#include "comlib_pkg/msg/upper_stm2_pc.hpp"

#include "comlib_pkg/msg/pc2_chassis.hpp"
#include "comlib_pkg/msg/chassis2_pc.hpp"
#include "comlib_pkg/msg/mid3602_pc.hpp"
#include "comlib_pkg/msg/ball_num.hpp"

extern rclcpp::Publisher<comlib_pkg::msg::UpperStm2Pc>::SharedPtr upper_stm2pc_pub;
extern rclcpp::Subscription<comlib_pkg::msg::UpperPc2Stm>::SharedPtr upper_pc2stm_sub;
extern rclcpp::Publisher<comlib_pkg::msg::BallNum>::SharedPtr upper_ball_num_pub;
extern MySerialPort upper_serial;

extern rclcpp::Publisher<comlib_pkg::msg::Chassis2Pc>::SharedPtr chassis_stm2pc_pub;
extern rclcpp::Subscription<comlib_pkg::msg::Pc2Chassis>::SharedPtr chassis_pc2stm_sub;
extern MySerialPort chassis_serial;
comlib_pkg::msg::UpperStm2Pc stm2pc_msg;
comlib_pkg::msg::BallNum ballNum;
void upper_serial_receive(COM_Frame *RecFrame)
{
    switch (RecFrame->Prop)
    {
        case BALL_IN_JAW:
            stm2pc_msg.is_ball_in_jaw = RecFrame->Data.int8_ts[0] > 0 ? true : false;
            // std::cout << "isBallInJaw: " << stm2pc_msg.is_ball_in_jaw << std::endl;
            upper_stm2pc_pub->publish(stm2pc_msg);
            break;
        case BALL_NUMBER:
            // std::cout << "purple Num :" << purpleNum << std::endl;
            // std::cout << "Own Num :" << ownNum << std::endl;
            ballNum.purple_num = RecFrame->Data.int8_ts[0];
            ballNum.own_num = RecFrame->Data.int8_ts[1];
            upper_ball_num_pub->publish(ballNum);
            break;
        default:
            break;
    }
}

void chassis_serial_receive(COM_Frame *RecFrame)
{
    static float posX = 0.0;
    static float posY = 0.0;
    static float pose = 0.0;
    static bool nav_finish = false;

    switch (RecFrame->Prop)
    {
    case LOCATE:
        posX = RecFrame->Data.floats_ts[0];
        posY = RecFrame->Data.floats_ts[1];
        pose = RecFrame->Data.floats_ts[2] * 3.1415926 / 180.0;
        // std::cout << "posX: " << posX << " posY: " << posY << " pose: " << pose << std::endl;
        break;
    case NAV_FINISH:
        if (RecFrame->Data.int8_ts[0] <= 10)  nav_finish = true;
        else nav_finish = false;
        break;
    default:
        break;
    }
    comlib_pkg::msg::Chassis2Pc stm2pc_msg;
    stm2pc_msg.pos_x = posX;
    stm2pc_msg.pos_y = posY;
    stm2pc_msg.pose = pose;
    stm2pc_msg.nav_finish = nav_finish;
    chassis_stm2pc_pub->publish(stm2pc_msg);
}

void upper_pc2stm_callback(const comlib_pkg::msg::UpperPc2Stm::SharedPtr msg)
{
    // std::cout<<"upper_pc2stm_callback"<<std::endl;
    COM_Frame SendFrame;
    SendFrame.Prop = BALLTYPE_ABLE2PUT;
    SendFrame.Length = 1;
    uint8_t data        =               0b00000000;
    if(msg->ball_type == 1)     data |= 0b00000001;
    if(msg->able2put == true)   data |= 0b00000010;
    SendFrame.Data.int8_ts[0] = data;
    upper_serial.FRAME_Send(&SendFrame);
    // 延时1ms
    rclcpp::sleep_for(std::chrono::milliseconds(3));
    COM_Frame SendFrame_b;
    SendFrame_b.Prop = SPEED_CTRL;
    SendFrame_b.Length = 8;
    SendFrame_b.Data.floats_ts[0] = msg->roller_speed;
    SendFrame_b.Data.floats_ts[1] = msg->tape_speed;
    upper_serial.FRAME_Send(&SendFrame_b);
}

void chassis_pc2stm_callback(const comlib_pkg::msg::Pc2Chassis::SharedPtr msg){
    COM_Frame SendFrame;
    if(msg->target_pos_x < 10 && msg->target_pos_y < 10){
        SendFrame.Prop = NAV_PATH;
        SendFrame.Length = 1;
        SendFrame.Data.int8_ts[0] = int(msg->target_pose);
    }else{
        SendFrame.Prop = TARGET_INFO;
        SendFrame.Length = 12;
        SendFrame.Data.floats_ts[0] = msg->target_pos_x;
        SendFrame.Data.floats_ts[1] = msg->target_pos_y;
        SendFrame.Data.floats_ts[2] = msg->target_pose;
    }
    chassis_serial.FRAME_Send(&SendFrame);
}

void mid360_callback(const comlib_pkg::msg::Mid3602Pc::SharedPtr msg){
    COM_Frame SendFrame;
    SendFrame.Length = 8;
	SendFrame.Prop = Mid360Radar_location;
    SendFrame.Data.floats_ts[0] = msg->pos_x;
    SendFrame.Data.floats_ts[1] = msg->pos_y;

    chassis_serial.FRAME_Send(&SendFrame);
    std::cout << "发送雷达位置：   "<<  SendFrame.Data.floats_ts[0] << " , " << SendFrame.Data.floats_ts[1] << std::endl;
}

#endif

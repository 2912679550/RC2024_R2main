#include "rclcpp/rclcpp.hpp"
#include "com_main.hpp"
#include <iostream>
#include "string.h"

rclcpp::Publisher<comlib_pkg::msg::UpperStm2Pc>::SharedPtr upper_stm2pc_pub;
rclcpp::Subscription<comlib_pkg::msg::UpperPc2Stm>::SharedPtr upper_pc2stm_sub;
rclcpp::Publisher<comlib_pkg::msg::BallNum>::SharedPtr upper_ball_num_pub;
MySerialPort upper_serial;

rclcpp::Publisher<comlib_pkg::msg::Chassis2Pc>::SharedPtr chassis_stm2pc_pub;
rclcpp::Subscription<comlib_pkg::msg::Pc2Chassis>::SharedPtr chassis_pc2stm_sub;
rclcpp::Subscription<comlib_pkg::msg::Mid3602Pc>::SharedPtr mid360_2pc_sub;
MySerialPort chassis_serial;

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::Node::SharedPtr node = rclcpp::Node::make_shared("comlib_node");
    rclcpp::Rate loop_rate(500);

    // TODO 实例化发布者与接收者
    upper_pc2stm_sub = node->create_subscription<comlib_pkg::msg::UpperPc2Stm>("upper_pc2stm", 1, upper_pc2stm_callback);
    upper_stm2pc_pub = node->create_publisher<comlib_pkg::msg::UpperStm2Pc>("upper_stm2pc", 10);
    upper_ball_num_pub = node->create_publisher<comlib_pkg::msg::BallNum>("upper_ball_num",2);

    chassis_pc2stm_sub = node->create_subscription<comlib_pkg::msg::Pc2Chassis>("chassis_pc2stm", 1, chassis_pc2stm_callback);
    
    chassis_stm2pc_pub = node->create_publisher<comlib_pkg::msg::Chassis2Pc>("chassis_stm2pc", 10);

    mid360_2pc_sub = node->create_subscription<comlib_pkg::msg::Mid3602Pc>("mid360_locate", 1, mid360_callback);

    // TODO 获取上层串口名称
    std::string upper_port;
    node->declare_parameter<std::string>("upper_port", "/dev/ttyUSB0");
    if(node->get_parameter("upper_port", upper_port)) std::cout << "\033[1;32mupper_serial port:  " << upper_port << "\033[0m"<< std::endl;
    else RCLCPP_ERROR(node->get_logger(),"Failed to get param 'upper_port'");

    // TODO 获取底盘串口名称
    std::string chassis_port;
    node->declare_parameter<std::string>("chassis_port", "/dev/ttyUSB1");
    if(node->get_parameter("chassis_port", chassis_port)) std::cout << "\033[1;32mchassis_serial port:  " << chassis_port << "\033[0m"<< std::endl;
    else RCLCPP_ERROR(node->get_logger(),"Failed to get param 'chassis_port'");

    // TODO 打开两个串口
    // 打开上层串口
    upper_serial = MySerialPort(upper_port.c_str());
    if(! upper_serial.openport()) {
        RCLCPP_ERROR(node->get_logger(),"Failed to open upper_serial port");
        return 0;
    }else std::cout << "\033[1;32mupper_serial port opened\033[0m" << std::endl;
    upper_serial.setoptions(115200, 8, 'N', 1);
    upper_serial.SetProcessData(upper_serial_receive);

    // 打开底盘串口
    chassis_serial = MySerialPort(chassis_port.c_str());
    if(! chassis_serial.openport()) {
        RCLCPP_ERROR(node->get_logger(),"Failed to open chassis_serial port");
        return 0;
    }else std::cout << "\033[1;32mchassis_serial port opened\033[0m" << std::endl;
    chassis_serial.setoptions(460800, 8, 'N', 1);
    chassis_serial.SetProcessData(chassis_serial_receive);

    while(rclcpp::ok()){
        rclcpp::spin_some(node);
        do{/* std::cout<<"port\t" <<upper_port   <<" receiving~"<<std::endl; */}while(upper_serial.FRAME_ReceiveCall());
        do{/* std::cout<<"port\t" <<chassis_port <<" receiving~"<<std::endl; */}while(chassis_serial.FRAME_ReceiveCall());
        loop_rate.sleep();
    }
    return 0;
}
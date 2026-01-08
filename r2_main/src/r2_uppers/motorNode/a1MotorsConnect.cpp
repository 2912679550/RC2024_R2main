#include "r2_uppers/A1motor.hpp"
#include "serialPort/SerialPort.h"

rclcpp::Publisher<r2_main::msg::MotorMsgBack>::SharedPtr a1BackPub;
rclcpp::Subscription<r2_main::msg::MotorMsg>::SharedPtr a1CtrlSub;
r2_main::msg::MotorMsg cmdMsg;
r2_main::msg::MotorMsgBack backMsg;

SerialPort* serialPort;

MOTOR_send cmdSend;
MOTOR_recv dataRecv;

void motor_callback(const r2_main::msg::MotorMsg::SharedPtr  msg){
    cmdMsg = *msg;
    cmdSend.id = cmdMsg.id;
    cmdSend.mode = cmdMsg.mode;
    cmdSend.Pos = cmdMsg.pos * REDUC_TATIO;
    cmdSend.W = cmdMsg.w * REDUC_TATIO;
    cmdSend.T = LimitProtect(cmdMsg.t / REDUC_TATIO, -MAX_TORQUE, MAX_TORQUE);
    cmdSend.K_P = LimitProtect(cmdMsg.k_p, 0, MAX_KP);
    cmdSend.K_W = LimitProtect(cmdMsg.k_w, 0, MAX_KW);
    int sendFlag = serialPort->sendRecv(&cmdSend, &dataRecv);
    if( !sendFlag) cout<<"!!! Motor "<<cmdMsg.id<<" send failed !!!"<<endl;
    else{
        backMsg.id = dataRecv.motor_id;
        backMsg.pos = dataRecv.Pos / REDUC_TATIO;
        backMsg.w = dataRecv.W / REDUC_TATIO;
        backMsg.t = dataRecv.T * REDUC_TATIO;
        a1BackPub->publish(backMsg);
    }
}

int main(int argc, char** argv){
    std::cout << "\033[1;32m A1 motors controller node start \033[0m"<< std::endl;
    rclcpp::init(argc,argv);
    rclcpp::Node::SharedPtr node = rclcpp::Node::make_shared("a1_motors_controller_main");
    a1CtrlSub = node->create_subscription<r2_main::msg::MotorMsg>(PC_CTRL_A1, 10, motor_callback);
    a1BackPub = node->create_publisher<r2_main::msg::MotorMsgBack>(A1_BACK, 10);
    
    std::string port;
    node->declare_parameter<std::string>("a1Port", "/dev/ttyUSB0");
    if(node->get_parameter("a1Port", port)) std::cout << "\033[1;32m a1Port port:  " << port << "\033[0m"<< std::endl;
    else RCLCPP_ERROR(node->get_logger(),"Failed to get param 'a1Port'");


    serialPort = new SerialPort(port);

    rclcpp::spin(node);
    return 0;
}



// ! 本程序仅用来测试A1电机的位置参数，用于调参使用。参数值的具体定义在头文件"r2_uppers/A1motor.hpp"中
#include "rclcpp/rclcpp.hpp"
#include "r2_uppers/A1motor.hpp"
#include <iostream>
#include <string>

using namespace std;

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::Rate loop_rate(400);
    rclcpp::Node::SharedPtr node = rclcpp::Node::make_shared("A1_motor_main");

    A1_MOTORS_CONTROLLER motorCtrl = A1_MOTORS_CONTROLLER(PC_CTRL_A1, A1_BACK,node);

    bool exitloop = false;
    char control = 0;
    while (!exitloop && rclcpp::ok())
    {
        // ros::spinOnce();
        // motorCtrl.ros_spin_some();
        rclcpp::spin_some(node);
        char temp = get_char();
        control = temp != 0 ? temp : control;

        switch(control){
            case 'c':
                for (int i = 0; i < 200;i++){
                    motorCtrl.ros_spin_some();
                    motorCtrl.zero_torque(0);
                    motorCtrl.zero_torque(1);
                    loop_rate.sleep();
                }
                motorCtrl.motor_calibrate();
                control = 's';
                break;
            case 's':
                motorCtrl.zero_torque(0);
                motorCtrl.zero_torque(1);
                cout<<"Position motor 0:\t"<<motorCtrl.motors[0].currentState.pos<<endl;
                cout<<"Speed motor 0:\t"<<motorCtrl.motors[0].currentState.speed<<endl;
                cout<<"Position motor 1:\t"<<motorCtrl.motors[1].currentState.pos<<endl;
                cout<<"Speed motor 1:\t"<<motorCtrl.motors[1].currentState.speed<<endl;
                break;
            case 'w':
                // 最低位置
                motorCtrl.set_speed2pos(LOW_POS);
                // cout<<"Position motor 0:\t"<<motorCtrl.motors[0].currentState.pos<<endl;
                // cout<<"Position motor 1:\t"<<motorCtrl.motors[1].currentState.pos<<endl;
                break;
            case 'a':
                // 中间位置
                motorCtrl.set_speed2pos(MID_POS);
                // cout<<"Position motor 0:\t"<<motorCtrl.motors[0].currentState.pos<<endl;
                // cout<<"Position motor 1:\t"<<motorCtrl.motors[1].currentState.pos<<endl;
                break;
            case 'd':
                // 最高位置
                motorCtrl.set_speed2pos(HIGH_POS);
                // cout<<"Position motor 0:\t"<<motorCtrl.motors[0].currentState.pos<<endl;
                // cout<<"Position motor 1:\t"<<motorCtrl.motors[1].currentState.pos<<endl;
                break;
            case 'q':
                exitloop = true;
                break;
            default:
                break;
        }
    }
}
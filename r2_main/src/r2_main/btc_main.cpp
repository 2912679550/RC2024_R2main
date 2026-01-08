#include "btc_ctrl/btc_ctrl.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::Node::SharedPtr node = rclcpp::Node::make_shared("r2_btc_main");
    rclcpp::Rate loop_rate(400);

    int ballType = 0;
    node->declare_parameter<int>("ballType", RED_BALL);
    if(node->get_parameter("ballType", ballType)) std::cout << "\033[1;32m ballType:  " << ballType << "\033[0m"<< std::endl;
    else RCLCPP_ERROR(node->get_logger(),"Failed to get param 'upper_port'");

    if(ballType == RED_BALL) std::cout<<"\033[1;31m RED BALL Target  \033[0m"<<std::endl;
    else if(ballType == BLUE_BALL)std::cout<<"\033[1;34m BLUE BALL Target  \033[0m"<<std::endl;
    else RCLCPP_ERROR(node->get_logger(),"Wrong Type 'ballType'");
    
    R2_CTRL r2_ctrl = R2_CTRL(ballType,node);

    bool exitloop = false;
    char control = 0;
    while (!exitloop && rclcpp::ok())
    {
        // ros::spinOnce();
        r2_ctrl.ros_spin_some();
        // rclcpp::spin_some(node);
        char temp = get_char();
        control = temp != 0 ? temp : control;

        switch(control){
            case 's':
                // system("clear");
                std::cout << "\033[1;34m ======= New BTC Turn IN ======= \033[0m" << std::endl;
                r2_ctrl.ballQueueCorrect();
                std::cout << "== Tree Node Queue Running!! : \t=="<< std::endl;
                r2_ctrl.treeRun();
                std::cout << "== Tree Node Queue End!! : \t=="<< std::endl;
                // TODO 打印一些关键信息
                r2_ctrl.printInform();
                break;
            case 'r':
                r2_ctrl.upperCtrl->motorCtrl->set_speed2pos(LOW_POS);
                r2_ctrl.upperCtrl->set_roller_tape(-0.9, -0.95);
                break;
            case 'a':
                r2_ctrl.upperCtrl->motorCtrl->set_speed2pos(HIGH_POS);
                r2_ctrl.upperCtrl->set_roller_tape(0.0, 0.0);
                if(chassis_nav_finish == true) control = 's';
                break;
            default:
                r2_ctrl.upperCtrl->set_roller_tape(0.0, 0.0);
                r2_ctrl.upperCtrl->motorCtrl->zero_torque(0);
                r2_ctrl.upperCtrl->motorCtrl->zero_torque(1);
                break;
        }
        loop_rate.sleep();
    }
}
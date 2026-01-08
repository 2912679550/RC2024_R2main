#include "r2_uppers/upper.hpp"

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::Node::SharedPtr node = rclcpp::Node::make_shared("UPPER_main");
    rclcpp::Rate loop_rate(400);

    // TODO 获取球的种类信息参数
    int ballType = 0;
    node->declare_parameter<int>("ballType", 0);
    if(node->get_parameter("ballType", ballType)) std::cout << "\033[1;32m ballType:  " << ballType << "\033[0m"<< std::endl;
    else RCLCPP_ERROR(node->get_logger(),"Failed to get param 'upper_port'");

    UPPER_CTRL* myUpper = new UPPER_CTRL(node);

    if(ballType == RED_BALL) {
        myUpper->ownBallType = RED_BALL;
        std::cout<<"\033[1;31m RED BALL Target  \033[0m"<<std::endl;
    }
    else if(ballType == BLUE_BALL) {
        myUpper->ownBallType = BLUE_BALL;
        std::cout<<"\033[1;34m BLUE BALL Target  \033[0m"<<std::endl;
    }
    else RCLCPP_ERROR(node->get_logger(),"Wrong Type 'ballType'");
    

    bool exitloop = false;
    char control = 0;
    std::cout << "Into While" << std::endl;
    std::cout << "RCLCPP:\t" << rclcpp::ok() << std::endl;
    while (!exitloop && rclcpp::ok())
    {
        
        // myUpper->ros_spin_some();
        rclcpp::spin_some(node);
        char temp;
        temp = get_char();
        // std::cin >> temp;
        control = temp != 0 ? temp : control;
        // cout<<"isBallInJaw: "<<myUpper->isBallInJaw<<endl;
        switch(control){
            case 'w':
                myUpper->expRollerSpeed = 0.2;
                myUpper->expTapeSpeed = 0.2;
                myUpper->send2stm();
                break;
            case 's':
                myUpper->expRollerSpeed = -0.2;
                myUpper->expTapeSpeed = -0.2;
                myUpper->send2stm();
                break;
            case 'r':
                myUpper->nowState = GETING_BALL;
                control = 'R';
                break;
            case 'R':
                myUpper->upperRun();
                break;
            default:
                myUpper->nowState = DEFAULT;
                myUpper->upperRun();
                std::cout << "Position 0: \t" << myUpper->motorCtrl->motors[0].currentState.pos << std::endl;
                std::cout << "Position 1: \t" << myUpper->motorCtrl->motors[1].currentState.pos << std::endl;
                break;
            }
        loop_rate.sleep();
    }
}



#include "r2_chassis/chassisCtrl.hpp"

using namespace std;

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::Node::SharedPtr node = rclcpp::Node::make_shared("chassis_test");
    rclcpp::Rate loop_rate(200);

    int ballType = 0;
    node->declare_parameter<int>("ballType", BLUE_BALL);
    if(node->get_parameter("ballType", ballType)) std::cout << "\033[1;32m ballType:  " << ballType << "\033[0m"<< std::endl;
    else RCLCPP_ERROR(node->get_logger(),"Failed to get param 'upper_port'");

    if(ballType == RED_BALL) std::cout<<"\033[1;31m RED BALL Target  \033[0m"<<std::endl;
    else if(ballType == BLUE_BALL)std::cout<<"\033[1;34m BLUE BALL Target  \033[0m"<<std::endl;
    else RCLCPP_ERROR(node->get_logger(),"Wrong Type 'ballType'");
    CHASSIS_CTRL chassisCtrl = CHASSIS_CTRL(ballType);

    bool exitloop = false;
    char control = 0;
    while (!exitloop && rclcpp::ok())
    {
        // ros::spinOnce();
        chassisCtrl.ros_spin_some();
        char temp = get_char();
        control = temp != 0 ? temp : control;

        switch(control){

            case 'w':
                cout << "camA 内目标球的数量:\t" << own_info_camA.size() << endl;
                cout << "Kinect 内目标球的数量:\t" << own_info_kinect.size() << endl;
                if (chassisCtrl.target_plan_camA() == true)
                {
                    cout<<"CamA Target X:\t"<<chassisCtrl.target_x << endl;
                    cout<<"CamA Target Y:\t"<<chassisCtrl.target_y << endl;
                    break;
                }
                else if (chassisCtrl.target_plan_kinect() == true)
                {
                    // 打印当前底盘信息
                    // std::cout << "\033[1;32m chassis_pos_x:  \t" << chassis_pos_x << "\033[0m"<< std::endl;
                    // std::cout << "\033[1;32m chassis_pos_y:  \t" << chassis_pos_y << "\033[0m"<< std::endl;
                    cout<<"Kinect Target X:\t"<<chassisCtrl.target_x<<endl;
                    cout<<"Kinect Target Y:\t"<<chassisCtrl.target_y<<endl;
                    // cout<<"Target Pose:\t"<<chassisCtrl.target_pose<<endl;
                }
                else
                {
                    cout<<"Target Plan Failed!"<<endl;
                }
                break;
            case 's':
                // 打印当前底盘信息
                std::cout << "\033[1;32m chassis_pos_x:  \t" << chassis_pos_x << "\033[0m"<< std::endl;
                std::cout << "\033[1;32m chassis_pos_y:  \t" << chassis_pos_y << "\033[0m"<< std::endl;
                std::cout << "\033[1;32m chassis_pose:  \t" << chassis_pose << "\033[0m"<< std::endl;
                std::cout << "\033[1;32m chassis_nav_finish:  \t" << chassis_nav_finish << "\033[0m"<< std::endl;
                break;
            default:
                
                break;
        }
    }
}
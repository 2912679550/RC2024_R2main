// * system Header files
#include <iostream>
#include <vector>
#include <string>
#include <opencv2/opencv.hpp>

// * ros2 Header files
#include "rclcpp/rclcpp.hpp"

// * ros2 generated Header files
#include "visualization_msgs/msg/marker.hpp"
#include "comlib_pkg/msg/chassis2_pc.hpp"
#include "comlib_pkg/msg/pc2_chassis.hpp"
#include "yolov5_openvino/msg/ballpos.hpp"

// * user Header files
#include "channel.hpp"
#include "public_function/public.hpp"
#include "r2_chassis/chassisMathParam.hpp"
#include "visual_plant/cv_plant.hpp"



// ! 定义全局变量
std::vector<BALL_INFO>  ball_info;
float chassis_pos_x = 2450.0;
float chassis_pos_y = 10050.0;
float chassis_pose = - 0.5 * PI;
bool ifTargetFinish = false;
float target_x = 0.0;
float target_y = 0.0;
float target_pose = 0.0;



void chassis2pc_callback(comlib_pkg::msg::Chassis2Pc::SharedPtr msg)
{
    chassis_pos_x = msg->pos_x;
    chassis_pos_y = msg->pos_y;
    chassis_pose = msg->pose;
}

void pc2chassis_callback(comlib_pkg::msg::Pc2Chassis::SharedPtr msg)
{
    ifTargetFinish = true;
    target_x = msg->target_pos_x;
    target_y = msg->target_pos_y;
    target_pose = msg->target_pose;
}

void ball_callback(yolov5_openvino::msg::Ballpos::SharedPtr msg){
    ball_info.clear();
    for (int i = 0; i < msg->num;i++){
        BALL_INFO ball;
        float ori_x = msg->x[i];
        float ori_y = msg->y[i];
        ball.type = msg->id[i];
        // // 变换到机器人坐标系
        // float robot_x = ori_x * cos(ANGLE_ROBOT2CAM) - ori_y * sin(ANGLE_ROBOT2CAM) + CAM_X_IN_ROBOT;
        // float robot_y = ori_x * sin(ANGLE_ROBOT2CAM) + ori_y * cos(ANGLE_ROBOT2CAM) + CAM_Y_IN_ROBOT;
        // // 变换到世界坐标系
        // ball.x = robot_x * cos(chassis_pose) - robot_y * sin(chassis_pose) + chassis_pos_x;
        // ball.y = robot_x * sin(chassis_pose) + robot_y * cos(chassis_pose) + chassis_pos_y;
        ball.x = msg->x[i];
        ball.y = msg->y[i];
        ball_info.push_back(ball);
    }
}




int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::Node::SharedPtr node = rclcpp::Node::make_shared("visualUI");
    int hz = 30;
    int timeDuration = 1000 / hz;
    rclcpp::Rate loop_rate(hz);

    auto chassis_sub = node->create_subscription<comlib_pkg::msg::Chassis2Pc>(CHASSIS_STM2PC, 1, chassis2pc_callback);
    auto ball_sub = node->create_subscription<yolov5_openvino::msg::Ballpos>(YOLO_BALL, 1, ball_callback);
    auto target_sub = node->create_subscription<comlib_pkg::msg::Pc2Chassis>(CHASSIS_PC2STM, 1, pc2chassis_callback);

    int ctrlKey = 0;
    CV_PLANTER visualUI(MAX_HEIGHT, MAX_WIDTH);

    while(rclcpp::ok() && ctrlKey != 'q'){
        // ball_info.clear();
        // ifTargetFinish = false;
        rclcpp::spin_some(node);
        visualUI.reset_board();
        for (int i = 0; i < ball_info.size(); i++){
            visualUI.draw_ball(ball_info[i].x, ball_info[i].y, ball_info[i].type);
        }
        visualUI.draw_robot(chassis_pos_x, chassis_pos_y, chassis_pose, false);
        if (ifTargetFinish) visualUI.draw_robot(target_x, target_y, target_pose, true);
        cv::imshow("visualUI", visualUI.plantBoard);
        ctrlKey = cv::waitKey(timeDuration);
        loop_rate.sleep();
    }
}












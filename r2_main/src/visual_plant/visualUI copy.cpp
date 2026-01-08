// * system Header files
#include <iostream>
#include <vector>
#include <string>

// * ros2 Header files
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>


// * ros2 generated Header files
#include "visualization_msgs/msg/marker.hpp"
#include "comlib_pkg/msg/chassis2_pc.hpp"
#include "comlib_pkg/msg/pc2_chassis.hpp"
#include "yolov5_openvino/msg/ball_pos.hpp"

// * user Header files
#include "channel.hpp"
#include "public_function/public.hpp"
#include "r2_chassis/chassisMathParam.hpp"

// ! 定义全局变量
std::vector<BALL_INFO>  ball_info;
std::vector<visualization_msgs::msg::Marker> ball_marker;
float chassis_pos_x = 0.0;
float chassis_pos_y = 0.0;
float chassis_pose = 0.0;


void chassis2pc_callback(comlib_pkg::msg::Chassis2Pc::SharedPtr msg)
{
    chassis_pos_x = msg->pos_x;
    chassis_pos_y = msg->pos_y;
    chassis_pose = msg->pose;
}

void ball_callback(yolov5_openvino::msg::Ballpos::SharedPtr msg){
    ball_info.clear();
    ball_marker.clear();

    for (int i = 0; i < msg->num;i++){
        BALL_INFO ball;
        float ori_x = msg->x[i];
        float ori_y = msg->y[i];
        ball.type = msg->id[i];
        // 变换到机器人坐标系
        float robot_x = ori_x * cos(ANGLE_ROBOT2CAM) - ori_y * sin(ANGLE_ROBOT2CAM) + CAM_X_IN_ROBOT;
        float robot_y = ori_x * sin(ANGLE_ROBOT2CAM) + ori_y * cos(ANGLE_ROBOT2CAM) + CAM_Y_IN_ROBOT;
        // 变换到世界坐标系
        ball.x = robot_x * cos(chassis_pose) - robot_y * sin(chassis_pose) + chassis_pos_x;
        ball.y = robot_x * sin(chassis_pose) + robot_y * cos(chassis_pose) + chassis_pos_y;
        ball_info.push_back(ball);

        // * 绘制信息封装
        visualization_msgs::msg::Marker marker;
        // 在创建Marker时，将所有的Marker都放在同一个坐标帧中
        marker.header.frame_id = "base_link";
        marker.header.stamp = rclcpp::Time();
        marker.ns = "basic_shapes";
        marker.id = i;
        marker.type = visualization_msgs::msg::Marker::SPHERE;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.position.x = ball.x/1000.0;
        marker.pose.position.y = ball.y/1000.0;
        marker.pose.position.z = 0;
        marker.pose.orientation.x = 0.0;
        marker.pose.orientation.y = 0.0;
        marker.pose.orientation.z = 0.0;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = BALL_RADIUS * 2 / 1000; // 设置球的直径 单位m
        marker.scale.y = BALL_RADIUS * 2 / 1000;
        marker.scale.z = BALL_RADIUS * 2 / 1000;
        marker.color.r = 1.0f;
        marker.color.g = 0.0f;
        marker.color.b = 0.0f;
        marker.color.a = 1.0;
        marker.lifetime = rclcpp::Duration(0.1);
        ball_marker.push_back(marker);
    }
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::Node::SharedPtr node = rclcpp::Node::make_shared("visualUI");
    rclcpp::Rate loop_rate(500);

    auto mark_pub = node->create_publisher<visualization_msgs::msg::Marker>("visualization_marker", 10);
    auto chassis_sub = node->create_subscription<comlib_pkg::msg::Chassis2Pc>(CHASSIS_STM2PC, 1, chassis2pc_callback);
    auto ball_sub = node->create_subscription<yolov5_openvino::msg::Ballpos>(YOLO_BALL, 1, ball_callback);
    
    // 在发布Marker之前，发布一个TF消息来描述"base_link"坐标帧与"map"坐标帧之间的关系
    static tf2_ros::TransformBroadcaster tf_broadcaster(node);
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = node->now();
    transform.header.frame_id = "map";
    transform.child_frame_id = "base_link";
    transform.transform.translation.x = 0.0;
    transform.transform.translation.y = 0.0;
    tf2::Quaternion q;
    q.setRPY(0, 0, 0);  // 设置旋转角度
    transform.transform.rotation = tf2::toMsg(q);
    tf_broadcaster.sendTransform(transform);
    
    while(rclcpp::ok()){
        rclcpp::spin_some(node);
        for(auto &marker:ball_marker){
            // std::cout<<"mark now x"<<marker.pose.position.x<<std::endl;
            // std::cout<<"mark now y"<<marker.pose.position.y<<std::endl;

            mark_pub->publish(marker);
        }
        loop_rate.sleep();
    }
}












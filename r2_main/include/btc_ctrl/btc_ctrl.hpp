#ifndef MAIN_BTC_CTRL_HPP
#define MAIN_BTC_CTRL_HPP

// * systeam header file
#include <iostream>
#include <vector>
// #include <queue>

// * ros2 header file
#include "rclcpp/rclcpp.hpp"

// * ros2 generated header file
// #include "yolov5_openvino/msg/cam_a_count.hpp"
#include "yolov5_openvino/msg/mcts_ask.hpp"
#include "yolov5_openvino/msg/d435i_start.hpp"
#include "comlib_pkg/msg/ball_num.hpp"

// * BTC header file
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/action_node.h"
#include "behaviortree_cpp/condition_node.h"
#include "behaviortree_cpp/control_node.h"
#include "behaviortree_cpp/decorator_node.h"

// * user header file
#include "btc_ctrl/btc_tree.hpp"
#include "public_function/public.hpp"
#include "public_function/Timer.hpp"
#include "r2_chassis/chassisCtrl.hpp"
#include "r2_uppers/upper.hpp"
#include "channel.hpp"

#define MAX_BALL_IN_BODY 3  // 定义机身中最多可以存储的球的数量，对应Class中的容器最大大小（会在CallBack中自动保持大小）
#define GREEN_AREA_SEE_GRAN 1  // 使用绿区看框流程


extern bool MCTS_BAC_ENABLE;

struct BALL_BODY{
    int type;
    float lifetime;
};




class R2_CTRL
{
public:
    R2_CTRL(int ballType = RED_BALL,rclcpp::Node::SharedPtr nodeIn = nullptr);
    void ros_spin_some();

    std::vector<int> ballInBody;    // 存储身体中的球的序列，同时包含了球的种类信息

    void treeRun() { tree.tickOnce(); };
    void ballQueueCorrect();
    void printInform();

    UPPER_CTRL* upperCtrl;
    CHASSIS_CTRL* chassisCtrl;
private:
    // * 控制类相关
    int ownBallType = EMPTY;        // 自己的球的种类

    // * 决策相关
    std::vector<float> mctsValue;   // 存储MCTS回传计算的五个框的获胜价值
    bool mctsPlan = false;          // 是否已经计算过MCTS（在身体中没球时被置为false,仅在加权规划函数中可以被置为true）
    bool currentValueUsed = true;   // 是否已经使用过当前的MCTS价值(在回调中会被置为false)
    int storePlanned = 0;           // 规划后的目标球框号，为了方便数组索引，球框号范围为0-4
    float scaleMCTS = 1.0;          // MCTS计算的获胜价值的缩放系数
    float scaleDistance = 0.05;      // 目标框与机器人当前位置的距离的缩放系数

    rclcpp::Node::SharedPtr node;
    rclcpp::Subscription<comlib_pkg::msg::BallNum>::SharedPtr ballNumSub;
    rclcpp::Subscription<yolov5_openvino::msg::MCTSAsk>::SharedPtr mctsAskSub;
    rclcpp::Publisher<yolov5_openvino::msg::D435iStart>::SharedPtr D435Pub;

    int choose_store();
    void ballNumCallback(const comlib_pkg::msg::BallNum::SharedPtr msg);
    void mctsAskCallback(const yolov5_openvino::msg::MCTSAsk::SharedPtr msg);

    void printTreeState(int stateIn);
    void openD435i(bool open);

    // ! 行为树相关内部函数
    BT::BehaviorTreeFactory factory;
    BT::Tree tree;
    // * Sequence 1
    BT::NodeStatus ballInJawBody();
    BT::NodeStatus decisionAndNav();   

    // * Condition 2
    BT::NodeStatus inStoreArea();

    // * Sequnce 3
        // Fallback
        BT::NodeStatus ballInCamA();
        BT::NodeStatus ballInKinect();
    BT::NodeStatus navToTarget();
};

#endif 

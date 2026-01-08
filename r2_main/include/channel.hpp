#ifndef CHANNEL_HPP
#define CHANNEL_HPP

#define USE_MCTS 0
// #define UPPER_TEST


// TODO A1电机控制消息与回传数据
#define PC_CTRL_A1 "a1Control"
#define A1_BACK "a1Back"
// TODO 上层小相机识别信息
#define CAM_B_USE "camBUse"
#define CAM_B_COUNT "camBCount"
// TODO 上层串口信息
#define UPPER_PC2STM "upper_pc2stm"
#define UPPER_STM2PC "upper_stm2pc"
#define UPPER_BALL_NUM "upper_ball_num"
// TODO 底盘串口信息
#define CHASSIS_PC2STM "chassis_pc2stm"
#define CHASSIS_STM2PC "chassis_stm2pc"
// TODO Yolo识别信息
#define YOLO_BALL "YoloPosChannel"
// 底盘用小相机
#define CAM_A_USE "/yolov5_openvino/CamAUse"
#define CAM_A_COUNT "/yolov5_openvino/CamACount"
// TODO 决策信息
#define MCTS_DECISION "MCTS_decision"
#define D435START "D435iStart"

#define RED_BALL 2  
#define BLUE_BALL 1 
#define PURPLE_BALL 0
#define EMPTY 0

#endif


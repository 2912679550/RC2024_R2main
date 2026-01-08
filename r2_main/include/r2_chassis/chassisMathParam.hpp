#ifndef CHASSIS_MATH_PARAM_HPP
#define CHASSIS_MATH_PARAM_HPP
#include <math.h>
#include "public_function/public.hpp"

// * CAM A 相机矫正相关
const float CAMA_ROBOT_X_STEP = 10.0; // unit = mm  x方向的矫正步长，注意机器人的x坐标系的方向
const float CAMA_ROBOT_X_DEDAREA = 100.0;   //  uint = mm  , X方向矫正的步长

// * 地图常数
// 五个框的绝对位置
const float BALL_STORE_X[5] = {439.5, 439.5, 439.5, 439.5, 439.5};
const float BALL_STORE_Y[5] = {8550.0, 9300.0, 10050.0, 10800.0, 11550.0};
// 谷仓区的位置范围
const float STORE_X_MAX = 2000.0;
const float STORE_Y_MIN = 8050.0;
#define NAV_OUT_STORE_NUM 5  // 从谷仓区出来的导航编号 


// * 底盘数学尺寸相关，用于kinect规划
const float ROBOT_WIDTH = 600.0; // mm           机器人宽度
const float ROBOT_LENGTH = 600.0;    // mm          机器人长度
const float ROBOT_ROLLER_DIS = 157.25;  // 157.25;  // mm      滚轮到机器人机身端面的距离
const float SAFE_DIS_FAR = 80.0;        // 40.0; // mm                规划终点坐标时会将dis减掉这个值，目的是取保终点可以吸到球
const float SAFE_DIS_NEAR = 40.0; // mm              
const float ROBOT_ROLLER_WIDTH = 311.0; // mm    滚轮宽度
const float ROBOT_ROLLER_RADIUS = 20.0; // 35.0; // mm    滚轮半径
const float STATIC_ROLLER_WIDTH = 200.0; // mm    静态滚轮宽度,当球心坐标的相对值在这个范围内时，可以不改变规划位置

const float ROBOT_OA = sqrt(pow(0.5 * ROBOT_LENGTH, 2) + pow(0.5 * ROBOT_WIDTH, 2)); // mm  机器人外接圆半径
const float ROBOT_ANGLE_OA = atan2(0.5 * ROBOT_WIDTH, 0.5 * ROBOT_LENGTH); // rad  数学模型中的OA与机器人坐标系x轴夹角
const float ROBOT_OE = sqrt(pow(0.5 * ROBOT_LENGTH + ROBOT_ROLLER_DIS, 2) + pow(0.5 * ROBOT_ROLLER_WIDTH, 2)); // mm  机器人外接圆半径
const float ROBOT_ANGLE_OE = atan2(0.5 * ROBOT_ROLLER_WIDTH, 0.5 * ROBOT_LENGTH + ROBOT_ROLLER_DIS); // rad  数学模型中的OE与机器人坐标系x轴夹角

const float BALL_RADIUS = 95.0;         // mm            球的半径
const float SPEED_CHASSIS = 700.0; // mm/s              用于计算取球预估时间时的底盘速度
const float PURPLE_TIME = 1.5; // s                     取到紫球时所产生的时间消耗
const float ADDITION_PURPLE_BALL_TIME = 0.5; // s       多个紫球时每个紫球产生的额外的时间消耗

// * 用于camA规划
const float CAMA_Y_ADJEST_VALUE = ROBOT_LENGTH / 2 + 200.0; // mm 用于CAM A 图像坐标修正时的阈值

const float MAP_X_MAX = 6000.0; // mm              地图最大X
const float MAP_X_MIN = 0.0;    // mm                 地图最小X
const float MAP_Y_MAX = 12050.0; // mm             地图最大Y
const float MAP_Y_MIN = 8050.0;  // mm              地图最小Y

// 定义球心的坐标位置范围，用于后续限制并修正球坐标   2024 05 02
const float BALL_X_MAX = MAP_X_MAX - BALL_RADIUS;
const float BALL_Y_MIN = MAP_Y_MIN + BALL_RADIUS;
const float BALL_Y_MAX = MAP_Y_MAX - BALL_RADIUS;

const float tempX = ( BALL_RADIUS * ROBOT_WIDTH + BALL_RADIUS * sqrt(4.0*pow(ROBOT_ROLLER_DIS,2) + 8.0 * BALL_RADIUS * ROBOT_ROLLER_DIS + pow(ROBOT_WIDTH,2))) /
                    (ROBOT_ROLLER_DIS + 2.0 * BALL_RADIUS); // mm  实际计算结果：tempX = 542.372
const bool USE_BORDER_AD = ROBOT_ROLLER_WIDTH <= tempX ? true : false;

// 根据USE值选择不同的边界值
// 大边界值
const float BORDER_MAX_PARAM = sqrt(pow(BALL_RADIUS + ROBOT_ROLLER_DIS + ROBOT_LENGTH, 2) + pow(0.5 * ROBOT_WIDTH, 2));
const float HALF_BODY_ANGLE_MAX = angle_stand_2pi(atan2(ROBOT_WIDTH/2,BALL_RADIUS + ROBOT_ROLLER_DIS + ROBOT_LENGTH));
// 小边界值
const float BORDER_MIN_PARAM = USE_BORDER_AD ? 
                                sqrt(pow(BALL_RADIUS + ROBOT_ROLLER_DIS, 2) + pow(0.5 * ROBOT_WIDTH, 2)):  // true
                                sqrt(pow(BALL_RADIUS, 2) + pow(0.5 * ROBOT_ROLLER_WIDTH, 2));              // false
const float HALF_BODY_ANGLE_MIN = USE_BORDER_AD ? 
                                // 使用AD边作为小边界时，所求的角对应草图上的角AOM
                                angle_stand_2pi(atan2(ROBOT_WIDTH/2, BALL_RADIUS + ROBOT_ROLLER_DIS)):  // true
                                // 使用EF边作为小边界时，所求的角对应草图上的角EOM
                                angle_stand_2pi(atan2(ROBOT_ROLLER_WIDTH/2, BALL_RADIUS));              // false
// * 坐标变换相关
const float ANGLE_ROBOT2CAM = 0.5 * PI;             // 机器人坐标系旋转到相机坐标系的角度
const float CAM_Y_IN_ROBOT = 0.5 * ROBOT_LENGTH;    // 相机原点在机器人坐标系下的Y坐标
const float CAM_X_IN_ROBOT = 0.0;                   // 相机原点在机器人坐标系下的X坐标


struct BALL_INFO{
    float x;
    float y;
    int type;
};

// ! 定义一些与底盘尺寸相关的坐标限制与修正函数

// 限制目标位置的范围,根据底盘的运动位姿进行限制，返回修正后的目标位置
POINT_XY targetPositionLimit(float x, float y, float pose); 

// 给定球的坐标，返回球坐标系中可取的底盘位姿范围
POINT_XY poseAreaCalculate(float x, float y);

// 给定底盘的位置与位姿，以及目标球的坐标，返回目标球坐标是否在底盘目标位置的可取球范围内
bool ballInAbleArea(float chassis_x, float chassis_y, float chassis_pose, float x, float y);
#endif
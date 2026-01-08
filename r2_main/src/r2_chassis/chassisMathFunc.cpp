#include "r2_chassis/chassisMathParam.hpp"


POINT_XY targetPositionLimit(float x, float y, float pose){
    POINT_XY point;
    float rollerPose = angle_stand_2pi(pose + 0.5 * PI);    // 将机器人位姿转换为执行器朝向位姿
    // * 限制y方向
    // 计算各点在世界坐标系y方向上的分量
    float yValue[6] = {
        ROBOT_OA * sin(rollerPose + ROBOT_ANGLE_OA),            // A点
        ROBOT_OA * sin(rollerPose + PI - ROBOT_ANGLE_OA),       // B点
        ROBOT_OA * sin(rollerPose + PI + ROBOT_ANGLE_OA),       // C点
        ROBOT_OA * sin(rollerPose - ROBOT_ANGLE_OA),            // D点
        ROBOT_OE * sin(rollerPose + ROBOT_ANGLE_OE),            // E点
        ROBOT_OE * sin(rollerPose - ROBOT_ANGLE_OE)             // F点
    };
    if(y > (MAP_Y_MAX + MAP_Y_MIN)/2){
        // 在上半场，与上边界进行判定
        // 查找最大值
        float max = yValue[0];
        for(int i = 1; i < 6; i++){
            if(yValue[i] > max) max = yValue[i];
        }
        // 限制
        if(y > MAP_Y_MAX - max - ROBOT_ROLLER_RADIUS) 
            y = MAP_Y_MAX - max - ROBOT_ROLLER_RADIUS;
    }else{
        // 在下半场，与下边界进行判定
        // 查找最小值
        float min = yValue[0];
        for(int i = 1; i < 6; i++){
            if(yValue[i] < min) min = yValue[i];
        }
        // 限制
        if(y < MAP_Y_MIN + abs(min) + ROBOT_ROLLER_RADIUS)
            y = MAP_Y_MIN + abs(min) + ROBOT_ROLLER_RADIUS;
    }
    // * 限制x方向
    // 计算各点在世界坐标系x方向上的分量
    float xValue[6] = {
        ROBOT_OA * cos(rollerPose + ROBOT_ANGLE_OA),            // A点
        ROBOT_OA * cos(rollerPose + PI - ROBOT_ANGLE_OA),       // B点
        ROBOT_OA * cos(rollerPose + PI + ROBOT_ANGLE_OA),       // C点
        ROBOT_OA * cos(rollerPose - ROBOT_ANGLE_OA),            // D点
        ROBOT_OE * cos(rollerPose + ROBOT_ANGLE_OE),            // E点
        ROBOT_OE * cos(rollerPose - ROBOT_ANGLE_OE)             // F点
    };
    // 查找最大值
    float max = xValue[0];
    for(int i = 1; i < 6; i++){
        if(xValue[i] > max) max = xValue[i];
    }
    // 限制
    if(x > MAP_X_MAX - max - ROBOT_ROLLER_RADIUS) 
        x = MAP_X_MAX - max - ROBOT_ROLLER_RADIUS;
    // ! 坐标限制结束
    point.x = x;
    point.y = y;
    return point;
}

POINT_XY poseAreaCalculate(float x, float y){
    float xRange[2] = {0, 2 * PI};  // 由X方向位置限制所得到的位姿范围
    float yRange[2] = {0, 2 * PI};  // 由Y方向位置限制所得到的位姿范围
    float theta = 0.0;
    float theta_coangle = 0.0;      // theta的余角
    // 求解X方向限制的位姿范围
    if (MAP_X_MAX - x < BORDER_MIN_PARAM){  // 小于小阈值，使用小判断
        theta = asin( (MAP_X_MAX - x) / BORDER_MIN_PARAM);
        theta = angle_stand_2pi(theta);
        theta_coangle = 0.5 * PI - theta;
        xRange[0] = theta_coangle + HALF_BODY_ANGLE_MIN;
        xRange[1] = 2 * PI - theta_coangle - HALF_BODY_ANGLE_MIN;
    }else if(MAP_X_MAX - x < BORDER_MAX_PARAM){  // 小于大阈值，使用大判断
        theta = asin( (MAP_X_MAX - x) / BORDER_MAX_PARAM);
        theta = angle_stand_2pi(theta);
        theta_coangle = 0.5 * PI - theta;
        xRange[0] = theta_coangle + HALF_BODY_ANGLE_MAX;
        xRange[1] = 2 *PI- theta_coangle - HALF_BODY_ANGLE_MAX;
    }

    // 求解Y方向限制的位姿范围
    if (y > (MAP_Y_MAX + MAP_Y_MIN)/2){
        // 球在上半场，与上边界进行判定
        if(MAP_Y_MAX - y < BORDER_MIN_PARAM){  // 小于小阈值，使用小判断
            theta = asin( (MAP_Y_MAX-y) / BORDER_MIN_PARAM);
            theta = angle_stand_2pi(theta);
            theta_coangle = 0.5 * PI - theta;
            yRange[0] = PI/2 + theta_coangle + HALF_BODY_ANGLE_MIN;
            // 注意，这里的yRange可能大于2pi，说明跨过了x轴，但是不做标准化处理，目的是为后续的xy阈值求交集做准备
            yRange[1] = 2 * PI - (HALF_BODY_ANGLE_MIN - theta);
        }else if(MAP_Y_MAX - y < BORDER_MAX_PARAM){  // 小于大阈值，使用大判断
            theta = asin( (MAP_Y_MAX - y) / BORDER_MAX_PARAM);
            theta = angle_stand_2pi(theta);
            theta_coangle = 0.5 * PI - theta;
            yRange[0] = PI/2 + theta_coangle + HALF_BODY_ANGLE_MAX;
            // 同上
            yRange[1] = 2 * PI - (HALF_BODY_ANGLE_MAX - theta);
        }
    }else{
        // 球在下半场，与下边界进行判定
        if(y-MAP_Y_MIN < BORDER_MIN_PARAM){  // 小于小阈值，使用小判断
            theta = angle_stand_2pi(asin( (y-MAP_Y_MIN) / BORDER_MIN_PARAM));
            theta_coangle = 0.5 * PI - theta;
            // 注意，这里的yRange可能小于0，说明跨过了x轴，但是不做标准化处理，目的是为后续的xy阈值求交集做准备
            yRange[0] = HALF_BODY_ANGLE_MIN - theta;
            yRange[1] = 1.5 * PI - theta_coangle - HALF_BODY_ANGLE_MIN;
        }else if(y - MAP_Y_MIN < BORDER_MAX_PARAM){
            theta = angle_stand_2pi(asin( (y-MAP_Y_MIN) / BORDER_MAX_PARAM));
            theta_coangle = 0.5 * PI - theta;
            yRange[0] = HALF_BODY_ANGLE_MAX - theta;
            yRange[1] = 1.5 * PI - theta_coangle - HALF_BODY_ANGLE_MAX;
        }
    }
    // 合并X，Y方向的位姿范围
    float range[2] = {0, 2 * PI};
    range[0] = xRange[0] > yRange[0] ? xRange[0] : yRange[0];
    range[1] = xRange[1] < yRange[1] ? xRange[1] : yRange[1];
    POINT_XY point;
    point.x = range[0];
    point.y = range[1];
    return point;
}

bool ballInAbleArea(float chassis_x, float chassis_y, float chassis_pose, float x, float y)
{
    // 注意，这里使用的机器人坐标系是以执行器朝向为x轴的
    float poseLast = angle_stand_2pi(chassis_pose + 0.5 * PI);
    // 转换到与机器人坐标系同原点的世界坐标系
    float ballInRobotX = x - chassis_x;
    float ballInRobotY = y - chassis_y;
    // 旋转变换到机器人坐标系
    float ballInRobotX2 = ballInRobotX * cos(poseLast) + ballInRobotY * sin(poseLast);
    float ballInRobotY2 = -ballInRobotX * sin(poseLast) + ballInRobotY * cos(poseLast);
    if (fabs(ballInRobotY2) <= STATIC_ROLLER_WIDTH / 2)
    {
        if (ballInRobotX2 <= (BALL_RADIUS + ROBOT_ROLLER_DIS + ROBOT_LENGTH / 2 - SAFE_DIS_NEAR) &&
            ballInRobotX2 >= (BALL_RADIUS + ROBOT_ROLLER_DIS + ROBOT_LENGTH / 2 - SAFE_DIS_FAR * 2)){
            return true;
        }
    }
    return false;
}

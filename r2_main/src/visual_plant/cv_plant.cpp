#include "visual_plant/cv_plant.hpp"

CV_PLANTER::CV_PLANTER(int height, int width){
    reset_board();
}

void CV_PLANTER::reset_board(){
    plantBoard = cv::Mat(MAX_HEIGHT, MAX_WIDTH, CV_8UC3, YELLOW);
    // 创建一个矩形，左上角坐标为(50, 50)，右下角坐标为(200, 200)
    cv::Rect rect(int(MAX_WIDTH * (MAP_X_MAX - 1000 - 2250)/MAP_X_MAX), 0, MAX_HEIGHT, MAX_WIDTH);
    // 使用红色填充这个矩形
    cv::rectangle(plantBoard, rect, GREEN, -1);
}

void CV_PLANTER::draw_ball(float x, float y, int type,bool filled ){
    // 将球的世界坐标转换为图像坐标
    POINT_XY ballImg = axes2img(x, y);
    // 半径缩放比例
    float scale = MAX_HEIGHT / (MAP_Y_MAX - MAP_Y_MIN);
    float r = BALL_RADIUS * scale;
    if(filled == true){
        // 画实心圆
        if(type == RED_BALL) cv::circle(plantBoard, cv::Point(ballImg.x, ballImg.y), r, RED, -1);
        else if(type == BLUE_BALL) cv::circle(plantBoard, cv::Point(ballImg.x, ballImg.y), r, BLUE, -1);
        else if(type == PURPLE_BALL) cv::circle(plantBoard, cv::Point(ballImg.x, ballImg.y), r, PURPLE, -1);
    }else{
        // 画球
        if(type == RED_BALL) cv::circle(plantBoard, cv::Point(ballImg.x, ballImg.y), r, RED, 1);
        else if(type == BLUE_BALL) cv::circle(plantBoard, cv::Point(ballImg.x, ballImg.y), r, BLUE , 1);
        else if(type == PURPLE_BALL) cv::circle(plantBoard, cv::Point(ballImg.x, ballImg.y), r, PURPLE, 1);
    }
}

POINT_XY CV_PLANTER::axes2img(float x, float y, float axes_x_min, float axes_x_max, float axes_y_min, float axes_y_max){
    POINT_XY imgPoint;
    imgPoint.x = x - axes_x_min;
    imgPoint.x = imgPoint.x / (axes_x_max - axes_x_min) * MAX_WIDTH;
    imgPoint.y = y - axes_y_min;
    imgPoint.y = imgPoint.y / (axes_y_max - axes_y_min) * MAX_HEIGHT;
    imgPoint.y = MAX_HEIGHT - imgPoint.y;
    return imgPoint;
}

/*
 * 画机器人
 * x: 机器人中心x坐标
 * y: 机器人中心y坐标
 * pose: 底盘发出的机器人位姿
 * visualLine: 是否画成虚线
*/
void CV_PLANTER::draw_robot(float x, float y, float pose, bool visualLine){
    // 将底盘位姿坐标轴转换为matlab中定义的执行器位姿
    pose = angle_stand_2pi(pose + 0.5 * PI);
    // 定义机身坐标
    POINT_XY bodyA = { 0.5 * ROBOT_LENGTH, 0.5 * ROBOT_WIDTH};
    POINT_XY bodyB = {-0.5 * ROBOT_LENGTH, 0.5 * ROBOT_WIDTH};
    POINT_XY bodyC = {-0.5 * ROBOT_LENGTH,-0.5 * ROBOT_WIDTH};
    POINT_XY bodyD = { 0.5 * ROBOT_LENGTH,-0.5 * ROBOT_WIDTH};
    POINT_XY bodyMID = { 0.5 * ROBOT_LENGTH, 0.0};
    POINT_XY rollerMID = { 0.5 * ROBOT_LENGTH + ROBOT_ROLLER_DIS, 0.0};
    POINT_XY rollerE = { 0.5 * ROBOT_LENGTH + ROBOT_ROLLER_DIS, 0.5 * ROBOT_ROLLER_WIDTH};
    POINT_XY rollerF = { 0.5 * ROBOT_LENGTH + ROBOT_ROLLER_DIS,-0.5 * ROBOT_ROLLER_WIDTH};
    // 转换为与世界坐标系平行的方向
    bodyA = rotate_trans(bodyA, pose);
    bodyB = rotate_trans(bodyB, pose);
    bodyC = rotate_trans(bodyC, pose);
    bodyD = rotate_trans(bodyD, pose);
    bodyMID = rotate_trans(bodyMID, pose);
    rollerMID = rotate_trans(rollerMID, pose);
    rollerE = rotate_trans(rollerE, pose);
    rollerF = rotate_trans(rollerF, pose);
    // 进行机器人坐标偏移
    bodyA = linear_trans(bodyA, x, y);
    bodyB = linear_trans(bodyB, x, y);
    bodyC = linear_trans(bodyC, x, y);
    bodyD = linear_trans(bodyD, x, y);
    bodyMID = linear_trans(bodyMID, x, y);
    rollerMID = linear_trans(rollerMID, x, y);
    rollerE = linear_trans(rollerE, x, y);
    rollerF = linear_trans(rollerF, x, y);
    // 转换为图像坐标
    bodyA = axes2img(bodyA.x, bodyA.y);
    bodyB = axes2img(bodyB.x, bodyB.y);
    bodyC = axes2img(bodyC.x, bodyC.y);
    bodyD = axes2img(bodyD.x, bodyD.y);
    bodyMID = axes2img(bodyMID.x, bodyMID.y);
    rollerMID = axes2img(rollerMID.x, rollerMID.y);
    rollerE = axes2img(rollerE.x, rollerE.y);
    rollerF = axes2img(rollerF.x, rollerF.y);
    // * 画机器人
    // 如果画实线
    if(visualLine == false){
        // 画机身 A -> B -> C -> D -> A
        cv::line(plantBoard, cv::Point(bodyA.x, bodyA.y), cv::Point(bodyB.x, bodyB.y), BODY_COLOR, 3);
        cv::line(plantBoard, cv::Point(bodyB.x, bodyB.y), cv::Point(bodyC.x, bodyC.y), BODY_COLOR, 3);
        cv::line(plantBoard, cv::Point(bodyC.x, bodyC.y), cv::Point(bodyD.x, bodyD.y), BODY_COLOR, 3);
        cv::line(plantBoard, cv::Point(bodyD.x, bodyD.y), cv::Point(bodyA.x, bodyA.y), BODY_COLOR, 3);
        // 画滚轮roller bodyMID -> rollerMID , rollerE -> rollerF
        cv::line(plantBoard, cv::Point(bodyMID.x, bodyMID.y), cv::Point(rollerMID.x, rollerMID.y), ROLLER_COLOR,3);
        cv::line(plantBoard, cv::Point(rollerE.x, rollerE.y), cv::Point(rollerF.x, rollerF.y), ROLLER_COLOR,    3);
    }else{
        // 画虚线
        cv::line(plantBoard, cv::Point(bodyA.x, bodyA.y), cv::Point(bodyB.x, bodyB.y), BODY_COLOR, 1, cv::LINE_4);
        cv::line(plantBoard, cv::Point(bodyB.x, bodyB.y), cv::Point(bodyC.x, bodyC.y), BODY_COLOR, 1, cv::LINE_4);
        cv::line(plantBoard, cv::Point(bodyC.x, bodyC.y), cv::Point(bodyD.x, bodyD.y), BODY_COLOR, 1, cv::LINE_4);
        cv::line(plantBoard, cv::Point(bodyD.x, bodyD.y), cv::Point(bodyA.x, bodyA.y), BODY_COLOR, 1, cv::LINE_4);
        cv::line(plantBoard, cv::Point(bodyMID.x, bodyMID.y), cv::Point(rollerMID.x, rollerMID.y), ROLLER_COLOR,1, cv::LINE_4);
        cv::line(plantBoard, cv::Point(rollerE.x, rollerE.y), cv::Point(rollerF.x, rollerF.y), ROLLER_COLOR,    1, cv::LINE_4);
    }

}

#include "r2_chassis/chassisCtrl.hpp"

std::vector<BALL_INFO> purple_info_kinect;
std::vector<BALL_INFO> own_info_kinect;
std::vector<BALL_INFO> purple_info_camA;
std::vector<BALL_INFO> own_info_camA;

float chassis_pos_x = 3000.0;
float chassis_pos_y = 10000.0;
float chassis_pose = - 0.5 * PI;
bool chassis_nav_finish = false;

CHASSIS_CTRL::CHASSIS_CTRL(int ballType)
{
    node = rclcpp::Node::make_shared("chassis_ctrl_in");
    chassis_pc2stm_pub = node->create_publisher<comlib_pkg::msg::Pc2Chassis>(CHASSIS_PC2STM, 10);
    chassis_stm2pc_sub = node->create_subscription<comlib_pkg::msg::Chassis2Pc>(CHASSIS_STM2PC, 1, std::bind(&CHASSIS_CTRL::chassis_callback, this, std::placeholders::_1));
    ball_pos_sub = node->create_subscription<yolov5_openvino::msg::Ballpos>(YOLO_BALL, 1, std::bind(&CHASSIS_CTRL::ball_pos_callback, this, std::placeholders::_1));
    camAUse_sub = node->create_subscription<yolov5_openvino::msg::CamAUse>(CAM_A_USE, 1, std::bind(&CHASSIS_CTRL::camAUseCallback, this, std::placeholders::_1));

    purple_info_kinect.clear();
    own_info_kinect.clear();

    ownBallType = ballType;
}

CHASSIS_CTRL::CHASSIS_CTRL(rclcpp::Node::SharedPtr nodeIn)
{
    if(nodeIn == nullptr)node = rclcpp::Node::make_shared("chassis_ctrl_in");
    else  node = nodeIn;
    chassis_pc2stm_pub = node->create_publisher<comlib_pkg::msg::Pc2Chassis>(CHASSIS_PC2STM, 10);
    chassis_stm2pc_sub = node->create_subscription<comlib_pkg::msg::Chassis2Pc>(CHASSIS_STM2PC, 1, std::bind(&CHASSIS_CTRL::chassis_callback, this, std::placeholders::_1));
    ball_pos_sub = node->create_subscription<yolov5_openvino::msg::Ballpos>(YOLO_BALL, 1, std::bind(&CHASSIS_CTRL::ball_pos_callback, this, std::placeholders::_1));
    camAUse_sub = node->create_subscription<yolov5_openvino::msg::CamAUse>(CAM_A_USE, 1, std::bind(&CHASSIS_CTRL::camAUseCallback, this, std::placeholders::_1));

    purple_info_kinect.clear();
    own_info_kinect.clear();

}

void CHASSIS_CTRL::chassis_callback(const comlib_pkg::msg::Chassis2Pc::SharedPtr msg)
{
    chassis_pos_x = msg->pos_x;
    chassis_pos_y = msg->pos_y;
    chassis_pose = msg->pose;
    chassis_nav_finish = msg->nav_finish;
}

void CHASSIS_CTRL::pubNavMsg(int navNum){
    comlib_pkg::msg::Pc2Chassis msg;
    msg.target_pos_x = 0;
    msg.target_pos_y = 0;
    msg.target_pose = navNum;
    // 自动存储并修改导航目标数字，便于打印使用
    target_nav_num = navNum;
    chassis_pc2stm_pub->publish(msg);
}

// #define USE_BALL_SMOTH_KINECT
void CHASSIS_CTRL::ball_pos_callback(const yolov5_openvino::msg::Ballpos::SharedPtr msg)
{

    #ifdef USE_BALL_SMOTH_KINECT
        static int zeroOnwBallCount = 0;
        // 先定义一个容器用于处理接收到的消息中的己方球信息
        std::vector<BALL_INFO> tempOwnBall;
        purple_info_kinect.clear();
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

            // 筛选分组存储球坐标
            if (ball.type == PURPLE_BALL)       purple_info_kinect.push_back(ball);
            else if(ball.type == ownBallType)   tempOwnBall.push_back(ball);
        }

        // cam A 中的目标球防抖，如果临时空间中没有目标球，就计数，计数值超过阈值时，才将实际使用的容器清空
        if(tempOwnBall.size() == 0) {
            zeroOnwBallCount ++;
            if(zeroOnwBallCount > USBA_TARGET_BALL_COUNT){
                zeroOnwBallCount = 0;
                own_info_kinect.clear();
            }
        }else{
            zeroOnwBallCount = 0;
            own_info_kinect.clear();
            // 将临时容器赋给实际容器
            own_info_kinect = tempOwnBall;
        }

    #else
        purple_info_kinect.clear();
        own_info_kinect.clear();
        // std::cout << "Kinect Get Ball Num :\t" << msg->id.size() << std::endl;
        for (int i = 0; i < msg->num; i++)
        {
            BALL_INFO ball;
            // // 使用相對座標
            // float ori_x = msg->x[i];
            // float ori_y = msg->y[i];
            // // 变换到机器人坐标系
            // float robot_x = ori_x * cos(ANGLE_ROBOT2CAM) - ori_y * sin(ANGLE_ROBOT2CAM) + CAM_X_IN_ROBOT;
            // float robot_y = ori_x * sin(ANGLE_ROBOT2CAM) + ori_y * cos(ANGLE_ROBOT2CAM) + CAM_Y_IN_ROBOT;
            // // 变换到世界坐标系
            // ball.x = robot_x * cos(chassis_pose) - robot_y * sin(chassis_pose) + chassis_pos_x;
            // ball.y = robot_x * sin(chassis_pose) + robot_y * cos(chassis_pose) + chassis_pos_y;

            // 使用全局座標
            ball.x = msg->x[i];
            ball.y = msg->y[i];
            ball.type = msg->id[i];
            // std::cout << "Ball In Kinect x : " << ball.x << "\ty: " << ball.y << std::endl;
            // // 世界坐标系球坐标限制
            // ball.x = LimitProtect(ball.x , 0, BALL_X_MAX);
            // ball.y = LimitProtect(ball.y , BALL_Y_MIN , BALL_Y_MAX);

            // 不再将所谓的“场外球“拉进场内，如果球的坐标超出了区域限制，则直接删掉
            if(ball.y < BALL_Y_MIN * 0.9 || ball.y > BALL_Y_MAX * 1.1) continue;
            ball.x = LimitProtect(ball.x , 0, BALL_X_MAX - BALL_RADIUS);
            ball.y = LimitProtect(ball.y , BALL_Y_MIN + BALL_RADIUS, BALL_Y_MAX - BALL_RADIUS);
            // if(fabs(ball.x)>BALL_X_MAX || ball.y < BALL_Y_MIN || ball.y > BALL_Y_MAX) continue;
            // 筛选分组存储球坐标
            if(ball.type == 10){
                purple_info_kinect.clear();
                own_info_kinect.clear();
                return;
            }
            if (ball.type == PURPLE_BALL)       purple_info_kinect.push_back(ball);
            else if(ball.type == ownBallType)   own_info_kinect.push_back(ball);
        }
#endif
}

#define USE_BALL_SMOTH
// 存储USB A相机回传的像素球坐标信息 
void CHASSIS_CTRL::camAUseCallback(const yolov5_openvino::msg::CamAUse::SharedPtr msg)
{
    // std::cout<<"CAMA USE Rece!!!"<<std::endl;
    #ifdef USE_BALL_SMOTH
        static int zeroOnwBallCount = 0;
        // 先定义一个容器用于处理接收到的消息中的己方球信息
        std::vector<BALL_INFO> tempOwnBall;
        purple_info_camA.clear();
        for (auto i = 0; i < msg->center_x.size();i++){
            BALL_INFO ball;

            // // 使用相對座標
            // float ori_x = msg->center_x[i];
            // float ori_y = msg->center_y[i];
            // // 变换到机器人坐标系
            // float robot_x = ori_x * cos(ANGLE_ROBOT2CAM) - ori_y * sin(ANGLE_ROBOT2CAM) + CAM_X_IN_ROBOT;
            // float robot_y = ori_x * sin(ANGLE_ROBOT2CAM) + ori_y * cos(ANGLE_ROBOT2CAM) + CAM_Y_IN_ROBOT;
            // // 变换到世界坐标系
            // ball.x = robot_x * cos(chassis_pose) - robot_y * sin(chassis_pose) + chassis_pos_x;
            // ball.y = robot_x * sin(chassis_pose) + robot_y * cos(chassis_pose) + chassis_pos_y;

            // 使用全局坐标
            ball.x = msg->center_x[i];
            ball.y = msg->center_y[i];
            ball.type = msg->type[i];

            // 不再将所谓的“场外球“拉进场内，如果球的坐标超出了区域限制，则直接删掉
            if(ball.y < BALL_Y_MIN * 0.9 || ball.y > BALL_Y_MAX * 1.1) continue;
            ball.x = LimitProtect(ball.x , 0, BALL_X_MAX - BALL_RADIUS);
            ball.y = LimitProtect(ball.y , BALL_Y_MIN + BALL_RADIUS, BALL_Y_MAX - BALL_RADIUS);

            // 筛选分组存储球坐标
            if (ball.type == PURPLE_BALL)       purple_info_camA.push_back(ball);
            else if(ball.type == ownBallType)   tempOwnBall.push_back(ball);
        }

        // cam A 中的目标球防抖，如果临时空间中没有目标球，就计数，计数值超过阈值时，才将实际使用的容器清空
        if(tempOwnBall.size() == 0) {
            zeroOnwBallCount ++;
            if(zeroOnwBallCount > USBA_TARGET_BALL_COUNT){
                zeroOnwBallCount = 0;
                own_info_camA.clear();
            }
        }else{
            zeroOnwBallCount = 0;
            own_info_camA.clear();
            // 将临时容器赋给实际容器
            own_info_camA = tempOwnBall;
        }
    #else
        purple_info_camA.clear();
        own_info_camA.clear();
        for (int i = 0; i < msg->center_x.size(); i ++){
            BALL_INFO ball;
            float ori_x = msg->center_x[i];
            float ori_y = msg->center_y[i];
            ball.type = msg->type[i];
            
            if(ball.type > 5) continue;

            // 变换到机器人坐标系
            float robot_x = ori_x * cos(ANGLE_ROBOT2CAM) - ori_y * sin(ANGLE_ROBOT2CAM) + CAM_X_IN_ROBOT;
            float robot_y = ori_x * sin(ANGLE_ROBOT2CAM) + ori_y * cos(ANGLE_ROBOT2CAM) + CAM_Y_IN_ROBOT;
            // 变换到世界坐标系
            ball.x = robot_x * cos(chassis_pose) - robot_y * sin(chassis_pose) + chassis_pos_x;
            ball.y = robot_x * sin(chassis_pose) + robot_y * cos(chassis_pose) + chassis_pos_y;

            // 打印球的世界坐标
            std::cout<<"Cam A ball x:\t"<<ball.x<<std::endl;
            std::cout<<"Cam A ball y:\t"<<ball.y<<std::endl;

            if (ball.type == PURPLE_BALL)       purple_info_camA.push_back(ball);
            else if(ball.type == ownBallType)   own_info_camA.push_back(ball);
        }
    #endif
}

bool CHASSIS_CTRL::twoCamBallClean(){
    purple_info_kinect.clear();
    own_info_kinect.clear();
    purple_info_camA.clear();
    own_info_camA.clear();
}

float CHASSIS_CTRL::ownBallTimeCost(BALL_INFO ball){
    int purpleNum = 0;  // 记录路径沿途中可能碰到的紫球数量
    // TODO 直线取球路径时间价值
#ifdef LINE_VALUE
    float pathLenth = point_distance({chassis_pos_x, chassis_pos_y}, {ball.x, ball.y}); // 也即向量AB的长度
    float timeCost = pathLenth / SPEED_CHASSIS;
    float theta_AB = angle_stand_2pi(atan2(ball.y - chassis_pos_y, ball.x - chassis_pos_x)); // 向量AB与X轴的夹角
    // * 遍历所有紫球，计算路径中可能碰到的紫球数量
    // kinect视野中的紫球
    for(auto purpleBall : purple_info_kinect){
        // 首先计算紫球到机器人的距离，也即向量AT的长度
        float dis = point_distance({chassis_pos_x, chassis_pos_y}, {purpleBall.x, purpleBall.y});
        // 计算向量AT 与X轴的夹角
        float theta_AT = angle_stand_2pi(atan2(purpleBall.y - chassis_pos_y, purpleBall.x - chassis_pos_x));
        // 计算向量AB与向量AT的夹角
        float theta = angle_stand_2pi(theta_AB - theta_AT);
        // 计算向量AT 在向量AB上的投影
        float AG = dis * cos(theta);
        float GT = 0.0;
        // 如果投影在向量AB上，且投影点在AB之间，则紫球在路径上
        if(AG >= 0 && AG <= pathLenth){
            // 计算紫球到路径的垂直距离
            GT = abs(dis * sin(theta));
            // 如果垂直距离小于滚轮半径，认为紫球可能会被碰到
            if(GT <= 0.5 * ROBOT_ROLLER_WIDTH) purpleNum ++;
        }else{
            // 如果投影不在AB上，或者投影点不在AB之间，紫球不在路径上
            continue;
        }
    }
    // camA视野中的紫球
    for(auto purpleBall : purple_info_camA){
        // 首先计算紫球到机器人的距离，也即向量AT的长度
        float dis = point_distance({chassis_pos_x, chassis_pos_y}, {purpleBall.x, purpleBall.y});
        // 计算向量AT 与X轴的夹角
        float theta_AT = angle_stand_2pi(atan2(purpleBall.y - chassis_pos_y, purpleBall.x - chassis_pos_x));
        // 计算向量AB与向量AT的夹角
        float theta = angle_stand_2pi(theta_AB - theta_AT);
        // 计算向量AT 在向量AB上的投影
        float AG = dis * cos(theta);
        float GT = 0.0;
        // 如果投影在向量AB上，且投影点在AB之间，则紫球在路径上
        if(AG >= 0 && AG <= pathLenth){
            // 计算紫球到路径的垂直距离
            GT = abs(dis * sin(theta));
            // 如果垂直距离小于滚轮半径，认为紫球可能会被碰到
            if(GT <= 0.5 * ROBOT_ROLLER_WIDTH) purpleNum ++;
        }else{
            // 如果投影不在AB上，或者投影点不在AB之间，紫球不在路径上
            continue;
        }
    }
    // * 根据紫球数量计算时间成本
    if (purpleNum == 0) return timeCost;
    else return timeCost + PURPLE_TIME + (purpleNum - 1) * ADDITION_PURPLE_BALL_TIME;
#else

#endif
}

// 基于Kinect返回的球信息进行的规划函数（有球的精确坐标，直接规划终点位置位姿）
bool CHASSIS_CTRL::target_plan_kinect(bool pub){
    // * 首先选择目标球
    float minDis = 90000;
    float x = 0.0;  // 距离最近的球的坐标
    float y = 0.0;
    // 如果没有己方球
    if(own_info_kinect.size() == 0) return false;
    // 有己方球，进入判断
    // * 选择距离最近的球
    for(auto ball : own_info_kinect){
        float dis = ownBallTimeCost(ball);      // 改用时间成本作为距离
        if (dis < minDis){
            minDis = dis;
            x = ball.x;
            y = ball.y;
        }
    }
    targetBall.x = x;
    targetBall.y = y;

    // * 判断目标球位置是否稳定
    bool stableFlag = targetBallStable({x,y});

    // * 根据目标球性质进行下一步判断
    if(stableFlag == false){
        // 当前目标球不稳定
        if(targetPlanned == true){
            // 发布历史目标
            if(pub) pubTargetPos(target_x,target_y,target_pose);
            return true;
        }else return false;
    }else{
        // 目标球稳定
        if(targetPlanned == true){
            // 首先计算当前底盘位置到目标的距离
            float dis = point_distance({chassis_pos_x,chassis_pos_y}, {target_x,target_y});
            // 如果移动了超过1/3的距离，在进行重新规划，且仅在长距离时使用（target_dis)有小位置限制
            if(dis > target_dis * 3 / 4 && target_dis > 500.0) {
                // 发布历史目标
                if(pub) pubTargetPos(target_x,target_y,target_pose);
                return true;
            }else{
                targetPlanned = targetPosCal(pub);
            }
        }else{
            // 这次不使用判断
            target_dis = 0; // 清空target_dis
            targetPlanned = targetPosCal(pub);
        }
    }
    return true;
}

void CHASSIS_CTRL::chassisTargetReset(){
    targetPlanned = false;
    target_x = 1800.0;
    target_y = 10000.0;
}

// 根据像素位置修正底盘目标位置
bool CHASSIS_CTRL::target_plan_camA(bool pub){
    // * 根据camA容器中球的坐标匹配到距离kinect选取的目标球的坐标 
    static bool camAPlanned = false;
    if(own_info_camA.size() == 0){
        // kinectHadBall = false;
        camAPlanned = false;
        return false;
    }
    // 运行到这里说明camA视野中已经有了己方球
    targetPlanned = false; // 重置kinect规划标志位
    int index = 0;
    float minDis = 90000;
    // 匹配到最近的球
    for (auto i = 0; i < own_info_camA.size();i++){
        // float dis = sqrt(pow(own_info_camA[i].x - chassis_pos_x, 2) + pow(own_info_camA[i].y - chassis_pos_y, 2));
        float dis = ownBallTimeCost(own_info_camA[i]);      // 改用时间成本作为距离
        if (dis < minDis){
            minDis = dis;
            index = i;
        }
    }
    // * 结算得到camA中的目标球在机器人坐标系的坐标以及当前的target_xy在机器人坐标系中的位置
    float ori_x = own_info_camA[index].x;
    float ori_y = own_info_camA[index].y;
    // 将世界坐标系的原点转换到机器人中心
    ori_x = ori_x - chassis_pos_x;
    ori_y = ori_y - chassis_pos_y;
    // 旋转变换到机器人坐标系
    float robot_x = ori_x * cos(chassis_pose) + ori_y * sin(chassis_pose);
    float robot_y = -ori_x * sin(chassis_pose) + ori_y * cos(chassis_pose);
    // 计算target_xy在机器人坐标系中的位置
    float target_x_in_robot = target_x - chassis_pos_x;
    float target_y_in_robot = target_y - chassis_pos_y;
    // 旋转变换到机器人坐标系
    float target_x_in_robot2 = target_x_in_robot * cos(chassis_pose) + target_y_in_robot * sin(chassis_pose);
    float target_y_in_robot2 = -target_x_in_robot * sin(chassis_pose) + target_y_in_robot * cos(chassis_pose);

    std::cout << "robot x:  " << robot_x << "\trobot y:  " << robot_y << std::endl;

    // 根据选择的CamA视野中的目标球机器人坐标系下的Y坐标
    if(robot_y < CAMA_Y_ADJEST_VALUE){
        targetBall.x = own_info_camA[index].x;
        targetBall.y = own_info_camA[index].y;
        if(camAPlanned == false){
            targetPosCal(pub);
            camAPlanned = true;
            return true;
        }

        // * 矫正目标位置的x方向坐标
        if(abs(robot_x)<=CAMA_ROBOT_X_DEDAREA && abs(target_x_in_robot2)<=CAMA_ROBOT_X_DEDAREA){}
        else{
            if(abs(robot_x - target_x_in_robot2)<CAMA_ROBOT_X_STEP) {}
            else {
                target_x_in_robot2 = target_x_in_robot2 + CAMA_ROBOT_X_STEP * MySgn(robot_x - target_x_in_robot2);
                // 根据机器人坐标系的新目标点重新结算新的全局座标点
                target_x = target_x_in_robot2 * cos(chassis_pose) - target_y_in_robot2 * sin(chassis_pose) + chassis_pos_x;
                target_y = target_x_in_robot2 * sin(chassis_pose) + target_y_in_robot2 * cos(chassis_pose) + chassis_pos_y;
            }
        }
        if(pub) pubTargetPos(target_x,target_y,target_pose);
        return true;
    }else{
        // y方向阈值之外直接替换掉目标球
        targetBall.x = own_info_camA[index].x;
        targetBall.y = own_info_camA[index].y;
        targetPosCal(pub);
        camAPlanned = true;
    }

    return true;
}


bool CHASSIS_CTRL::targetPosCal(bool pub){
    float x = targetBall.x;
    float y = targetBall.y;

    #ifdef PLAN_SMOTH_KINECT
        // ! 2024 04 15 Vulcan : 追加规划位置防抖，如果球的坐标在上一次规划的指定阈度范围内，不进行规划计算，
        // 值得注意的是，由于上一次的计算结果是经过了位置与位姿限制的，因此只要球的坐标合适，机器人的位置与位姿就一定是合适的
        // 计算球在上一次的位置与位姿下的机器人坐标，注意，机器人的输出位姿是为了和底盘统一取
        if(ballInAbleArea(target_x,target_y,target_pose,x,y) == true) {
            if(pub) pubTargetPos(target_x,target_y,target_pose);
            return true;
        }
        // ! Part End
    #endif
    // * 位姿限制求解
    POINT_XY poseRange = poseAreaCalculate(x,y);

    // * 位姿修正
    // 将机器人位姿转换为执行器朝向位姿(对应matlab代码)
    float rollerPose = angle_stand_2pi(chassis_pose + 0.5 * PI);
    // 将执行器位姿转换为球坐标系中的位姿（关于原点对称）
    float rollerPose_in_ball = angle_stand_2pi(rollerPose - PI);
    // // 位姿在范围内，不需要修正
    // // if (rollerPose_in_ball > poseRange.x && rollerPose < poseRange.y) target_pose = angle_stand_pi(rollerPose - 0.5 * PI);
    // 如果正对坐标在可执行范围内,使用正对位姿
    if (PI > poseRange.x && PI < poseRange.y) {
        target_pose = angle_stand_pi(0 - 0.5 * PI);
        rollerPose_in_ball = PI;
    }else{
        float angleValue[2] = {
            // poseRange.x + (poseRange.y - poseRange.x) / 8,
            poseRange.x + (poseRange.y - poseRange.x) / 6,
            // (poseRange.x + poseRange.y) / 2,
            poseRange.x + (poseRange.y - poseRange.x) / 6 * 5};
            // poseRange.x + (poseRange.y - poseRange.x) / 8 * 7};
        int minIndex;
        float minAngleDis = 100.0;
        for (int i = 0; i < 2; i++)
        {
            float angleDis = angleValue[i] - rollerPose_in_ball;
            angleDis = abs(angleDis);
            if (angleDis < minAngleDis) {
                minAngleDis = angleDis;
                minIndex = i;
            }
        }
        rollerPose_in_ball = angleValue[minIndex];
        // 球坐标系转换回世界坐标系
        target_pose = angle_stand_2pi(rollerPose_in_ball + PI);
        // 执行器朝向转换回机器人位姿
        target_pose = angle_stand_pi(target_pose - 0.5 * PI);
    }
    // * 规划输出
    // 按照修正后球坐标系下的相切方向反向计算机器人中心坐标
    target_x = x + (BALL_RADIUS + ROBOT_ROLLER_DIS + 0.5 * ROBOT_LENGTH - SAFE_DIS_FAR) * cos(rollerPose_in_ball);
    target_y = y + (BALL_RADIUS + ROBOT_ROLLER_DIS + 0.5 * ROBOT_LENGTH - SAFE_DIS_FAR) * sin(rollerPose_in_ball);
    // 计算并存储目标位置的距离，更新距离
    target_dis = sqrt(pow(target_x - chassis_pos_x, 2) + pow(target_y - chassis_pos_y, 2));
    // * 发布规划信息
    if(pub) pubTargetPos(target_x,target_y,target_pose);
}

bool CHASSIS_CTRL::targetBallStable(POINT_XY ball){
    static POINT_XY lastPositionReq;
    static int stableCount = 0;
    bool stableFlag = false;
    float dis = point_distance({ball.x, ball.y}, {lastPositionReq.x, lastPositionReq.y});
    if(dis < REQ_VIBRATE_VALUE){
        stableCount ++;
        if(stableCount > REQ_VIBRATE_COUNT){
            stableCount = 0;
            stableFlag = true;
        }
    }else{
        stableCount = 0;
        stableFlag = false;
    }
    lastPositionReq.x = ball.x;
    lastPositionReq.y = ball.y;
    return stableFlag;
}

// 发布目标位置，同时内置了防过抖功能
void CHASSIS_CTRL::pubTargetPos(float x,float y,float pose,bool useStableJudge){
    static bool init = false;
    // 记录上一次发布的目标位置
    static float target_x_last_pub = 0.0;
    static float target_y_last_pub = 0.0;
    static float target_pose_last = 0.0;
    // static float target_pose_last = 0.0;
    static int targetChangeCount = 0;
    std::cout   <<"Chassis Last Target: (\t"<< target_x_last_pub <<",\t"<< target_y_last_pub <<")"
                << std::endl;
    
    // 不使用内置的防抖功能，直接发布，也不存储发布信息
    if(useStableJudge == false){
        // ! 根据pose进行坐标限制
        float rollerPose = angle_stand_2pi(pose + 0.5 * PI);    // 将机器人位姿转换为执行器朝向位姿
        POINT_XY limitedPoint = targetPositionLimit(x, y, rollerPose);
        // * 封装msg并发布
        comlib_pkg::msg::Pc2Chassis msg;
        msg.target_pos_x = limitedPoint.x;
        msg.target_pos_y = limitedPoint.y;
        msg.target_pose = angle_stand_2pi(pose);
        chassis_pc2stm_pub->publish(msg);
    }

    if(abs(x) < 2000.0) return; // 防止规划出奇怪的位置
    if (sqrt(pow(x - target_x_last_pub, 2) + pow(y - target_y_last_pub, 2)) > TARGET_CHANGE_VALUE ) {
        targetChangeCount ++;
        
        if(targetChangeCount > TARGET_CHANGE_COUNT){
            targetChangeCount = 0;
            // ! 根据pose进行坐标限制
            float rollerPose = angle_stand_2pi(pose + 0.5 * PI);    // 将机器人位姿转换为执行器朝向位姿
            POINT_XY limitedPoint = targetPositionLimit(x, y, rollerPose);
            target_x_last_pub = limitedPoint.x;
            target_y_last_pub = limitedPoint.y;
            // * 封装msg并发布
            comlib_pkg::msg::Pc2Chassis msg;
            msg.target_pos_x = limitedPoint.x;
            msg.target_pos_y = limitedPoint.y;
            msg.target_pose = pose;
            target_dis = sqrt(pow(x - chassis_pos_x, 2) + pow(y - chassis_pos_y, 2));
            chassis_pc2stm_pub->publish(msg);
        }
    }else{
        targetChangeCount = 0;
        // ! 根据pose进行坐标限制
        float rollerPose = angle_stand_2pi(pose + 0.5 * PI);    // 将机器人位姿转换为执行器朝向位姿
        POINT_XY limitedPoint = targetPositionLimit(x, y, rollerPose);
        target_x_last_pub = limitedPoint.x;
        target_y_last_pub = limitedPoint.y;
        // target_pose_last = pose;
        comlib_pkg::msg::Pc2Chassis msg;
        msg.target_pos_x = limitedPoint.x;
        msg.target_pos_y = limitedPoint.y;
        msg.target_pose = pose;
        target_dis = sqrt(pow(x - chassis_pos_x, 2) + pow(y - chassis_pos_y, 2));
        chassis_pc2stm_pub->publish(msg);
    }
}


#include "btc_ctrl/btc_ctrl.hpp"

BT::NodeStatus R2_CTRL::ballInJawBody(){
    #ifdef PRINT_TREE_STATE
    printTreeState(BALL_IN_JAW);
    #endif
    if(upperCtrl->isBallInJaw == true){
        // 如果爪子夹到球，控制臂抬起，同时两个电机反转
        upperCtrl->motorCtrl->set_speed2pos(HIGH_POS);
        // upperCtrl->set_roller_tape(-0.95, -0.8);
        if(ballInBody.size() != 0){
            // 控制电机反转
            upperCtrl->set_roller_tape(-0.95, -0.8);
        }else{
            // 电机停转
            upperCtrl->set_roller_tape(0.0, 0.0);
        }
        return BT::NodeStatus::SUCCESS;
    }else{  // 爪子没有夹到球，判断身体中是是否有球或是否有己方球
        bool ownBallInBody = false;
        for (int i = 0; i < ballInBody.size();i++){
            if(ballInBody[i] == ownBallType){
                ownBallInBody = true;
                break; 
            }
        }
        upperCtrl->currentAble2Put = false;

        if(ownBallInBody){
            // 有目标球在体内，外滚轮倒转，内摩擦带正转
            upperCtrl->set_roller_tape(-0.95, 0.95);
            // upperCtrl->set_roller_tape(0.8, 0.95);
            // 控制臂抬到中间位置
            upperCtrl->motorCtrl->set_speed2pos(MID_POS);
            return BT::NodeStatus::SUCCESS;
        }else{
            // 清除标志位
            mctsPlan = false;
            upperCtrl->motorCtrl->set_speed2pos(LOW_POS);
            // 此时球还没有到爪子中，电机仍需正转
            upperCtrl->set_roller_tape(0.8, 0.95);
            return BT::NodeStatus::FAILURE;
        }
    }
}
#if GREEN_AREA_SEE_GRAN
// 发起规划请求，并执行底盘运动 进入此函数时说明爪子已经夹到球或者机身中有目标球
BT::NodeStatus R2_CTRL::decisionAndNav(){
    static bool viewGranPubed = false;
    chassisCtrl->targetPlanned = false;
    #ifdef PRINT_TREE_STATE
    printTreeState(WAITING_MCTS);
    #endif
    // 最先判断，到导航到位且当前期望的导航终点是谷仓的话可以放球
    if(chassis_nav_finish == true && chassisCtrl->target_nav_num <= 4 && abs(chassis_pos_x)< 650.0){
        upperCtrl->currentAble2Put = true;
        // 电机停转
        upperCtrl->set_roller_tape(0.0, 0.0);
        chassisCtrl->twoCamBallClean(); // 清空底盘视野中的球信息缓存
        chassisCtrl->chassisTargetReset();
        ballInBody.clear();

        // 决策控制相关
        openD435i(false);
        MCTS_BAC_ENABLE = false;
        currentValueUsed = true;
        viewGranPubed = false;

        return BT::NodeStatus::SUCCESS;
    }

    // 没有开始看框且底盘位置在3000以外
    if(viewGranPubed == false && abs(chassis_pos_x) > 3000.0){
        openD435i(true);
        MCTS_BAC_ENABLE = true; // 使能MCTS接收回调
        // 计算合适的看框位姿
        float rollerPose = angle_stand_2pi(atan2((BALL_STORE_Y[2] - chassis_pos_y), (0 - chassis_pos_x)));
        float targetPose = angle_stand_2pi(rollerPose + 0.5*PI);
        float targetPositionY = LimitProtect(chassis_pos_y, MAP_Y_MIN + BALL_RADIUS * 2 + ROBOT_WIDTH / 2 * 1.5,
                                             MAP_Y_MAX - BALL_RADIUS * 2 - ROBOT_WIDTH / 2 * 1.5);
        chassisCtrl->pubTargetPos(chassis_pos_x, targetPositionY, angle_stand_pi(targetPose), false);
        std::cout << "View Gran Target:(" << chassis_pos_x << " , " << targetPositionY << " , " << targetPose << ")" << std::endl;
        viewGranPubed = true;
        MCTS_BAC_ENABLE = true; // 使能MCTS接收回调
    }

    // 等待机身中只有己方球或者爪子夹到球,下方while不会一直循环,只是作为罗列条件的一种形式
    while(1){
        if(ballInBody.size() == 1 && ballInBody[0] == ownBallType) break;
        // if(upperCtrl->isBallInJaw == true) break;
        if(upperCtrl->isBallInJaw == true && ballInBody.size() == 0) break;
        // 两个条件都不满足，说明需要等待身体中的球排出
        return BT::NodeStatus::SUCCESS;
    }

    // 运行到这里说明车已经可以开走了，判断有没有规划结果
    chassisCtrl->twoCamBallClean(); // 清空底盘中的球信息缓存
    chassisCtrl->chassisTargetReset();

    if (currentValueUsed == false){
        storePlanned = choose_store();
    }else
        return BT::NodeStatus::SUCCESS;
    // 进入这里说明已经规划完成
    if (fabs(chassis_pos_x) < 1500.0 && fabs(chassis_pos_y) > STORE_Y_MIN){
        openD435i(false);
        return BT::NodeStatus::SUCCESS; // Always return SUCCESS
    }
    chassisCtrl->pubNavMsg(storePlanned);
    return BT::NodeStatus::SUCCESS; 

}

#else
// 发起规划请求，并执行底盘运动 进入此函数时说明爪子已经夹到球或者机身中有目标球
BT::NodeStatus R2_CTRL::decisionAndNav(){  
    static bool arrivedViewBallArea = false;
    static bool ablePlan = false;
    chassisCtrl->targetPlanned = false;
    #ifdef PRINT_TREE_STATE
    printTreeState(WAITING_MCTS);
    #endif
    // 最先判断，到导航到位且当前期望的导航终点是谷仓的话可以放球
    if(chassis_nav_finish == true && chassisCtrl->target_nav_num <= 4 && abs(chassis_pos_x)< 650.0){
        upperCtrl->currentAble2Put = true;
        // 电机停转
        upperCtrl->set_roller_tape(0.0, 0.0);
        chassisCtrl->twoCamBallClean(); // 清空底盘中的球信息缓存
        arrivedViewBallArea = false;
        ablePlan = false;
        yolov5_openvino::msg::D435iStart ask;
        ask.able = false;
        D435Pub->publish(ask);
        MCTS_BAC_ENABLE = false;
        currentValueUsed = true;
        return BT::NodeStatus::SUCCESS;
    }
    // 其次判断，导航到位且当前的期望终点是看球时的固定位置的话可以开始看球
    if(chassis_nav_finish == true && chassisCtrl->target_nav_num == 7){
        arrivedViewBallArea = true;
        yolov5_openvino::msg::D435iStart ask;
        ask.able = true;
        // 打开规划程序调用
        ablePlan = true;
        D435Pub->publish(ask);
        MCTS_BAC_ENABLE = true;
    }

    if(ablePlan == true){
        if (currentValueUsed == false){
            storePlanned = choose_store();
        }else
            return BT::NodeStatus::SUCCESS;
        // 进入这里说明已经规划完成
        if (fabs(chassis_pos_x) < 2000.0 && fabs(chassis_pos_y) > STORE_Y_MIN)
            return BT::NodeStatus::SUCCESS; // Always return SUCCESS
        chassisCtrl->pubNavMsg(storePlanned);
        return BT::NodeStatus::SUCCESS; 
    }

    // 等待机身中只有己方球或者爪子夹到球,下方while不会一直循环,只是作为罗列条件的一种形式
    while(1){
        if(ballInBody.size() == 1 && ballInBody[0] == ownBallType) break;
        // if(upperCtrl->isBallInJaw == true) break;
        if(upperCtrl->isBallInJaw == true && ballInBody.size() == 0) break;
        return BT::NodeStatus::SUCCESS;
    }
    // 发送前往看球位置的导航信息
    if(arrivedViewBallArea == false) chassisCtrl->pubNavMsg(7);
    return BT::NodeStatus::SUCCESS;
}
#endif

BT::NodeStatus R2_CTRL::inStoreArea(){
    #ifdef PRINT_TREE_STATE
    printTreeState(IN_STORE_AREA);
    #endif

    if(fabs(chassis_pos_x) < STORE_X_MAX && fabs(chassis_pos_y) > STORE_Y_MIN){
        // 在谷仓区，先导航出
        chassisCtrl->pubNavMsg(NAV_OUT_STORE_NUM);
        // 机械臂稍降低
        upperCtrl->motorCtrl->set_speed2pos(LOW_POS);
        return BT::NodeStatus::SUCCESS;
    }else{
        // 不在谷仓区，机械臂降低
        upperCtrl->motorCtrl->set_speed2pos(LOW_POS);
        return BT::NodeStatus::FAILURE;     // 出谷仓区，向后进行
    }
}

BT::NodeStatus R2_CTRL::ballInCamA(){
    #ifdef PRINT_TREE_STATE
    printTreeState(IS_BALL_IN_CAMA);
    #endif

    if(own_info_camA.size() != 0){
        chassisCtrl->target_plan_camA();
        return BT::NodeStatus::SUCCESS;
    }else{
        return BT::NodeStatus::FAILURE;
    }
}

BT::NodeStatus R2_CTRL::ballInKinect(){
    #ifdef PRINT_TREE_STATE
    printTreeState(IS_BALL_IN_KINECT);
    #endif

    if(own_info_kinect.size() != 0){
        chassisCtrl->target_plan_kinect();
        return BT::NodeStatus::SUCCESS;
    }else{
        // Kinect 视野中也没球,导航出暂存区
        chassisCtrl->pubNavMsg(6);
        chassisCtrl->chassisTargetReset();
        openD435i(false);
        return BT::NodeStatus::FAILURE;
    }
}

BT::NodeStatus R2_CTRL::navToTarget(){
    #ifdef PRINT_TREE_STATE
    printTreeState(NAV_TO_TARGET);
    #endif

    return BT::NodeStatus::SUCCESS;
}



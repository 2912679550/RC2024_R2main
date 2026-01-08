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

// // 发起规划请求，并执行底盘运动 进入此函数时说明爪子已经夹到球或者机身中有目标球
// BT::NodeStatus R2_CTRL::decisionAndNav(){  
//     #ifdef PRINT_TREE_STATE
//     printTreeState(WAITING_MCTS);
//     #endif
//     // 最先判断，到导航到位且当前期望的导航终点是谷仓的话可以放球
//     if(chassis_nav_finish == true && chassisCtrl->target_nav_num <= 4){
//         upperCtrl->currentAble2Put = true;
//         // 电机停转
//         upperCtrl->set_roller_tape(0.0, 0.0);
//         chassisCtrl->twoCamBallClean(); // 清空底盘中的球信息缓存
//         return BT::NodeStatus::SUCCESS;
//     }
//     // 进入这个函数说明爪子已经夹到球且机身中没有其他球、爪子夹到球但是机身中还有其他球、没有夹到球但是身体中有球
//     // 1. 发起规划请求
//     r2_main::msg::MCTSAsk ask;
//     ask.able_plan = true;
//     #ifdef USE_MCTS
//     // 送入加权规划
//     if(mctsPlan == false) D435Pub->publish(ask);
//     else{
//         ask.able_plan = false;
//         D435Pub->publish(ask);
//     }
//     if(currentValueUsed == false) storePlanned = choose_store();
//     #else
//     mctsPlan = true;
//     storePlanned = 2;
//     #endif
//     if(mctsPlan == true){
//         // 等待机身中只有己方球或者爪子夹到球,下方while不会一直循环,只是作为罗列条件的一种形式
//         while(1){
//             if(ballInBody.size() == 1 && ballInBody[0] == ownBallType) break;
//             if(upperCtrl->isBallInJaw == true && ballInBody.size() == 0) break;
//             return BT::NodeStatus::SUCCESS;
//         }
//         // 发送规划的目标框号
//         // 防止底盘在Parking与AutoRun之间来回切换状态导致抖动，在车辆开入x某一阈值之内后不再发送导航数据
//         if(fabs(chassis_pos_x) < 1000.0 && fabs(chassis_pos_y) > STORE_Y_MIN) return BT::NodeStatus::SUCCESS;  // Always return SUCCESS
//         chassisCtrl->pubNavMsg(storePlanned);
//     }
//     return BT::NodeStatus::SUCCESS;  // Always return SUCCESS
// }

// 发起规划请求，并执行底盘运动 进入此函数时说明爪子已经夹到球或者机身中有目标球
BT::NodeStatus R2_CTRL::decisionAndNav(){  
    static bool arrivedViewBallArea = false;
    static bool ablePlan = false;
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
        chassisCtrl->useTargetDis = false;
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
        return BT::NodeStatus::FAILURE;
    }
}

BT::NodeStatus R2_CTRL::navToTarget(){
    #ifdef PRINT_TREE_STATE
    printTreeState(NAV_TO_TARGET);
    #endif

    return BT::NodeStatus::SUCCESS;
}



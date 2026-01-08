#include "btc_ctrl/btc_ctrl.hpp"

R2_CTRL::R2_CTRL(int ballType,rclcpp::Node::SharedPtr nodeIn)
{
    // 先将可能在外部创建的节点传入成员类内部，再判断是否是空指针，成员类内部也会自行判断指针是否为空
    chassisCtrl =  new CHASSIS_CTRL(nodeIn);
    upperCtrl =  new UPPER_CTRL(nodeIn);

    if(nodeIn == nullptr) node = rclcpp::Node::make_shared("r2_ctrl_node");
    else node = nodeIn;

    ballNumSub = node->create_subscription<comlib_pkg::msg::BallNum>(UPPER_BALL_NUM, 1, std::bind(&R2_CTRL::ballNumCallback, this, std::placeholders::_1));
    mctsAskSub = node->create_subscription<yolov5_openvino::msg::MCTSAsk>(MCTS_DECISION, 1, std::bind(&R2_CTRL::mctsAskCallback, this, std::placeholders::_1));
    D435Pub = node->create_publisher<yolov5_openvino::msg::D435iStart>(D435START, 1);

    ownBallType = ballType;
    chassisCtrl->ownBallType = ownBallType;
    upperCtrl->ownBallType = ownBallType;

    // * 行为树相关
    // 第一分支
    factory.registerSimpleCondition("isBallInJawOrBody", std::bind(&R2_CTRL::ballInJawBody, this));
    factory.registerSimpleAction("waitingMCTS", std::bind(&R2_CTRL::decisionAndNav, this));
    // 第二分支
    factory.registerSimpleCondition("inStoreArea", std::bind(&R2_CTRL::inStoreArea, this));
    // 第三分支
    factory.registerSimpleCondition("isBallInCamA", std::bind(&R2_CTRL::ballInCamA, this));
    factory.registerSimpleCondition("isBallInKinect", std::bind(&R2_CTRL::ballInKinect, this));
    factory.registerSimpleAction("navToTarget", std::bind(&R2_CTRL::navToTarget, this));


    // * 行为树构建
    tree = factory.createTreeFromText(main_xml_tree);
    std::cout<<"Behavior Tree Created!!!" << std::endl;
}

// todo 集中处理下属节点的所有回调
void R2_CTRL::ros_spin_some(){
    upperCtrl->ros_spin_some();
    chassisCtrl->ros_spin_some();
    rclcpp::spin_some(node);
}

int R2_CTRL::choose_store(){
    // 结合MCTS返回的价值与距离加权，选择一个最优的存储位置
    // 一并计算并存储到每个框的距离，同时获取最大值与最小值，方便归一化
    float maxDistance = 0.0;
    float minDistance = 12000.0;
    float distance[5];
    for (int i = 0; i < 5;i++){
        // 计算当前的机器人位置到五个谷仓放球位置的距离
        distance[i] = sqrt(pow(chassis_pos_x - BALL_STORE_X[i], 2) + pow(chassis_pos_y - BALL_STORE_Y[i], 2));
        if(distance[i] > maxDistance) maxDistance = distance[i];
        if(distance[i] < minDistance) minDistance = distance[i];
    }
    std::cout << "Debug Flag Mid" << std::endl;
    // 归一化
    float maxScore = -100.0;
    int maxIndex = 0;
    for (int i = 0; i < 5;i++){
        float score = mctsValue[i] * scaleMCTS + 
                        (1 - (distance[i] - minDistance) / (maxDistance - minDistance)) * scaleDistance;
        if(score > maxScore){
            maxScore = score;
            maxIndex = i;
        }
    }
    // mctsPlan = true;
    currentValueUsed = true;
    return maxIndex;
}

void R2_CTRL::openD435i(bool open){
    yolov5_openvino::msg::D435iStart ask;
    ask.able = open;
    D435Pub->publish(ask);
}

void R2_CTRL::ballNumCallback(const comlib_pkg::msg::BallNum::SharedPtr msg)
{
    // // 当有球进入时计数器才会发布
    // if(msg->type_in_body.size() == 0) return;
    // ballInBody.push_back(msg->type_in_body[msg->type_in_body.size() - 1]);  // 加入到机身的球队列末尾、
    // // 队列大小限制 
    // while(ballInBody.size()>MAX_BALL_IN_BODY)  ballInBody.erase(ballInBody.begin());

    static bool init = false;
    static int purpleNum = 0;
    static int ownNum = 0.0;
    static int lastPurple = 0;
    static int lastOwn = 0;
    if (init == false)
    {
        // 第一次存储
        purpleNum = msg->purple_num;
        ownNum = msg->own_num;
        lastPurple = msg->purple_num;
        lastOwn = msg->own_num;
        init = true;
    }
    else
    {
        // 获取变化量
        int changeOwn = msg->own_num - lastOwn;
        int changePurple = msg->purple_num - lastPurple;
        // 存储当前数据
        lastOwn = msg->own_num;
        lastPurple = msg->purple_num;
        if(changeOwn > 0){
            ballInBody.push_back(ownBallType);  // 加入到机身的球队列末尾
        }else if(changeOwn < 0 && ballInBody[ballInBody.size() - 1] == ownBallType){
            ballInBody.erase(ballInBody.end());
        }

        if(changePurple > 0){
            ballInBody.push_back(PURPLE_BALL);
        }else if(changePurple < 0 && ballInBody[ballInBody.size() - 1] == PURPLE_BALL){
            ballInBody.erase(ballInBody.end());
        }
    }
}

bool MCTS_BAC_ENABLE = true;
void R2_CTRL::mctsAskCallback(const yolov5_openvino::msg::MCTSAsk::SharedPtr msg)
{
    if( MCTS_BAC_ENABLE == false){
        currentValueUsed = true;
        return;
    }
    if(msg->value_list.size() == 0)
        return;
    currentValueUsed = false;
    mctsValue = msg->value_list;
    std::cout << "MCTS VALUE" << mctsValue.size() << std::endl;
}

void R2_CTRL::ballQueueCorrect()
{
    if(upperCtrl->isBallInJaw == true){
        // 如果身体中没有球,跳过
        if(ballInBody.size() != 0){
            // 从前往后遍历，如果遇到目标球，则清空目标球以及其之前的球
            for (auto i = 0;i<ballInBody.size();i++){
                if(ballInBody[i] == ownBallType){
                    ballInBody.erase(ballInBody.begin(), ballInBody.begin() + i + 1);
                    break;  
                }
            }
        }
    }
}

// * 打印相关

void R2_CTRL::printTreeState(int stateIn){
    
    try {
        std::cout << "Tree State:\t\t" << NODENAME.at(stateIn) << std::endl;
    } catch (const std::out_of_range& e) {
        std::cout << "Tree State:\t\t" << "Unknown state: " << stateIn << std::endl;
    }
}

void R2_CTRL::printInform(){
    // 打印上层状态
    std::cout   <<"Able2Put: "<< upperCtrl->currentAble2Put 
                <<"\tBallInJaw: "<< upperCtrl->isBallInJaw 
                <<"\tBallTypeCamB: "<< upperCtrl->currentBallType
                << std::endl;
    // 打印期望转速
    std::cout   << "Exp Roller Speed :\t" << upperCtrl->expRollerSpeed
                << "Exp Tape Speed :\t"<< upperCtrl->expTapeSpeed
                << std::endl;
    // 打印底盘位置与目标
    std::cout   <<"Chassis Pos: (\t"<< chassis_pos_x <<",\t"<< chassis_pos_y<<",\t"<< chassis_pose <<")"
                << std::endl;
    // 打印底盘期望位置
    std::cout   <<"Chassis Target: (\t"<< chassisCtrl->target_x <<",\t"<< chassisCtrl->target_y <<",\t"<<chassisCtrl->target_pose<<")"
                << std::endl;
    std::cout << "Nav Finish: \t" << chassis_nav_finish << std::endl;
    // 打印期望路径好
    std::cout << "Nav Num: \t" << chassisCtrl->target_nav_num << std::endl;
    // 打印期望球坐标
    std::cout << "Target Ball Pos: "<< "(\t"<< chassisCtrl->targetBall.x <<",\t"<< chassisCtrl->targetBall.y <<")"<<std::endl;
    // 打印身体中的球数量与序列
    std::cout   <<"BallInBody: ";
    for (auto i = 0;i<ballInBody.size();i++){
        // 红球
        if(ballInBody[i] == RED_BALL) std::cout << "\033[1;31m R \033[0m\t";
        // 蓝球
        else if(ballInBody[i] == BLUE_BALL) std::cout << "\033[1;34m B \033[0m\t";
        // 紫球
        else if(ballInBody[i] == PURPLE_BALL) std::cout << "\033[1;35m P \033[0\t";
    }
    std::cout << "\t num: " << ballInBody.size();
    std::cout << std::endl;
    // 打印相机视野中的球数量
    std::cout   <<"Own Ball In Kinect:\t"<<own_info_kinect.size()
                << "    Own Ball In CamA:\t"<< own_info_camA.size()
                << std::endl;

}


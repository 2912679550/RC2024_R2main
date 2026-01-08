#include "r2_uppers/A1motor.hpp"


A1_MOTORS_CONTROLLER::A1_MOTORS_CONTROLLER(std::string channel_pub, std::string channel_sub,rclcpp::Node::SharedPtr nodeIn)
{
    if(nodeIn == nullptr) {
        std::cout<<"A1_MOTORS_CONTROLLER get a nullptr, create a new node"<<std::endl;
        node = rclcpp::Node::make_shared("a1_motors_controller_node");
    }else node = nodeIn;

    std::cout << "A1 MOTOR created" << std::endl;
    motorPub = node->create_publisher<r2_main::msg::MotorMsg>(channel_pub, 10);
    motorSub = node->create_subscription<r2_main::msg::MotorMsgBack>
                    (channel_sub,10, std::bind(&A1_MOTORS_CONTROLLER::motor_callback, this, std::placeholders::_1));
    motorTimer.reset();

    motors[0].dir = -1;
    motors[1].dir = 1;

    motors[0].zeroMath = 0;
    motors[1].zeroMath = 0;
}

void A1_MOTORS_CONTROLLER::motor_calibrate(){
    // rclcpp::spin_some(node);
    for (int i = 0; i < 2; i++)
    {
        motors[i].caliFlag = true;
        motors[i].caliPos = motors[i].currentState.pos - motors[i].zeroMath;
        std::cout << "Motor " << i << " Cali Pos:\t" << motors[i].caliPos<<std::endl;
    }
    // std::cout << ""
}

void A1_MOTORS_CONTROLLER::set_pos_both(float pos , float Kp, float Kd){
    r2_main::msg::MotorMsg msg;
    msg.mode = POS_MODE;
    // 公用参数
    msg.t = 0;
    msg.w = 0;
    msg.k_p = Kp;
    msg.k_w = Kd;
    // 电机1参数
    msg.id = 0;
    msg.pos = pos * motors[0].dir + motors[0].caliPos;
    motorPub->publish(msg);
    rclcpp::sleep_for(std::chrono::milliseconds(1));
    // 电机2参数
    msg.id = 1;
    msg.pos = pos * motors[1].dir + motors[1].caliPos;
    motorPub->publish(msg);
}

void A1_MOTORS_CONTROLLER::set_speed_both(float speed, float Kd){
    r2_main::msg::MotorMsg msg;
    msg.mode = SPEED_MODE;
    // 公用参数
    msg.t = 0;
    msg.pos = 0;
    msg.k_p = 0;
    msg.k_w = Kd;
    // 电机1参数
    msg.id = 0;
    msg.w = speed * motors[0].dir;
    motorPub->publish(msg);
    rclcpp::sleep_for(std::chrono::milliseconds(1));
    // 电机2参数
    msg.id = 1;
    msg.w = speed * motors[1].dir;
    motorPub->publish(msg);
}

void A1_MOTORS_CONTROLLER::set_pos(int id , float pos, float Kp, float Kd){
    r2_main::msg::MotorMsg msg;
    msg.id = id;
    msg.mode = POS_MODE;
    msg.t = 0;
    msg.w = 0;
    msg.pos = pos * motors[id].dir + motors[id].caliPos;
    msg.k_p = Kp;
    msg.k_w = Kd;
    motorPub->publish(msg);
}

void A1_MOTORS_CONTROLLER::set_speed(int id, float speed, float Kd){
    r2_main::msg::MotorMsg msg;
    msg.id = id;
    msg.mode = SPEED_MODE;
    msg.t = 0;
    msg.w = speed * motors[id].dir;
    msg.pos = 0;
    msg.k_p = 0;
    msg.k_w = Kd;
    motorPub->publish(msg);
}

// void A1_MOTORS_CONTROLLER::set_speed2pos(int ctrlNum){
//     rclcpp::spin_some(node);
//     // r2_main::msg::MotorMsg msg;
//     // 计算距离目标点最远的pos
//     float farPos = abs(motors[0].currentState.pos - speed2PosList[ctrlNum][2]) > abs(motors[1].currentState.pos - speed2PosList[ctrlNum][2]) ? 
//                     motors[0].currentState.pos : motors[1].currentState.pos;
//     // float meanPos = (motors[0].currentState.pos + motors[1].currentState.pos) / 2;  // 同时控制两个电机，取位置均值
//     if (abs(motors[0].currentState.pos - speed2PosList[ctrlNum][2]) < speed2PosList[ctrlNum][5] || 
//         abs(motors[1].currentState.pos - speed2PosList[ctrlNum][2]) < speed2PosList[ctrlNum][5] ){
//         set_pos_both(speed2PosList[ctrlNum][2], speed2PosList[ctrlNum][3], speed2PosList[ctrlNum][4]);
//     }else{
//         set_speed_both(MySgn(speed2PosList[ctrlNum][2] - farPos) * speed2PosList[ctrlNum][0], speed2PosList[ctrlNum][1]);
//     }
// }
int lastNum = -1;
int dir = 0;
bool arrivePos = false; // 进入一次位置阈值之后，以后都使用位置环，除非新的目标路径被选中
MYTIMER watchDog;
void A1_MOTORS_CONTROLLER::set_speed2pos(int ctrlNum)
{
    rclcpp::spin_some(node);
    // 如果换了目标指令或者看门狗超时，
    // 避免出现调试过程中如果按了s键退出了位置环模式，再次直接按相同的位置指令时会直接进入位置环的现象
    if (ctrlNum != lastNum || watchDog.get_ms() > 500){
        lastNum = ctrlNum;
        // 计算最远位置的电机角度值
        float farPos = abs(motors[0].currentState.pos - speed2PosList[ctrlNum][2]) > abs(motors[1].currentState.pos - speed2PosList[ctrlNum][2]) ? 
                        motors[0].currentState.pos : motors[1].currentState.pos;
        // 根据角度值修改速度方向
        dir = MySgn(speed2PosList[ctrlNum][2] - farPos);
        arrivePos = false;
    }
    watchDog.reset();

    if(dir < 0){  // 从下往上转，差值由正变负
        if ((motors[0].currentState.pos - speed2PosList[ctrlNum][2]) < speed2PosList[ctrlNum][5] ||
            (motors[1].currentState.pos - speed2PosList[ctrlNum][2]) < speed2PosList[ctrlNum][5] ||
            arrivePos){
            arrivePos = true;
            set_pos_both(speed2PosList[ctrlNum][2], speed2PosList[ctrlNum][3], speed2PosList[ctrlNum][4]);
        }else set_speed_both(dir * speed2PosList[ctrlNum][0], speed2PosList[ctrlNum][1]);
    }else if (dir > 0){ // 从上往下转，差值由负变正
        if ((motors[0].currentState.pos - speed2PosList[ctrlNum][2]) > -speed2PosList[ctrlNum][5] ||
            (motors[1].currentState.pos - speed2PosList[ctrlNum][2]) > -speed2PosList[ctrlNum][5] || 
            arrivePos){
            arrivePos = true;
            set_pos_both(speed2PosList[ctrlNum][2], speed2PosList[ctrlNum][3], speed2PosList[ctrlNum][4]);
        }else  set_speed_both(dir * speed2PosList[ctrlNum][0], speed2PosList[ctrlNum][1]);
    }else{
        set_torque(0, 0);
        set_torque(1, 0);
    }
}

void A1_MOTORS_CONTROLLER::set_speed2pos(float absSpeed, float KdSpeed , float pos, float KpPos, float KdPos , float threshold){
    rclcpp::spin_some(node);
    // r2_main::msg::MotorMsg msg;
    // 计算距离目标点最远的pos
    float farPos = abs(motors[0].currentState.pos - pos) > abs(motors[1].currentState.pos - pos) ? 
                    motors[0].currentState.pos : motors[1].currentState.pos;
    // float meanPos = (motors[0].currentState.pos + motors[1].currentState.pos) / 2;  // 同时控制两个电机，取位置均值
    if (abs(farPos - pos) < threshold){
        set_pos_both(pos, KpPos, KdPos);
    }else{
        set_speed_both(MySgn(pos - farPos) * absSpeed, KdSpeed);
    }
}

void A1_MOTORS_CONTROLLER::set_torque(int id, float torque){
    r2_main::msg::MotorMsg msg;
    msg.id = id;
    msg.mode = 0;
    msg.t = torque * motors[id].dir;
    msg.w = 0;
    msg.pos = 0;
    msg.k_p = 0;
    msg.k_w = 0;
    motorPub->publish(msg);
}

void A1_MOTORS_CONTROLLER::set_pose_torque(int id, float pos, float torque, float Kp, float Kd){
    r2_main::msg::MotorMsg msg;
    msg.id = id;
    msg.mode = POS_MODE;
    msg.t = torque * motors[id].dir;
    msg.w = 0;
    msg.pos = pos * motors[id].dir + motors[id].caliPos;;
    msg.k_p = Kp;
    msg.k_w = Kd;
    motorPub->publish(msg);
}

void A1_MOTORS_CONTROLLER::set_damper(int id, float Kd){
    r2_main::msg::MotorMsg msg;
    msg.id = id;
    msg.mode = 10;
    msg.t = 0;
    msg.w = 0;
    msg.pos = 0;
    msg.k_p = 0;
    msg.k_w = Kd;
    motorPub->publish(msg);
}

void A1_MOTORS_CONTROLLER::zero_torque(int id){
    r2_main::msg::MotorMsg msg;
    msg.id = id;
    msg.mode = 0;
    msg.t = 0;
    msg.w = 0;
    msg.pos = 0;
    msg.k_p = 0;
    msg.k_w = 0;
    motorPub->publish(msg);
}

// ! ROS 相关

void A1_MOTORS_CONTROLLER::motor_callback(const r2_main::msg::MotorMsgBack::SharedPtr msg){
    // std::cout << "motor callback" << std::endl;
    // std::cout << "Motor0 Pos:\t" << motors[0].currentState.pos;
    motors[msg->id].lastState = motors[msg->id].currentState;
    if(motors[msg->id].caliFlag){
        motors[msg->id].currentState.pos = (msg->pos - motors[msg->id].caliPos) * motors[msg->id].dir;
    }else{
        motors[msg->id].currentState.pos = msg->pos ;
    }
    motors[msg->id].currentState.speed = msg->w * motors[msg->id].dir;
    motors[msg->id].currentState.torque = msg->t * motors[msg->id].dir;
}

void A1_MOTORS_CONTROLLER::ros_spin_some(){
    rclcpp::spin_some(node);
}







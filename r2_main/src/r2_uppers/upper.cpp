#include "r2_uppers/upper.hpp"

UPPER_CTRL::UPPER_CTRL(rclcpp::Node::SharedPtr nodeIn){
    motorCtrl = new A1_MOTORS_CONTROLLER(PC_CTRL_A1, A1_BACK,nodeIn);
    // 允许从外部传入指针也允许自动创建指针
    if (nodeIn == nullptr ){
        std::cout<<"Upper_Ctrl Class get a  nullptr, create a new node"<<std::endl;
        node = rclcpp::Node::make_shared("upper_ctrl_node");
    }else node = nodeIn;

    pc2stm = node->create_publisher<comlib_pkg::msg::UpperPc2Stm>(UPPER_PC2STM, 10);
    stm2pc = node->create_subscription<comlib_pkg::msg::UpperStm2Pc>(UPPER_STM2PC,10, std::bind(&UPPER_CTRL::stm2pcCallback, this, std::placeholders::_1));
    miniCam = node->create_subscription<r2_main::msg::CamBUse>(CAM_B_USE, 10, std::bind(&UPPER_CTRL::camBUseCallback, this, std::placeholders::_1));
    
    // TODO 获取球颜色

    
    // 自动标定
    std::cout << "Cali...." << std::endl;
    for (int i = 0; i < 100; i++)
    {
        motorCtrl->ros_spin_some();
        motorCtrl->zero_torque(0);
        motorCtrl->zero_torque(1);
        rclcpp::sleep_for(std::chrono::milliseconds(5)); // 暂停5ms
    }
    motorCtrl->motor_calibrate();
    std::cout << "Cali Finished!!!" << std::endl;
    std::cout << "Motor0 Cali:\t" << motorCtrl->motors[0].caliPos << std::endl;
    std::cout << "Motor1 Cali:\t" << motorCtrl->motors[1].caliPos << std::endl;
}

UPPER_CTRL::UPPER_CTRL(){

}


// 设定滚轮与摩擦带的期望转速，同时给定了控制是否自动向32打包发送的可选项，默认为自动发送
void UPPER_CTRL::set_roller_tape(float rollerSpeed, float tapeSpeed, bool autoSend){
    expRollerSpeed = rollerSpeed;
    expTapeSpeed = tapeSpeed;
    if(autoSend) send2stm();
}

void UPPER_CTRL::upperRun()
{
    switch(nowState){
        case DEFAULT:
            currentAble2Put = false;
            currentBallType = EMPTY;
            expRollerSpeed = 0;
            expTapeSpeed = 0;
            motorCtrl->zero_torque(0);
            motorCtrl->zero_torque(1);
            send2stm();
            break;
        case GETING_BALL:
            currentAble2Put = false;
            motorCtrl->set_speed2pos(LOW_POS);
            expRollerSpeed = 0.85;
            expTapeSpeed = 0.95;
            send2stm();
            // ! 测试使用
            // 如果32反馈夹到球，传送带倒转将多余球吐出
            if(isBallInJaw){
                nowState = THROWING_BALL;
                // 刷新定时器用来控制下一个状态的持续时间
                upperTimer.reset();
            }
            // ! 测试使用
            break;
        case THROWING_BALL:
            currentAble2Put = false;
            // 最高位置
            motorCtrl->set_speed2pos(HIGH_POS);
            expRollerSpeed = -0.9;
            expTapeSpeed = -0.9;
            send2stm();
            // 非阻塞运行2秒后，进入放球状态，理论上应该等待底盘到位的标志，暂时仍然使用延时处理
            if(upperTimer.get_ms() > 2000){
                nowState = PUTTING_BALL;
                upperTimer.reset();
            }            
            break;
        case PUTTING_BALL:
            motorCtrl->set_speed2pos(HIGH_POS);
            expRollerSpeed = 0.0;
            expTapeSpeed = 0.0;
            // 非阻塞运行2秒后，进入放球状态，理论上应该等待底盘到位的标志，暂时仍然使用延时处理
            if(upperTimer.get_ms() > 2000)   currentAble2Put = true;
            // 等待32反馈夹球状态消失，进入下一个状态（循环回等待取球）
            if(isBallInJaw == false) {
                currentAble2Put = false;
                nowState = GETING_BALL;
                upperTimer.reset();
            }
            send2stm();
            break;
        default:
            break;
        }
}

void UPPER_CTRL::send2stm(){
    comlib_pkg::msg::UpperPc2Stm msg;
    msg.ball_type = currentBallType == ownBallType ? true : false;
    msg.able2put = currentAble2Put;
    msg.roller_speed = expRollerSpeed;
    msg.tape_speed = expTapeSpeed;
    pc2stm->publish(msg);
}

void UPPER_CTRL::stm2pcCallback(const comlib_pkg::msg::UpperStm2Pc::SharedPtr msg){
    isBallInJaw = msg->is_ball_in_jaw;
}

void UPPER_CTRL::camBUseCallback(const r2_main::msg::CamBUse::SharedPtr msg){
    currentBallType = msg->ball_type;
}

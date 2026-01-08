#ifndef COM_PROP_H
#define COM_PROP_H
#include "MySerialPort.hpp"

// 用于收发控制信息的串口
#define CONTROL_PORT "/dev/usb_stm2pc"
/***********************send to upper stm32 prop*************************************/
#define BALLTYPE_ABLE2PUT 0x01
#define SPEED_CTRL 0x11
/*********************receivce from upper stm32 prop***********************************/
#define BALL_IN_JAW 0x21
#define BALL_NUMBER 0x31
/***********************send to chassis stm32 prop*************************************/
#define TARGET_INFO                        0x60    // 目标信息
#define NAV_PATH                          0x61    // 导航点信息
#define Mid360Radar_location			0x53
/*********************receivce from chassis stm32 prop***********************************/
#define LOCATE                          0x71    // 定位信息
#define NAV_FINISH                      0x70    // 导航完成状态



#endif // COM_PROP_H

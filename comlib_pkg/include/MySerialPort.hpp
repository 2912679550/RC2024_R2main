#ifndef MYSERIALPORT_H
#define MYSERIALPORT_H

#include <fcntl.h>
#include <stdio.h>
#include <unistd.h>
#include <termios.h>
#include <string.h>
#include <vector>
#include <stdint.h>

#define COM_FRAME_MAX_LENGTH 0XE0
#define COM_FRAME_MARK 0XEE
#define COM_FRAME_ESCAPE 0XFF

#define HEAD_DETECT 0
#define LENGTH_ACQUIRE 1
#define PROP_ACQUIRE 2
#define DATA_ACQUIRE 3
#define TAIL_CONFIRM 4

// 最大长度224
typedef union
{
    int8_t int8_ts[64];
    int16_t int16_ts[32];
    int32_t int32_ts[16];
    uint8_t uint8_ts[64];
    uint16_t uint16_ts[32];
    uint32_t uint32_ts[16];
    float floats_ts[16];
} DataType;

typedef struct
{
    uint8_t Length;
    uint8_t Prop;
    DataType Data;
} COM_Frame;

typedef struct
{
    uint8_t RecStatus;
    uint8_t RecCounts;
    uint8_t preData;
    uint8_t RecLength;
} FrameRecStatusTypedef;

class MySerialPort
{
public:
    COM_Frame MY_PORT_Com_Receive = {0};
    FrameRecStatusTypedef MY_PORT_ComRecStatus = {0};

    MySerialPort();
    MySerialPort(const char *port);
    ~MySerialPort();

    bool openport();                                                // 打开串口
    void closeport();                                               // 关闭串口
    bool setoptions(int nSpeed, int nBits, char nEvent, int nStop); // 设置串口参数
    void SetProcessData(void (*handler)(COM_Frame *RecFrame));      // 设置处理data的函数
    void FRAME_Send(COM_Frame *SendFrame);                          // 串口发送
    bool FRAME_ReceiveCall();                                       // 串口接收

private:
    int fd;
    const char *portname;
    int readport(uint8_t *buffer);                      // 读数据
    bool writeport(uint8_t *buf, int len);              // 写数据
    void (*ProcessData)(COM_Frame *RecFrame) = nullptr; // 用于数据处理的函数指针
};

#endif
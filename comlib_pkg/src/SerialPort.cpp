#include "MySerialPort.hpp"
#include <iostream>

MySerialPort::MySerialPort() {
}

MySerialPort::MySerialPort(const char* port) {
    portname = port;
    fd = -1;
}

MySerialPort::~MySerialPort() {
    closeport();
}

bool MySerialPort::openport() {
    fd = open(portname, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd == -1) {
        perror("无法打开串口");
        return false; // 打开失败
    }
    return true; // 打开成功
}

void MySerialPort::closeport() {
    if (fd != -1) {
        close(fd);
        fd = -1;
    }
}

bool MySerialPort::setoptions(int nSpeed, int nBits, char nEvent, int nStop) {
    struct termios newtio, oldtio;
    
    if (tcgetattr(fd, &oldtio) != 0) {
        perror("SetupSerial 1");
        return false;
    }

    memset(&newtio, 0, sizeof(newtio));
    newtio.c_cflag  |=  CLOCAL | CREAD;
    newtio.c_cflag &= ~CSIZE;

    switch (nBits) {
        case 7:
            newtio.c_cflag |= CS7;
            break;
        case 8:
            newtio.c_cflag |= CS8;
            break;
    }

    switch (nEvent) {
        case 'o':
        case 'O':
            newtio.c_cflag |= PARENB;
            newtio.c_cflag |= PARODD;
            newtio.c_iflag |= (INPCK | ISTRIP);
            break;
        case 'e':
        case 'E':
            newtio.c_iflag |= (INPCK | ISTRIP);
            newtio.c_cflag |= PARENB;
            newtio.c_cflag &= ~PARODD;
            break;
        case 'n':
        case 'N':
            newtio.c_cflag &= ~PARENB;
            break;
        default:
            break;
    }

    switch (nSpeed) {
        case 2400:
            cfsetispeed(&newtio, B2400);
            cfsetospeed(&newtio, B2400);
            break;
        case 4800:
            cfsetispeed(&newtio, B4800);
            cfsetospeed(&newtio, B4800);
            break;
        case 9600:
            cfsetispeed(&newtio, B9600);
            cfsetospeed(&newtio, B9600);
            break;
        case 115200:
            cfsetispeed(&newtio, B115200);
            cfsetospeed(&newtio, B115200);
            break;
        case 460800:
            cfsetispeed(&newtio, B460800);
            cfsetospeed(&newtio, B460800);
            break;
        default:
            cfsetispeed(&newtio, B9600);
            cfsetospeed(&newtio, B9600);
            break;
    }

    if (nStop == 1)
        newtio.c_cflag &= ~CSTOPB;
    else if (nStop == 2)
        newtio.c_cflag |= CSTOPB;

    newtio.c_cc[VTIME]  = 0;
    newtio.c_cc[VMIN] = 0;

    tcflush(fd, TCIFLUSH);

    if (tcsetattr(fd, TCSANOW, &newtio) != 0) {
        perror("com set error");
        return false;
    }

    return true;
}

int MySerialPort::readport(uint8_t* buffer) {
    if (fd == -1) {
        perror("串口未打开");
        return -1; // 串口未打开
    }

    // 设置文件描述符为非阻塞模式
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags == -1) {
        perror("fcntl error");
        return -1;
    }
    if (fcntl(fd, F_SETFL, flags | O_NONBLOCK) == -1) {
        perror("fcntl error");
        return -1;
    }

    int bytesRead = 0; // 读取的字节数

    // 逐字节读取数据
    uint8_t data;
    int nread = read(fd, &data, 1); // 逐个字节读取
    if (nread == -1) {
        perror("read error");
        return 0;
        // break; // 读取错误，跳出循环
    }
    else if(nread == 0)
        return 0;
    *buffer = data; // 存储读取的数据
    bytesRead = 1;
    
    return bytesRead; // 返回实际读取的字节数
}


bool MySerialPort::writeport(uint8_t* buf, int len) {
    if (fd == -1) {
        perror("串口未打开");
        return false; // 串口未打开
    }

    int nwritten = write(fd, buf, len);
    if (nwritten == -1) {
        perror("write error");
        return false;
    }
    return true;
}

// bool MySerialPort::writeport(uint8_t* buf, int len) {
//     if (fd == -1) {
//         perror("串口未打开");
//         return false; // 串口未打开
//     }

//     fd_set writefds;
//     FD_ZERO(&writefds);
//     FD_SET(fd, &writefds);

//     struct timeval timeout;
//     timeout.tv_sec = 1;  // 设置超时为1秒
//     timeout.tv_usec = 0;

//     // 检查串口是否可写
//     int ret = select(fd + 1, NULL, &writefds, NULL, &timeout);
//     if (ret == -1) {
//         perror("select error");
//         return false;
//     } else if (ret == 0) {
//         perror("write timeout");
//         return false;
//     }

//     int nwritten = write(fd, buf, len);
//     if (nwritten == -1) {
//         perror("write error");
//         return false;
//     }

//     // 确保所有数据都已发送
//     if (tcdrain(fd) == -1) {
//         perror("tcdrain error");
//         return false;
//     }

//     return true;
// }
 
 
void MySerialPort::SetProcessData(void (*handler)(COM_Frame* RecFrame)){
    ProcessData = handler;
}

void MySerialPort::FRAME_Send(COM_Frame* SendFrame)
{
    uint16_t i = 0;
    uint8_t* SendBufTemp;
    uint8_t SendBuf[COM_FRAME_MAX_LENGTH];
    uint8_t length = SendFrame->Length;
    uint8_t lengthTemp = length;
    SendBufTemp = &SendBuf[0];

    *SendBufTemp++ = COM_FRAME_MARK;
    *SendBufTemp++ = length;
    *SendBufTemp++ = SendFrame->Prop;


    for(i = 0;i < length ;i++)
    {
        uint8_t temp = SendFrame->Data.uint8_ts[i];
        if(temp == COM_FRAME_MARK)
        {
         *SendBufTemp++ = COM_FRAME_ESCAPE;
         lengthTemp ++;
        }
        *SendBufTemp++ = temp;
    }
    *SendBufTemp++ = COM_FRAME_MARK;
    lengthTemp += 4;
    SendBuf[1] = lengthTemp;
		
    writeport(SendBuf,lengthTemp);
}

bool MySerialPort::FRAME_ReceiveCall(){
    uint8_t data;
    if(readport(&data)==0) {
        // printf("no data\n" );
        return false; // 没有数据
    }
    else{
        // printf("Received byte: 0x%x\n", data);
    }
    FrameRecStatusTypedef *pRecInfo;
    COM_Frame *pFrame;
    uint8_t RecStatus,preData;

    pRecInfo = &(MY_PORT_ComRecStatus);
    pFrame = &(MY_PORT_Com_Receive);
    
    preData = pRecInfo -> preData;
    RecStatus = pRecInfo -> RecStatus;

    if(COM_FRAME_MARK == data && TAIL_CONFIRM != RecStatus)
    {
        if(COM_FRAME_ESCAPE != preData)
        {
            pRecInfo->RecStatus = HEAD_DETECT;
            RecStatus = HEAD_DETECT;
        }
        else                   
        {
            if(pFrame->Length > 0)
            {
                pFrame->Length--;
            }
        }
    }

    switch(RecStatus)
    {
        case HEAD_DETECT:
            // std::cout<<"HEAD_DETECT"<<std::endl;
            pRecInfo->RecStatus = LENGTH_ACQUIRE;
        break;

        case LENGTH_ACQUIRE:
            // std::cout<<"LENGTH_ACQUIRE"<<std::endl;
            if(data < 4)
            {
                pRecInfo->RecStatus = HEAD_DETECT;
            }
            else
                {
                    pRecInfo->RecLength = data;
                    pFrame->Length = 0;
                    pRecInfo->RecStatus = PROP_ACQUIRE;
                }
        break;

        case PROP_ACQUIRE:
            // std::cout<<"PROP_ACQUIRE"<<std::endl;
            pFrame->Prop = data;
            
            if(pRecInfo->RecLength == 4)//command only don't contain data
            {
                pRecInfo->RecStatus = TAIL_CONFIRM;
            }
            else
            {
                pRecInfo->RecStatus = DATA_ACQUIRE;
            }
        break;

        case DATA_ACQUIRE:
            // std::cout<<"DATA_ACQUIRE"<<std::endl;
        // std::cout<<"RecLength:  "<<pRecInfo->RecLength<<std::endl;
            pRecInfo->RecLength--;
            pFrame->Data.uint8_ts[pFrame->Length++] = data;
            if(pRecInfo->RecLength == 4)
            {
                pRecInfo->RecStatus = TAIL_CONFIRM;
            }
        break;

        case TAIL_CONFIRM:
            // std::cout<<"TAIL_CONFIRM"<<std::endl;
            if(COM_FRAME_MARK == data)
            {
                ProcessData(pFrame);
            }
            pRecInfo->RecStatus = HEAD_DETECT;
        break;

        default:
        {
            pRecInfo->RecStatus = HEAD_DETECT;
            // std::cout<<"default"<<std::endl;
            break;
        }
    }
    pRecInfo->preData = data;
    return true; // 仍有数据
}
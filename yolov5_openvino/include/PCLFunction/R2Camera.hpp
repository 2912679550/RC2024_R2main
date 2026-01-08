#ifndef R2CAMERA_HPP
#define R2CAMERA_HPP
// * yolo

// * 相机
// Intel D435i
#include <librealsense2/rs.hpp>
// #include "D435i.hpp"
#include "Kinect/kinect.hpp"
// * 通用
// 参数解析
// #include "cmd_line_util.h"
#include <iostream>   
#include <string>               
// * opencv
#include "opencv2/opencv.hpp"
#include "opencv2/imgproc/imgproc.hpp"
#include "opencv2/calib3d/calib3d.hpp"
// * pcl
#include "PCLFunction/pcl_function.hpp"
// * usr
#include "yolov5_openvino/msg/ballpos.hpp"
#include "yolov5_openvino/msg/far_cam_control.hpp"
#include "yolov5_openvino/msg/choose_cam.hpp"
#include "yolov5_openvino/msg/judge_getball.hpp"

// * ros通信通道
#define YoloPosCH   "YoloPosChannel"
#define YoloAngleCH   "YoloAngleChannel"
#define JudgeGetballCH     "JudgeGetballChannel"
#define GranStateCH     "GranStateChannel"

// --------------------------------------相机参数--------------------------------------//
// * 相机参数
float intrinsics_near_rgb[12] = {619.0743, 0, 639.0587, 0,
                            0, 619.1910, 370.1195, 0, 
                            0, 0, 1, 0};
float extrinsics_near_rgb[16] = {-0.0048,-0.4766, 0.8791, -117.8829,
                                 -1, 0.0014, -0.0047, -31.4547,
                                 0, -0.8791, -0.4766, 505.7327,
                                 0, 0, 0, 1};
// 看框的d435i
float intrinsics_d435i_rgb[12] = {898.2761, 0, 660.4790, 0,
                            0, 898.0934, 365.3695, 0, 
                            0, 0, 1, 0};
float extrinsics_d435i_rgb[16] = {-1,0,0,0,
                                0,0,-1,-290,
                                0,-1,0,551,
                                0,0,0,1};
// 近场深度相机内参
float intrinsics_near_depth[12] = {518.9007, 0, 331.1748, 0,
                            0, 518.8506, 334.7035, 0, 
                            0, 0, 1, 0}; 
// 近场深度相机外参
float extrinsics_near_depth[16] = {0.0273, -0.7142, 0.6994, -43.0679,
                    -0.9996, -0.0151, 0.0236, 431.7825,
                    0.0063, -0.6998, -0.7143, 105.5313,
                    0, 0, 0, 1.0000};
// 近场相机畸变参数
float tangential_rgb[2] = {6.8602e-4, -7.9426e-4};
float radial_rgb[3] = {0.0581, 0.1287, -0.4046};
float tangential_depth[2] = {4.7136-4, -7.0983e-4};
float radial_depth[3] = {-0.3560, 0.1743, -0.0559};
// D435i 内外参
float D435i_intrinstics[12] = {
    934.693617861258, 0, 664.488325139206, 0,
    0,  941.338351745501, 376.766567631180, 0, 
    0,  0, 1, 0
};

float D435i_extrinsics[16] = {
    1,       0,      0,-396.0533,
    0, -0.4226, 0.9063, 192.6428,
    0, -0.9063,-0.4226,-367.1722,
    0,       0,      0,        1.0
};

// USB相机内参
float intrinsics_usb[12] = {711.6076, 0, 698.0748, 0,
                              0, 712.7727, 327.5886, 0, 
                            0, 0, 1, 0};
// USB相机外参
float extrinsics_usb[16] = {-0.0023, -0.7947,  0.6070, -97.1987,
                            -1.0000,  0.0012, -0.0023, -21.9923,
                             0.0011, -0.6070, -0.7947, 529.4687,
                             0.0000,  0.0000,  0.0000,   1.0000};

// * 坐标变换相关
const float PI = 3.1415926;
const float ROBOT_LENGTH = 600.0f;                      // 机器人长度
const float ANGLE_ROBOT2CAM = 0.5 * PI;             // 机器人坐标系旋转到相机坐标系的角度
const float CAM_Y_IN_ROBOT = 0.5 * ROBOT_LENGTH;    // 相机原点在机器人坐标系下的Y坐标
const float CAM_X_IN_ROBOT = 0.0;                   // 相机原点在机器人坐标系下的X坐标


// --------------------------------------算法相关--------------------------------------//

// 球心坐标
std::vector<struct_ballparam> centers;
// 所有球心角度
std::vector<float> angles;
// 所有球心距离
std::vector<float> dists;
// 存储多帧点云的容器
std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> clouds;

char get_char();

#endif
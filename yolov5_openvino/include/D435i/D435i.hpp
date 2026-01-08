#ifndef INTEL_D435I_CAMERA_HPP
#define  INTEL_D435I_CAMERA_HPP
#include <iostream>
#include <librealsense2/rs.hpp>
#include <opencv2/opencv.hpp>
class D435iCam
{
    public:

        //相机内参
        /*
                fx    0     u0      0
                0     fy    v0      0
                0     0      1      0
        */
        //相机外参
        /*
                r11   r12   r13   tx
                r21   r22   r23   ty
                r31   r32   r33   tz
                0     0     0     1
        */
        // 内参
        float* intrinsics;
        // 外参
        float* extrinsics;

        D435iCam();
        ~D435iCam();
        void init(float* Intrinsics, float* Extrinsics);
        cv::Mat cv_rgbImage;
        cv::Mat cv_depthImage;
        void get_image();
        // inline void rs2::config::enable_stream(int framerate = 0)
    private: 
        rs2_stream stream_type = rs2_stream::RS2_STREAM_COLOR;
        int default_width_rgb = 1280;
        int default_height_rgb = 720;
        rs2_format format = RS2_FORMAT_BGR8;
        // rs2_format format = RS2_FORMAT_BGR8;

        rs2_stream stream_type_depth = rs2_stream::RS2_STREAM_DEPTH;
        int default_width_depth = 1280;
        int default_height_depth = 720;
        rs2_format format_depth = RS2_FORMAT_Z16;
        int default_rate = 30;

        // 管道与配置
        rs2::pipeline* myPipe;
        rs2::config* myConfig;
        rs2::frameset frames;
        rs2::frameset aligned_frames;
};

// int main() {
//     // 创建管道对象
//     rs2::pipeline pipeline;

//     // 创建配置对象并指定需要的数据流类型
//     rs2::config config;
//     config.enable_stream(RS2_STREAM_COLOR, 1280, 720, RS2_FORMAT_RGB8, 30);

//     // 开始处理数据
//     pipeline.start(config);

//     cv::namedWindow("RealSense RGB Stream", cv::WINDOW_AUTOSIZE);

//     try {
//         while (true) {
//             // 等待至少一帧数据的到来
//             auto frames = pipeline.wait_for_frames();

//             // 获取彩色帧
//             rs2::frame color_frame = frames.first_or_default(RS2_STREAM_COLOR);

//             if (!color_frame) {
//                 std::cerr << "No color frame available" << std::endl;
//                 continue;
//             }

//             // 将Realsense帧转换为OpenCV Mat
//             cv::Mat color_image(cv::Size(1280, 720), CV_8UC3, (void*)color_frame.get_data(), cv::Mat::AUTO_STEP);

//             // 显示图像
//             cv::imshow("RealSense RGB Stream", color_image);

//             // 按'q'键退出循环
//             if (cv::waitKey(1) == 'q')
//                 break;
//         }
//     }
//     catch (const rs2::error & e) {
//         std::cerr << "RealSense error calling " << e.get_failed_function() << "(" << e.get_failed_args() << "):\n    " << e.what() << std::endl;
//         return -1;
//     }
//     catch (const std::exception & e) {
//         std::cerr << e.what() << std::endl;
//         return -1;
//     }

//     // 停止管道
//     pipeline.stop();

//     cv::destroyAllWindows();

//     return 0;
// }

#endif

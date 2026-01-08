#include "D435i/D435i.hpp"

D435iCam::D435iCam(){
    myPipe = new rs2::pipeline();
    myConfig = new rs2::config();

    // myConfig->enable_stream(stream_type,  format, default_rate);
    // myConfig->enable_stream(stream_type_depth, format_depth, default_rate);
    myConfig->enable_stream(stream_type_depth, default_width_depth, default_height_depth, format_depth, default_rate);
    myConfig->enable_stream(stream_type, default_width_rgb, default_height_rgb, format, default_rate);
    myPipe->start(*myConfig);

}

void D435iCam::get_image(){
    frames = myPipe->wait_for_frames();
    rs2::align align_to(RS2_STREAM_COLOR);
    // rs2::align align_to(RS2_STREAM_DEPTH);
    rs2::depth_frame org_depth_frame = frames.get_depth_frame(); // 原始深度图
    aligned_frames = align_to.process(frames); // 对齐

    // 得到对齐后的帧
    rs2::depth_frame aligned_depth_frame = aligned_frames.get_depth_frame();
    rs2::video_frame aligned_color_frame = aligned_frames.get_color_frame();


    // 将Realsense帧转换为OpenCV Mat
    cv::Mat color(cv::Size(default_width_rgb, default_height_rgb), CV_8UC3, (void*)aligned_color_frame.get_data(), cv::Mat::AUTO_STEP);
    cv::Mat depth_image(cv::Size(default_width_depth,default_height_depth), CV_16U, (void*)aligned_depth_frame.get_data(), cv::Mat::AUTO_STEP);
    this->cv_rgbImage = color;
    this->cv_depthImage = depth_image;

    if (cv_rgbImage.empty() || cv_depthImage.empty())
    {
        std::cerr << "No frame available" << std::endl;
        return;
    }
    // cv::imshow("depth_org", this->cv_depthImage );
    // cv::waitKey(1);
}

D435iCam::~D435iCam(){
    myPipe->stop();
}

void D435iCam::init(float* Intrinsics, float* Extrinsics){
    intrinsics = Intrinsics;
    extrinsics = Extrinsics;
    // 等待数据流稳定
    for(int i = 0; i < 20; i++)myPipe->wait_for_frames();
}

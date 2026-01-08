#include "mini_camera/mini_camera.hpp"

MINI_CAM::MINI_CAM(std::string channel_pub)
{
    node = rclcpp::Node::make_shared("mini_cam_node");
    camPub = node->create_publisher<r2_main::msg::CamBUse>(channel_pub, 10);

    // TODO 读取相机端口
    std::string camPort;
    node->declare_parameter<std::string>("camPort", "/dev/video0");
    if(node->get_parameter("camPort", camPort)) std::cout << "\033[1;32m camPort:  " << camPort << "\033[0m"<< std::endl;
    else RCLCPP_ERROR(node->get_logger(),"Failed to get param 'camPort'");


    cap.open(camPort);
    if (!cap.isOpened())
    {
        std::cout << "Error: Can't open camera." << std::endl;
    }
    else
    {
        std::cout << "Camera opened." << std::endl;
    }
}

// 实时获取图像
void MINI_CAM::get_image(bool printFlag = false){
    cap >> originRGB;
    if (printFlag)
    {
        if (originRGB.empty())
        {
            std::cout << "Error: Can't get image." << std::endl;
        }
        else
        {
            cv::imshow("CAM_B", originRGB);
            // cameraCtrl = cv::waitKey(1);
        }
    }
}

// 保存图像
void MINI_CAM::save_image(std::string path){
    static int count = 0;
    count++;
    std::string name = path + std::to_string(count) + ".png";
    cv::imwrite(name, originRGB);
}

// 判断颜色并发布
void MINI_CAM::typeJudge(){
    static int redCount = 0;
    static int blueCount = 0;
    r2_main::msg::CamBUse msg;

    // TODO 判断红球记录次数
    if(processer.redConfidence > RED_THRES) redCount++;
    else redCount = 0;

    // TODO 判断蓝球记录次数
    if (processer.blueConfidence > BLUE_THRES) blueCount++;
    else blueCount = 0;

    if (redCount > JUDGE_TIMES)
    {
        msg.ball_type = RED_BALL;
        // msg.truth = processer.redConfidence;
    }
    else if (blueCount > JUDGE_TIMES)
    {
        msg.ball_type = BLUE_BALL;
        // msg.truth = processer.blueConfidence;
    }
    else
    {
        msg.ball_type = PURPLE_BALL;
        // msg.truth = processer.purpleOrEmptyConfidence;
    }

    camPub->publish(msg);
}

// ! ====================================================================================
// ! ====================================================================================

// 从指定路径加载图像
void IMG_PROCESS::load_img(std::string path, std::string name){
    oriImg = new cv::Mat();
    *oriImg = cv::imread(path + name);
    if (oriImg->empty())
    {
        std::cout << "Error: Can't load image." << std::endl;
    }
}

// RGB转HSV, 输入量为类内指针
void IMG_PROCESS::rgb2hsv(){
    cv::cvtColor(*oriImg, hsvImg, cv::COLOR_BGR2HSV);
}

// RGB转HSV，输入量为指针
void IMG_PROCESS::rgb2hsv(cv::Mat *imgIn , cv::Mat *imgOut){
    cv::cvtColor(*imgIn, *imgOut, cv::COLOR_BGR2HSV);
}

cv::Mat IMG_PROCESS::get_hsv_mean(int sampleStep ,bool printFlag ){
    cv::Mat hsvMean = cv::Mat::zeros(3, 1, CV_32F);
    float hMax = 0;
    float hMin = 255;
    float count = 0;
    float purpleCount = 0;
    float redCount = 0;
    float blueCount = 0;
    for (int i = 0; i < hsvImg.rows; i += sampleStep)
    {
        for (int j = 0; j < hsvImg.cols; j += sampleStep){
            hsvMean += hsvImg.at<cv::Vec3b>(i, j);
            count++;

            if (hsvImg.at<cv::Vec3b>(i, j)[0] > hMax)       hMax = hsvImg.at<cv::Vec3b>(i, j)[0];
            if (hsvImg.at<cv::Vec3b>(i, j)[0] < hMin)       hMin = hsvImg.at<cv::Vec3b>(i, j)[0];
            if (hsvImg.at<cv::Vec3b>(i, j)[0] > PURPLE[0] && hsvImg.at<cv::Vec3b>(i, j)[0] < PURPLE[1])     purpleCount++;
            if (hsvImg.at<cv::Vec3b>(i, j)[0] > RED[0] && hsvImg.at<cv::Vec3b>(i, j)[0] < RED[1])           redCount++;
            if (hsvImg.at<cv::Vec3b>(i, j)[0] > RED2[0] && hsvImg.at<cv::Vec3b>(i, j)[0] < RED2[1])         redCount++;
            if (hsvImg.at<cv::Vec3b>(i, j)[0] > BLUE[0] && hsvImg.at<cv::Vec3b>(i, j)[0] < BLUE[1])         blueCount++;
        }
    }
    hsvMean = hsvMean / count;
    hsvMean = hsvMean.t();
    purpleOrEmptyConfidence = purpleCount / count * 100;
    redConfidence = redCount / count * 100;
    blueConfidence = blueCount / count * 100;

    if(printFlag){
        std::cout << "hsvMean: " << hsvMean << std::endl;
        std::cout << "hMax: " << hMax << std::endl;
        std::cout << "hMin: " << hMin << std::endl;
        std::cout << "count: " << count << std::endl;
        // std::cout << "purple percent:\t"<< purpleCount  << "\t%" << std::endl;
        // std::cout << "red percent:\t"   << redCount     << "\t%" << std::endl;
        // std::cout << "blue percent:\t"  << blueCount    << "\t%" << std::endl;
        std::cout << "purple percent:\t"<< purpleOrEmptyConfidence  << "\t%"<< std::endl;
        std::cout << "red percent:\t"   << redConfidence      << "\t%"<< std::endl;
        std::cout << "blue percent:\t"  << blueConfidence     << "\t%"<< std::endl;
    }
    return hsvMean;
}

// 获取输入图像的HSV均值，同时支持按照步长采样
cv::Mat IMG_PROCESS::get_hsv_mean(cv::Mat *imgIn, int sampleStep,bool printFlag ){
    cv::Mat hsvMean = cv::Mat::zeros(3, 1, CV_32F);
    float hMax = 0;
    float hMin = 255;
    float count = 0;
    float purpleCount = 0;
    float redCount = 0;
    float blueCount = 0;
    for (int i = 0; i < imgIn->rows; i += sampleStep)
    {
        for (int j = 0; j < imgIn->cols; j += sampleStep){
            hsvMean += imgIn->at<cv::Vec3b>(i, j);
            count++;

            if (imgIn->at<cv::Vec3b>(i, j)[0] > hMax)       hMax = imgIn->at<cv::Vec3b>(i, j)[0];
            if (imgIn->at<cv::Vec3b>(i, j)[0] < hMin)       hMin = imgIn->at<cv::Vec3b>(i, j)[0];
            if (imgIn->at<cv::Vec3b>(i, j)[0] > PURPLE[0] && imgIn->at<cv::Vec3b>(i, j)[0] < PURPLE[1])     purpleCount++;
            if (imgIn->at<cv::Vec3b>(i, j)[0] > RED[0] && imgIn->at<cv::Vec3b>(i, j)[0] < RED[1])           redCount++;
            if (imgIn->at<cv::Vec3b>(i, j)[0] > RED2[0] && imgIn->at<cv::Vec3b>(i, j)[0] < RED2[1])         redCount++;
            if (imgIn->at<cv::Vec3b>(i, j)[0] > BLUE[0] && imgIn->at<cv::Vec3b>(i, j)[0] < BLUE[1])         blueCount++;
        }
    }
    hsvMean = hsvMean / count;
    hsvMean = hsvMean.t();
    purpleOrEmptyConfidence = purpleCount / count * 100;
    redConfidence = redCount / count * 100;
    blueConfidence = blueCount / count * 100;

    if(printFlag){
        std::cout << "hsvMean: " << hsvMean << std::endl;
        std::cout << "hMax: " << hMax << std::endl;
        std::cout << "hMin: " << hMin << std::endl;
        std::cout << "count: " << count << std::endl;
        // std::cout << "purple percent:\t"<< purpleCount  << "\t%" << std::endl;
        // std::cout << "red percent:\t"   << redCount     << "\t%" << std::endl;
        // std::cout << "blue percent:\t"  << blueCount    << "\t%" << std::endl;
        std::cout << "purple percent:\t"<< purpleOrEmptyConfidence  << "\t%"<< std::endl;
        std::cout << "red percent:\t"   << redConfidence      << "\t%"<< std::endl;
        std::cout << "blue percent:\t"  << blueConfidence     << "\t%"<< std::endl;
    }
    return hsvMean;
}

IMG_PROCESS::IMG_PROCESS(cv::Mat *imgIn)
{
    oriImg = imgIn;
}




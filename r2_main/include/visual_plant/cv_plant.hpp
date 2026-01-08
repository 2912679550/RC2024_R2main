/*
 * cv_plant.hpp
 * Created on: 2024. 4. 11.
 * Author: Vulcan
 * Description: This file is for the plant of the cv function
*/
#include <opencv2/opencv.hpp>
#include "r2_chassis/chassisMathParam.hpp"
#include "channel.hpp"

// * user Define
#define MAX_HEIGHT 400 //600
#define MAX_WIDTH 600 //900

// colors
// 注意：opencv中的颜色是BGR
#define WHITE   cv::Scalar(255, 255, 255)       // rgb(255, 255, 255)
#define RED     cv::Scalar(89, 121, 238)        // rgb(238, 121, 89)
#define BLUE    cv::Scalar(174, 113, 50)        // rgb(50, 113, 174)
#define PURPLE  cv::Scalar(177, 121, 186)       // rgb(186, 121, 177)
#define YELLOW  cv::Scalar(153, 247, 255)       // rgb(255, 247, 153)
#define BODY_COLOR cv::Scalar(120, 74, 39)      // rgb(39, 74, 120)
#define ROLLER_COLOR cv::Scalar(151, 164, 0)    // rgb(0, 164, 151)
#define GREEN cv::Scalar(200, 213, 177)         // rgb(177, 213, 200)



class CV_PLANTER{
    public:
        CV_PLANTER(int height, int width);
        cv::Mat plantBoard;
        void reset_board();
        void draw_robot(float x, float y, float pose,bool visualLine = false);
        void draw_ball(float x, float y, int type , bool filled = true);
    private:
        // 常规的坐标系转换为图像坐标系 
        POINT_XY axes2img(float x, float y,float axes_x_min = MAP_X_MIN, float axes_x_max = MAP_X_MAX, float axes_y_min = MAP_Y_MIN, float axes_y_max = MAP_Y_MAX);
};

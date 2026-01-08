#ifndef PCL_FUNCTION_HPP
#define PCL_FUNCTION_HPP


#include <iostream>              //标准C++库中的输入输出的头文件
#include <opencv2/opencv.hpp>
#include <pcl/io/pcd_io.h>       //PCD读写类相关的头文件
#include <pcl/point_types.h>     //PCL中支持的点类型的头文件
#include <pcl/visualization/pcl_visualizer.h>
#include "Openvino/yolo_openvino.hpp"
#include <iostream>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <pcl/common/common.h>
#include <boost/thread/thread.hpp>
#include <pcl/sample_consensus/ransac.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/sample_consensus/sac_model_sphere.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/features/normal_3d.h>
#include <pcl/sample_consensus/sac_model_circle3d.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/extract_indices.h>
#include <boost/thread/thread.hpp>
#include <boost/make_shared.hpp>

struct struct_ballparam
{
    float x;
    float y;
    float z;
    float r;
    int8_t id;
    float probability;
    // 图像中的位置
    cv::Rect rect;
};

// 远场相机计算的结果
struct farvision_result
{
    float angle;
    float yolo_centerX;
    float yolo_centerY;
    float yolo_distance;
};

// 发送给stm32的控制数据
struct control_STM32
{
    float angle;
    float velocity;
};

class PCLFuction
{
    public:
        bool useRansac = false; // 是否使用Ransac拟合
        bool useleast_squares = true;  // 是否使用最小二乘拟合 
        PCLFuction();
        PCLFuction(bool least_squares_viewers, bool ransac_viewers);
        ~PCLFuction();
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;
        void set_point_cloud(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud);
        // 获得球的大概位置，最快
        struct_ballparam fast_ball(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, bool is_visible = false, bool is_printf = false);
        // ransac拟合球
        struct_ballparam ransac_ball(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, bool is_visible = false, bool is_printf = false);
        // 最小二乘拟合球
        struct_ballparam least_squares_ball(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, bool is_visible = false, bool is_printf = false);
        // SAC_RANSAC拟合球
        struct_ballparam sac_ransac_ball(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, bool is_visible = false, bool is_printf = false, float ransac_tre = 0.5, int MaxIterations = 500, int meanK = 50);
        // 带约束的最小二乘拟合球
        struct_ballparam con_leasts_ball(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, bool is_visible = false, bool is_printf = false);
        // RANSAC+RANSAC拟合球
        struct_ballparam multi_ransac_ball(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, bool is_visible = false, bool is_printf = false);
        // 法向量约束的欧式聚类分割
        void euclidean_cluster(pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud, bool is_visible = false, bool is_printf = false);
        // 基于曲率的点云筛选
        void curvature_cluster(pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud, bool is_visible, bool is_printf);
        // 计算两个框的IOU
        float calculate_iou(Object object_last, Object object_now);
        // 可视化多个点云与拟合出的球// 代码还有问题0417
        void visual_ball(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, struct_ballparam ball, bool is_visible = false);
        // 计算圆内点的平均深度
        float calculate_depth(cv::Mat depth, int x, int y, int r);
    

    private:
        
        pcl::visualization::PCLVisualizer::Ptr Ransac_viewer;
        pcl::visualization::PCLVisualizer::Ptr least_squares_viewer;
};


#endif
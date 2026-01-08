
#include "PCLFunction/pcl_function.hpp"
#include <pcl/sample_consensus/sac_model_circle3d.h>
#include <chrono>
#include <pcl/features/normal_3d.h>
#include <pcl/segmentation/extract_clusters.h>

PCLFuction::PCLFuction()
{
    // 点云初始化、viewer视图初始化
    cloud = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
    if(useleast_squares) least_squares_viewer = pcl::visualization::PCLVisualizer::Ptr(new pcl::visualization::PCLVisualizer("least_squares Viewer"));
    if(useRansac) Ransac_viewer = pcl::visualization::PCLVisualizer::Ptr(new pcl::visualization::PCLVisualizer("RANSAC Viewer"));
}

PCLFuction::PCLFuction(bool least_squares_viewers, bool ransac_viewers)
{
    // 点云初始化、viewer视图初始化
    cloud = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
    if(useleast_squares && least_squares_viewers) least_squares_viewer = pcl::visualization::PCLVisualizer::Ptr(new pcl::visualization::PCLVisualizer("least_squares Viewer"));
    if(useRansac && ransac_viewers) Ransac_viewer = pcl::visualization::PCLVisualizer::Ptr(new pcl::visualization::PCLVisualizer("RANSAC Viewer"));
}

PCLFuction::~PCLFuction()
{

}

void PCLFuction::set_point_cloud(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud){
    this->cloud = cloud;
}

//* ransac拟合球
struct_ballparam PCLFuction::ransac_ball(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, bool is_visible, bool is_printf){
    auto start = std::chrono::steady_clock::now();
    // 体素滤波
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> sor;
    sor.setInputCloud (cloud);
    sor.setLeafSize (10.0f, 10.0f, 10.0f);
    sor.filter (*cloud_filtered);
    // RANSAC拟合
    pcl::SampleConsensusModelCircle3D<pcl::PointXYZ>::Ptr model_circle3D(new pcl::SampleConsensusModelCircle3D<pcl::PointXYZ>(cloud_filtered));
    pcl::RandomSampleConsensus<pcl::PointXYZ> ransac(model_circle3D);
    ransac.setDistanceThreshold(0.1);          //距离阈值
    ransac.setMaxIterations(10000);               //最大迭代次数
    ransac.computeModel();                      //计算模型
    pcl::IndicesPtr inliers(new std::vector<int>);  
    ransac.getInliers(*inliers);
    //提取
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_circle3D(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::copyPointCloud<pcl::PointXYZ>(*cloud_filtered, *inliers, *cloud_circle3D); 
    Eigen::VectorXf coeff;
    ransac.getModelCoefficients(coeff);
    struct_ballparam ballparam;
    ballparam.x = coeff[0];
    ballparam.y = coeff[1];
    ballparam.z = coeff[2];
    ballparam.r = coeff[3];
    auto end = std::chrono::steady_clock::now();
    // 可视化
    if(is_printf == true){
        std::cout<<"圆心坐标："<<coeff[0]<<"  ,  "<<coeff[1]<<"  ,  "<<coeff[2]<<std::endl;
        std::cout<<"园半径: "<<coeff[3]<<std::endl;
        std::cout<<"inliers数量: "<<inliers->size()<<std::endl;
    }
    if(is_visible == true){
        
        Ransac_viewer->removeAllPointClouds();
        Ransac_viewer->removeAllShapes();
        Ransac_viewer->removeCoordinateSystem(); // 记得清除，不然会类加耗时
        Ransac_viewer->removeAllShapes();
        // 原始点云  
        Ransac_viewer->addPointCloud<pcl::PointXYZ>(cloud_filtered, "org cloud");
        Ransac_viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_COLOR, 1,1,1, "org cloud");
        Ransac_viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "org cloud");
        // 拟合的点云
        Ransac_viewer->addPointCloud<pcl::PointXYZ>(cloud_circle3D, "ransac cloud");
        Ransac_viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_COLOR, 1,0,0, "ransac cloud");
        Ransac_viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "ransac cloud");
        // 添加球体
        pcl::PointXYZ sphere_center(coeff[0], coeff[1], coeff[2]);
        Ransac_viewer->addSphere(sphere_center, coeff[3], 1, 0, 0, "sphere");
        // 显示更新后的视图
        Ransac_viewer->spinOnce(); // 更新视图
    }
    std::chrono::duration<double> elapsed_seconds = end-start;
    // std::cout<<"ransac time: "<<elapsed_seconds.count() * 1000<<"ms"<<std::endl;
    return ballparam;
}

//* 最小二乘拟合球
struct_ballparam PCLFuction::least_squares_ball(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, bool is_visible, bool is_printf){
    // 体素滤波
    auto start = std::chrono::steady_clock::now();
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered (new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> sor;
    pcl::PointCloud<pcl::PointXYZ>::ConstPtr cloudPtr = cloud;
    sor.setInputCloud (cloudPtr);
    sor.setLeafSize (5.0f, 5.0f, 5.0f);
    sor.filter (*cloud_filtered);

    // RANSAC去除地面
    // pcl::SampleConsensusModelSphere<pcl::PointXYZ>::Ptr
    //     model_s(new pcl::SampleConsensusModelSphere<pcl::PointXYZ>(cloud_filtered));
    // pcl::RandomSampleConsensus<pcl::PointXYZ> ransac(model_s);

    // // 设置分割对象
    // ransac.setDistanceThreshold(1); // 设置阈值
    // ransac.setMaxIterations(1000); // 设置最大迭代次数
    // ransac.computeModel(); // 执行分割

    // // 输出结果
    // pcl::IndicesPtr inliers(new std::vector<int>);  
    // ransac.getInliers(*inliers);
    // // 从点云中移除内点
    // pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_out(new pcl::PointCloud<pcl::PointXYZ>);
    // pcl::copyPointCloud<pcl::PointXYZ>(*cloud_filtered, *inliers, *cloud_out);

    // 最小二乘
	int N = cloud_filtered->points.size();
    cout<<"N:  "<<N<<endl;
	// 构建球面线性方程组
	Eigen::MatrixXf A(N, 4);
	Eigen::VectorXf b(N);

	for (int i = 0; i < N; i++)
	{
		A.row(i).head<3>() = cloud_filtered->points[i].getVector3fMap(); //存储点的坐标
		A(i, 3) = -1;
		b(i) = cloud_filtered->points[i].getVector3fMap().squaredNorm(); //点的向量的平方范数
	}
	// 正交矩阵分解求最小二乘解
	Eigen::Vector4f x = A.colPivHouseholderQr().solve(b);
    struct_ballparam ballparam;
    ballparam.x = x[0] / 2.0;
    ballparam.y = x[1] / 2.0;
    ballparam.z = x[2] / 2.0;
    ballparam.r = sqrt(x.head<3>().squaredNorm() / 4.0 - x[3]);
    
    // 打印
    if(is_printf){
        cout << "拟合误差: " << (A * x - b).norm() / b.norm() << endl;
        cout << "球心坐标：" << x.head<3>().transpose() / 2 << endl;
        cout << "球半径：" << ballparam.r << endl;
    }

    // 可视化点云及拟合结果
    if(is_visible)
    {
        // 可视化点云
        
        least_squares_viewer->removeAllPointClouds();
        least_squares_viewer->removeAllShapes();
        // least_squares_viewer->removeCoordinateSystem(); // 记得清除，不然会类加耗时
        // least_squares_viewer->addPointCloud<pcl::PointXYZ>(cloud_out, "sphere");
        // least_squares_viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 3, "sphere");
        // least_squares_viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_COLOR, 1, 0, 0, "sphere");

        // 可视化被滤掉的点云
        least_squares_viewer->addPointCloud<pcl::PointXYZ>(cloud_filtered, "filtered");
        least_squares_viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 3, "filtered");
        least_squares_viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_COLOR, 0, 0, 1, "filtered");

        least_squares_viewer->setWindowName("最小二乘法拟合球");
        // least_squares_viewer->addCoordinateSystem(1.0);
        least_squares_viewer->initCameraParameters();
        
        // 可视化拟合结果
        pcl::PointXYZ o;
        o.x = ballparam.x;
        o.y = ballparam.y;
        o.z = ballparam.z;
        least_squares_viewer->addSphere(o, ballparam.r, "FitSphere");
        least_squares_viewer->spinOnce();
    }
    auto end = std::chrono::steady_clock::now();
    std::chrono::duration<double> elapsed_seconds = end-start;
    std::cout<<"least_squares time: "<<elapsed_seconds.count() * 1000<<"ms"<<std::endl;
    return ballparam;
}

struct_ballparam PCLFuction::sac_ransac_ball(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, bool is_visible, bool is_printf, float ransac_tre, int MaxIterations, int meanK){
    auto start = std::chrono::steady_clock::now();
    pcl::PointCloud<pcl::PointXYZ>::ConstPtr cloudPtr = cloud;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
    sor.setInputCloud(cloudPtr);
    sor.setMeanK(meanK); // 设置在进行统计时考虑查询点临近点数
    sor.setStddevMulThresh(1.0);
    sor.filter(*cloud_filtered); // 离群点过滤
    // 创建模型
    pcl::SACSegmentation<pcl::PointXYZ> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_SPHERE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setMaxIterations(MaxIterations); // RANSAC的最大迭代次数
    seg.setDistanceThreshold(ransac_tre); // ransac的距离阈值
    seg.setInputCloud(cloud_filtered);
    // 分割
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    seg.segment(*inliers, *coefficients);
    // 提取
    struct_ballparam ballparam;
    ballparam.x = coefficients->values[0];
    ballparam.y = coefficients->values[1];
    ballparam.z = coefficients->values[2];
    ballparam.r = coefficients->values[3];
    // 打印
    if(is_printf){
        std::cout << "球心坐标：(" << ballparam.x << "," << ballparam.y << "," << ballparam.z << ")" << std::endl;
        std::cout << "球半径：" << ballparam.r << std::endl;
    }
    auto end = std::chrono::steady_clock::now();
    std::chrono::duration<double> elapsed_seconds = end-start;
    if(is_printf) std::cout<<"sac_ransac time: "<<elapsed_seconds.count() * 1000<<"ms"<<std::endl;
    return ballparam;
}
// 带约束的最小二乘法
struct_ballparam PCLFuction::con_leasts_ball(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, bool is_visible, bool is_printf){
    // 体素滤波
    auto start = std::chrono::steady_clock::now();
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered (new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> sor;
    pcl::PointCloud<pcl::PointXYZ>::ConstPtr cloudPtr = cloud;
    sor.setInputCloud (cloudPtr);
    sor.setLeafSize (5.0f, 5.0f, 5.0f);
    sor.filter (*cloud_filtered);
    // 打印滤波后的点云数
    int N_filtered = cloud_filtered->points.size();
    cout << "滤波后的点云数量：" << N_filtered << endl;
    // 创建Ax=b系数矩阵
    Eigen::MatrixXd A(N_filtered, 4);
    Eigen::VectorXd b(N_filtered);
    // 约束条件
    Eigen::VectorXd constraint(4);
    constraint << 0, 0, 1, 0;
    // 构建方程组
    for (int i = 0; i < N_filtered; i++)
    {
        A(i, 0) = 2 * (cloud_filtered->points[i].x - constraint[0]);
        A(i, 1) = 2 * (cloud_filtered->points[i].y - constraint[1]);
        A(i, 2) = 2 * (cloud_filtered->points[i].z - constraint[2]);
        A(i, 3) = -1;
        b(i) = pow(cloud_filtered->points[i].x, 2) 
                + pow(cloud_filtered->points[i].y, 2) 
                + pow(cloud_filtered->points[i].z, 2)
                - constraint[3];
    }
    // 最小二乘法求解
    Eigen::VectorXd x = A.fullPivHouseholderQr().solve(b);
    struct_ballparam ballparam;
    ballparam.x = x[0];
    ballparam.y = x[1];
    ballparam.z = x[2];
    ballparam.r = sqrt(x[0]*x[0] + x[1]*x[1] + x[2]*x[2] - x[3]);
    // 打印
    if(is_printf){
        cout << "拟合误差: " << (A * x - b).norm() / b.norm() << endl;
        cout << "球心坐标：" << x.head<3>().transpose() / 2 << endl;
        cout << "球半径：" << ballparam.r << endl;
    }
    auto end = std::chrono::steady_clock::now();
    std::chrono::duration<double> elapsed_seconds = end-start;
    std::cout<<"con_least time: "<<elapsed_seconds.count() * 1000<<"ms"<<std::endl;
    return ballparam;
}
// RANSAC+RANSAC拟合球
struct_ballparam PCLFuction::multi_ransac_ball(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, bool is_visible, bool is_printf){
    auto start = std::chrono::steady_clock::now();
    // 离群点滤波
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
    sor.setInputCloud(cloud);
    sor.setMeanK(30);
    sor.filter(*cloud_filtered);
    // RANSAC拟合
    std::vector<pcl::ModelCoefficients> all_coefficients;
    pcl::SACSegmentation<pcl::PointXYZ> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_SPHERE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setMaxIterations(1000);
    seg.setRadiusLimits(70, 100);
    seg.setDistanceThreshold(5);

    pcl::ExtractIndices<pcl::PointXYZ> extract;
    extract.setNegative(true);

    for (int i = 0; i < 2; i++){
        seg.setInputCloud(cloud_filtered);
        pcl::ModelCoefficients coefficients;
        pcl::PointIndices inliers;
        seg.segment(inliers, coefficients);
        all_coefficients.push_back(coefficients);
        // 去除内点
        /*
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_temp(new pcl::PointCloud<pcl::PointXYZ>);
        extract.setInputCloud(cloud_filtered);
        extract.setIndices(boost::make_shared<const pcl::PointIndices>(inliers));
        // boost::shared_ptr<const pcl::PointIndices> indices = boost::make_shared<const pcl::PointIndices>(inliers);
        // extract.setIndices(indices.get());
        extract.filter(*cloud_temp);
        cloud_filtered = cloud_temp;
        */
    }
    // 选取内点数多的拟合结果
    int max_inliers = 0;
    int max_index = 0;
    for (int i = 0; i < all_coefficients.size(); i++){
        if (all_coefficients[i].values.size() > max_inliers){
            max_inliers = all_coefficients[i].values.size();
            max_index = i;
        }
    }
    struct_ballparam ballparam;
    ballparam.x = all_coefficients[max_index].values[0];
    ballparam.y = all_coefficients[max_index].values[1];
    ballparam.z = all_coefficients[max_index].values[2];
    ballparam.r = all_coefficients[max_index].values[3];
    // 打印 
    if(is_printf){
        std::cout << "球心坐标：(" << ballparam.x << "," << ballparam.y << "," << ballparam.z << ")" << std::endl;
        std::cout << "球半径：" << ballparam.r << std::endl;
    }
    auto end = std::chrono::steady_clock::now();
    std::chrono::duration<double> elapsed_seconds = end-start;
    std::cout<<"multi_ransac time: "<<elapsed_seconds.count() * 1000<<"ms"<<std::endl;
    return ballparam;
}
//* 法向量约束的欧式聚类分割
// 变量
pcl::PointCloud<pcl::Normal>::Ptr normals_cluster(new pcl::PointCloud<pcl::Normal>);
pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> normalEstimation;
pcl::search::KdTree<pcl::PointXYZ>::Ptr tree_cluster(new pcl::search::KdTree<pcl::PointXYZ>);
pcl::KdTree<pcl::PointXYZ>::Ptr kdtree_cluster(new pcl::KdTreeFLANN<pcl::PointXYZ>());
pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_cluster(new pcl::PointCloud<pcl::PointXYZ>); //存储聚类后的点云
void PCLFuction::euclidean_cluster(pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud, bool is_visible , bool is_printf)
{
    // 计算法向量
    normalEstimation.setInputCloud(cloud);
    normalEstimation.setSearchMethod(tree_cluster);
    normalEstimation.setKSearch(10); // 领域点的搜索半径。计算法向量的领域点搜索半径
    normalEstimation.compute(*normals_cluster);
    // 新建一个kdtree用于欧式聚类
    kdtree_cluster->setInputCloud(cloud);
    // 基于法向量的欧式聚类
    std::vector<pcl::PointIndices> cluster_indices; // 存储聚类结果的向量，，每个元素都是一组聚类的点的索引
    const float tolerance = 15.0f; // 聚类时的容忍度， 两个点直接的最大距离
    const double eps_angle = 15.0 / 180.0 * M_PI; // 法向量之间的最大角度差 ！！ 判断是否属于一个聚类组
    const int min_cluster_size = 10; // 聚类的最小尺寸

    pcl::extractEuclideanClusters(*cloud, *normals_cluster, tolerance, kdtree_cluster, cluster_indices, eps_angle, min_cluster_size);
    if(is_printf == true) std::cout<<"cluster_indices.size(): "<<cluster_indices.size()<<std::endl;

    // 保留最大的聚类
    pcl::PointIndices max_cluster_indices;
    int max_cluster_size = 0;
    for(size_t i = 0; i < cluster_indices.size(); i++){
        if(cluster_indices[i].indices.size() > max_cluster_size){
            max_cluster_size = cluster_indices[i].indices.size();
            max_cluster_indices = cluster_indices[i];
        }
    }

    // 可视化聚类结果
    for(size_t j = 0; j < max_cluster_indices.indices.size(); j++){
        cloud_cluster->points.push_back(cloud->points[max_cluster_indices.indices[j]]);
    }
    
    cloud_cluster->width = cloud_cluster->points.size();
    cloud_cluster->height = 1;
    cloud_cluster->is_dense = true;
    // 将cloud的的点云替换为聚类后的点云
    cloud = cloud_cluster;
    
    if(is_visible == true){
        boost::shared_ptr<pcl::visualization::PCLVisualizer> viewer4(new pcl::visualization::PCLVisualizer("cluster cloud")); //创建一个可视化对象，并给它一个显示窗口的名字
        viewer4->addPointCloud<pcl::PointXYZ>(cloud_cluster, "cluster cloud"); //将点云添加到viewer中，并给出名字为“cloud”
        viewer4->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 1, "cluster cloud"); //设置点的大小
        // 显示x，y，z坐标轴，长度无限长
        viewer4->addCoordinateSystem(1000.0);
        viewer4->spinOnce(); //在一个窗口停留，知道下一个点云出现
    }
    
}


//* 基于曲率的点云筛选
// 参数
const float search_radius = 10.0f;
const float curvature_threshold = 1 / 400.0;
// 变量
pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> ne; // 法线估计变量
pcl::search::KdTree<pcl::PointXYZ>::Ptr normal_curvature(new pcl::search::KdTree<pcl::PointXYZ>());
pcl::PointCloud<pcl::Normal>::Ptr cloud_normals(new pcl::PointCloud<pcl::Normal>); // 法线估计结果
pcl::PointCloud<pcl::PointXYZ>::Ptr curvature_filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
void PCLFuction::curvature_cluster(pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud, bool is_visible, bool is_printf){
    ne.setInputCloud(cloud);
    ne.setSearchMethod(normal_curvature);
    ne.setRadiusSearch(search_radius); // 搜索半径
    ne.compute(*cloud_normals);
    // 根据曲率筛选点云
    for (int i = 0; i < cloud->points.size(); ++i) {
        if (cloud_normals->points[i].curvature > curvature_threshold) {
            curvature_filtered_cloud->points.push_back(cloud->points[i]);
        }
    }
    cloud = curvature_filtered_cloud;
}

// 计算两个框的IOU
float PCLFuction::calculate_iou(Object object_last, Object object_now){
    float iou = 0.0;
    float x1 = object_last.rect.x;
    float y1 = object_last.rect.y;
    float w1 = object_last.rect.width;
    float h1 = object_last.rect.height;
    float x2 = object_now.rect.x;
    float y2 = object_now.rect.y;
    float w2 = object_now.rect.width;
    float h2 = object_now.rect.height;
    float area1 = w1 * h1;
    float area2 = w2 * h2;
    float x_overlap = std::max(0.0f, std::min(x1 + w1, x2 + w2) - std::max(x1, x2));
    float y_overlap = std::max(0.0f, std::min(y1 + h1, y2 + h2) - std::max(y1, y2));
    float area_overlap = x_overlap * y_overlap;
    iou = area_overlap / (area1 + area2 - area_overlap);
    // if(is_printf == true) std::cout << "iou: " << iou << std::endl;
    return iou;
}
// 可视化点云与拟合出的球
void PCLFuction::visual_ball(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, struct_ballparam ball, bool is_visible){
    if(is_visible == true){
        boost::shared_ptr<pcl::visualization::PCLVisualizer> viewer(new pcl::visualization::PCLVisualizer("ball cloud")); //创建一个可视化对象，并给它一个显示窗口的名字
        viewer->addPointCloud<pcl::PointXYZ>(cloud, "ball cloud"); //将点云添加到viewer中，并给出名字为“cloud”
        viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 1, "ball cloud"); //设置点的大小
        // 显示x，y，z坐标轴，长度无限长
        viewer->addCoordinateSystem(1000.0);
        // 添加球体
        pcl::PointXYZ o;
        o.x = ball.x;
        o.y = ball.y;
        o.z = ball.z;
        viewer->addSphere(o, ball.r, "FitSphere");
        viewer->spinOnce(1); //在一个窗口停留，知道下一个点云出现
    }
}
// 计算圆内点的平均深度
float PCLFuction::calculate_depth(cv::Mat depth, int x, int y, int r){
    uint16_t depth_sum = 0;
    int count = 0;
    for(int i = x - r; i < x + r; i++){
        for(int j = y - r; j < y + r; j++){
            // if(i >= 0 && i < depth.rows && j >= 0 && j < depth.cols){
            //     depth_sum += depth.at<uint16_t>(j, i);;
            //     count++;
            // }
            depth_sum += depth.at<uint16_t>(j, i);;
            count++;
        }
    }
    if (count == 0) return 0.0;
    return static_cast<float>(depth_sum) / count;
}








#ifndef BYTE_TRACKER_H
#define BYTE_TRACKER_H

#include "Track/STrack.h"
#include "Openvino/yolo_openvino.hpp"


class BYTETracker
{
public:
	//
	BYTETracker(int frame_rate = 30, int track_buffer = 30);
	~BYTETracker();

	 std::vector<STrack> update(const  std::vector<detect_result>& objects);
    cv::Scalar get_color(int idx);

private:
	//合并两个轨迹序列
	std::vector<STrack*> joint_stracks( std::vector<STrack*> &tlista,  std::vector<STrack> &tlistb);
	std::vector<STrack> joint_stracks( std::vector<STrack> &tlista,  std::vector<STrack> &tlistb);
	// 从tlista中移除所有在tlistb中出现的元素。
	std::vector<STrack> sub_stracks( std::vector<STrack> &tlista,  std::vector<STrack> &tlistb);
	// 删除重复的轨迹，根据轨迹的时长保留相同轨迹中较长的那个轨迹。结果保存在resa和resb中。
	void remove_duplicate_stracks( std::vector<STrack> &resa,  std::vector<STrack> &resb,  std::vector<STrack> &stracksa,  std::vector<STrack> &stracksb);
	// 线性分配。cost_matrix是一个二维矩阵，表示两个轨迹之间的距离。thresh是阈值，当距离小于阈值时，认为两个轨迹是匹配的。
	void linear_assignment( std::vector< std::vector<float> > &cost_matrix, int cost_matrix_size, int cost_matrix_size_size, float thresh,
		 std::vector< std::vector<int> > &matches,  std::vector<int> &unmatched_a,  std::vector<int> &unmatched_b);
	// 计算两个跟踪目标的IOU距离,成本矩阵的每个元素是两个跟踪目标的1-IOU距离
	std::vector< std::vector<float> > iou_distance( std::vector<STrack*> &atracks,  std::vector<STrack> &btracks, int &dist_size, int &dist_size_size);
	std::vector< std::vector<float> > iou_distance( std::vector<STrack> &atracks,  std::vector<STrack> &btracks);
	std::vector< std::vector<float> > ious( std::vector< std::vector<float> > &atlbrs,  std::vector< std::vector<float> > &btlbrs);
	// 线性分配的核心算法
	double lapjv(const  std::vector< std::vector<float> > &cost,  std::vector<int> &rowsol,  std::vector<int> &colsol, 
		bool extend_cost = false, float cost_limit = LONG_MAX, bool return_cost = true);

private:

	float track_thresh; // 矩形框分类的阈值
	float high_thresh; // 没有匹配上但第一次出现的矩形框，可以将其作为一条新的轨迹的阈值。应大于等于track_thresh
	float match_thresh; // 线性分配的阈值
	int frame_id; // 当前帧数。即update的次数。
	int max_time_lost; // 最大丢失队列的长度

	// 用于存储当前帧的所有轨迹
	std::vector<STrack> tracked_stracks;
	std::vector<STrack> lost_stracks;
	std::vector<STrack> removed_stracks;
	// 卡尔曼滤波器
	byte_kalman::ByteKalmanFilter kalman_filter;
};

#endif // BYTE_TRACKER_H
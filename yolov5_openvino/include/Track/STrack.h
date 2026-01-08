#ifndef STRACK_H
#define STRACK_H

#include <opencv2/opencv.hpp>
#include "BytekalmanFilter.h"

// 轨迹状态
enum TrackState 
{   New = 0, 
    Tracked, 
    Lost, 
    Removed 
};

// 轨迹类
// tlwh:top_left width height
// tlbr:top_left bottom_right
class STrack 
{
    public:
	    STrack( std::vector<float> tlwh_, float score); // 当前矩形框位置和置信度
        ~STrack();

        // 用卡尔曼滤波预测轨迹下一时刻的状态
        void static multi_predict( std::vector<STrack*> &stracks, byte_kalman::ByteKalmanFilter &kalman_filter);
        // 矩形框位置的变换表达
        std::vector<float> static tlbr_to_tlwh( std::vector<float> &tlbr);
        // 将矩形框的tlwh形式转换成中心点坐标、宽高比、高度的形式
        std::vector<float> tlwh_to_xyah( std::vector<float> tlwh_tmp);
        std::vector<float> to_xyah();
        // 更改状态
        void mark_lost();
	    void mark_removed();
        // 对不同的轨迹分配id
        int next_id();
        // 返回最新一帧的轨迹id
	    int end_frame(); 
        // 激活轨迹
        void activate(byte_kalman::ByteKalmanFilter &kalman_filter, int frame_id);
        // 重新激活轨迹
        void re_activate(STrack &new_track, int frame_id, bool new_id = false);
        // 更新轨迹
        void update(STrack &new_track, int frame_id);
        // 
        void static_tlwh();
	    void static_tlbr();
        
        bool is_activated; 
        int track_id;
	    int state;
        std::vector<float> _tlwh;
        std::vector<float> tlwh;
        std::vector<float> tlbr;
        int frame_id;
        int tracklet_len;
        int start_frame;
        int lost_times;//丢失帧数。当再次找到时置为0，没有找到时累加，大于一个值remove

        KAL_MEAN mean;
        KAL_COVA covariance;
        float score;

        int entrance_count; // 在入口处被检测到的次数

    private:
        byte_kalman::ByteKalmanFilter kalman_filter;
};



#endif // STRACK_H
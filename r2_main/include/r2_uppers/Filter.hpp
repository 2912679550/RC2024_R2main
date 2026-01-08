#ifndef FILTER_HPP
#define FILTER_HPP
#define    SAMP_RATE       1000.0f   				//采样频率
#define    CUTOFF_RATE     30.0f  					//截止频率
// #define    PI              3.14159265359f

/************************************滤波器结构体************************************/
/************************************Single-Pole Filter************************************/

class SinglePoleFilter{
	public:
		SinglePoleFilter();
		SinglePoleFilter(float SampRate, float CutoffRate);
		~SinglePoleFilter();
		void Single_Pole_Init(float SampRate, float CutoffRate);
		float Single_Pole_Filter(float Input);
	private:
		float SampRate;
		float CutoffRate;
		float Alpha;
		float FilterOutput;
};


/************************************Kalman Filter*************************************/
class KalmanFilter{
	public:
		KalmanFilter();
		KalmanFilter(float Q, float R);
		~KalmanFilter();
		void Kalman_Init(float Q, float R);
		float Kalman_Filter(float Input);
	private:
		float Q;      						//过程噪声最小协方差，反应系统模型建立误差
		float R;     						//测量噪声最小协方差
		float LastX,MidX,NowX;  			//上次的最优值，本次先验估计值，本次最优值
		float LastP,MidP,NowP;  			//上次的误差协方差，本次先验误差协方差，本次误差协方差
		float Kg;            				//卡尔曼增益
		float A;             				//x(n)=Ax(n-1)+Bu(n-1)+w(n-1)  	
											//A为系统转移矩阵，w(n)为过程噪声
		float H;             				//z(n)=Hx(n)+v(n)
											//z(n)为采样实测值，x(n)为实际值，H为观测转移矩阵，v(n)为测量噪声
};
#endif
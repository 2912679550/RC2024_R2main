#include "r2_uppers/Filter.hpp"
#include "public_function/public.hpp"

/************************************Single-Pole Filter*************************************/

SinglePoleFilter::SinglePoleFilter(){	
	SampRate = SAMP_RATE;
	CutoffRate = CUTOFF_RATE;
	Alpha = (1.0/SAMP_RATE)/(1.0/SAMP_RATE+1.0/2.0/PI/CUTOFF_RATE);
	FilterOutput = 0;
}

SinglePoleFilter::SinglePoleFilter(float SampRate, float CutoffRate){
	this->SampRate = SampRate;
	this->CutoffRate = CutoffRate;
	Alpha = (1.0/SampRate)/(1.0/SampRate+1.0/2.0/PI/CutoffRate);
	FilterOutput = 0;
}

SinglePoleFilter::~SinglePoleFilter(){
}

void SinglePoleFilter::Single_Pole_Init(float SampRate, float CutoffRate){
	this->SampRate = SampRate;
	this->CutoffRate = CutoffRate;
	Alpha = (1.0/SampRate)/(1.0/SampRate+1.0/2.0/PI/CutoffRate);
	FilterOutput = 0;
}

float SinglePoleFilter::Single_Pole_Filter(float Input){
	FilterOutput = (1 - Alpha) * FilterOutput + Alpha * Input;
	return FilterOutput;
}



/************************************Kalman Filter*************************************/
KalmanFilter::KalmanFilter(){
	Q = 0.001;
	R = 0.05;
	Kalman_Init(Q,R);
}

KalmanFilter::KalmanFilter(float Q, float R){
	Kalman_Init(Q,R);
}

KalmanFilter::~KalmanFilter(){
}

void KalmanFilter::Kalman_Init(float Q, float R){
	this->Q = Q;
	this->R = R;
	LastX = 0;MidX = 0;NowX = 0;
	LastP = 1.0f;MidP = 0;NowP = 0;
	Kg = 0;
	A = 1;
	H = 1;
}

float KalmanFilter::Kalman_Filter(float Input){
	/* 预测 */
	MidX = A * LastX;		//由上次最优值预测下次的x[n]，先验估计
	MidP = LastP + Q;		//由上次最小均方差预测下次均方差，先验估计

	/* 校正 */
	Kg = MidP / (MidP + R);
	NowX = MidX + Kg * (Input - H * MidX);
	NowP = (1.0f - Kg) * MidP;
	LastX = NowX;
	LastP = NowP;
	return NowX;
}
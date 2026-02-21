/*
 * UKFilter.h
 *
 *  Created on: Jan 31, 2026
 *      Author: sa
 */

#pragma once

#include "Common/Math/Eigen/Eigen/Eigen"
#include "Common/Math/Quaternion.h"

class UKFilter{
public:
	static constexpr int32_t N = 15;	//based on P dimension.
	//For X
	//0: posX
	//1: poxY
	//2: poxZ
	//3: velX
	//4: velY
	//5: velZ
	//6: qAttW
	//7: qAttX
	//8: qAttY
	//9: qAttZ
	//10: rateBiasX
	//11:rateBiasY
	//12:rateBiasZ
	//13:magBiasX
	//14:magBiasY
	//15:magBiasZ

	//For P
	//0: posX
	//1: poxY
	//2: poxZ
	//3: velX
	//4: velY
	//5: velZ
	//6: qAttX
	//7: qAttY
	//8: qAttZ
	//9: rateBiasX
	//10:rateBiasY
	//11:rateBiasZ
	//12:magBiasX
	//13:magBiasY
	//14:magBiasZ

	static constexpr int32_t ZN = 9;
	//0: posX
	//1: posY
	//2: posZ
	//3: velX
	//4: velY
	//5: velZ
	//6: magX
	//7: magY
	//8: magZ
	static constexpr int32_t WN = 12;
	//0: aclX
	//1: aclY
	//2: aclZ
	//3: rateX
	//4: rateY
	//5: rateZ
	//6: rateBiasX
	//7: rateBiasY
	//8: rateBiasZ
	//9: magBiasX
	//10: magBiasY
	//11: magBiasZ

private:
	static constexpr float ALPHA = 0.3;
	static constexpr float BETA = 2.0;
	static constexpr float KAPPA = 1.0;
	static constexpr float LAMBDA = ALPHA*ALPHA * (N + KAPPA) - N;
	static constexpr float S_TIMESTEP = 0.01;

	//Initial sigma
	static constexpr float INITIAL_POS_SIGMA = 0.0;
	static constexpr float INITIAL_VEL_SIGMA = 0.0;
	static constexpr float INITIAL_ATT_SIGMA = 0.2;
	static constexpr float INITIAL_RATEBIAS_SIGMA = 0.002;
	static constexpr float INITIAL_MAGBIAS_SIGMA = 0.2;

	//Observation sigma
	static constexpr float M_POS_OBS_SIGMA = 0.1;
	static constexpr float MPS_VEL_OBS_SIGMA = 0.1;
	static constexpr float MAG_OBS_SIGMA = 0.01;

	//Process sigma
	static constexpr float MPSPS_ACL_SIGMA = 0.008;		//from noise density 0.8 mm/s^2/sqrt(Hz), 100Hz
	static constexpr float RPS_RATE_SIGMA = 0.0001;		//from noise density 0.0006 deg/s/sqrt(Hz), 100Hz
	static constexpr float RPS_RATE_BIAS_SIGMA = 2.5e-6;	//from Bias instability 0.5deg/h
	static constexpr float MAG_BIAS_SIGMA = 0.5e-6;	//1/1000 of sigma

	static constexpr float MPSPS_GRAVITY = 9.8;
	static constexpr float RAD_MAG_DIP_ANGLE = atan2(0.12,0.068);
	Quaternion<float> magRefE;

	Eigen::Vector<float,1+2*N> wc;
	Eigen::Vector<float,1+2*N> wm;
	Eigen::Matrix<float,1+2*N,N+1> sigmas;

	Eigen::Vector<float,N+1> x;	//attitude w bun ooi
	Eigen::Matrix<float,N,N> p;
	Eigen::Matrix<float,WN,WN> q;
	Eigen::Matrix<float,N,WN> g;
	Eigen::Matrix<float,ZN,ZN> r;

	Eigen::Vector<float,N+1> fx(Eigen::Vector<float,N+1> x,float mpspsAcl[3], float rpsRate[3]);
	Eigen::Vector<float,ZN> hx(Eigen::Vector<float,N+1> x);
	Eigen::Vector<float,N+1> addX(Eigen::Vector<float,N+1> x, Eigen::Vector<float,N> u);
	Eigen::Vector<float,N> calcDeltaX(Eigen::Vector<float,N+1> sigmaX,Eigen::Vector<float,N+1> xAverage);
	void calcSigmaPoints();
public:
	UKFilter();
	void reset(float mPos[3], float mpsVel[3], Quaternion<float> qAttitude);
	void predict(float mpspsAcl[3], float rpsRate[3]);
	void predict_fx(float mpspsAcl[3], float rpsRate[3]);
	void update(float mPos[3], float mpsVel[3], float mag[3]);
	Eigen::Vector<float,N+1> getState();
	Eigen::Vector<float,ZN> getHx();

	void getMPos(float mPos[3]);
	void getMpsVel(float mpsVel[3]);
	Quaternion<float> getQAttitude();
	void getRpsRateBias(float rateRpsBias[3]);
	void getMagBias(float magBias[3]);
};

/*
 * EKFilter.h
 *
 *  Created on: 2025/06/15
 *      Author: sa
 */

#pragma once

#include "Common/Math/Eigen/Eigen/Eigen"
#include "Common/Math/Quaternion.h"

class EKFilter{
private:
	static constexpr float S_TIMESTEP = 1/737.5;
	static constexpr float MPS2_ACL_ERROR = 0.1;
	static constexpr float RPS_RATE_ERROR = 0.001;
	static constexpr float M_POS_OBS_ERROR = 5.0;
	static constexpr float MPS_VEL_OBS_ERROR = 0.2;
	static constexpr float MAG_OBS_ERROR = 3.0;
	static constexpr float M_INITIAL_POS_ERROR = 0;
	static constexpr float MPS_INITIAL_VEL_ERROR = 0;
	static constexpr float RAD_INITIAL_ATT_ERROR = 5 * M_PI / 180;
	static constexpr float RPS_INITIAL_RATE_BIAS = 0.01;
	static constexpr float RPSPS_RATE_BIAS_RANDOMWALK = 0.0001;
//	static constexpr float RPSPS_RATE_BIAS_RANDOMWALK = 0.1;
	static constexpr float MPS2_GRAVITY = 9.8;
	Eigen::Vector<float,13> x;
	Eigen::Matrix<float,12,12> p;
	Eigen::Matrix<float,12,12> f;
	Eigen::Matrix<float,9,12> h;
	Eigen::Matrix<float,12,9> g;
	Eigen::Matrix<float,9,9> q;
	Eigen::Matrix<float,9,9> r;
	Eigen::Matrix<float,12,12> eye;
	Eigen::Matrix<float,3,3> magBJacobian;
	Quaternion<float> magRefE;

public:
	static constexpr float MAG_ABS = 0.140;
	static constexpr float RAD_MAG_DIP_ANGLE = atan2f(0.12,0.068);

	EKFilter();
	~EKFilter();
	void predict(float mps2Acl[3],float rpsRate[3],int32_t count);
	void update(float mPos[3], float mpsVel[3], float mag[3]);
	void reset(float mPos[3], float mpsVel[3], Quaternion<float> qAttitude);
	void reset();

	void getMPos(float mPos[3]);
	void getMpsVel(float mpsVel[3]);
	void getRateBias(float rpsRateBias[3]);
	Quaternion<float> getAttitude();
};


//============================================================================
// Name        : EKFilter.cpp
// Author      :
// Version     :
// Copyright   : Your copyright notice
// Description : Hello World in C++, Ansi-style
//============================================================================

#include <iostream>
#include "Common/Math/Quaternion.h"
#include "Common/Math/Eigen/Eigen/Eigen"
#include "Common/Math/Eigen/Eigen/LU"
#include "EKFilter.h"

EKFilter::EKFilter(){
	x = Eigen::Vector<float,13>();
	p = Eigen::Matrix<float,12,12>();
	f = Eigen::Matrix<float,12,12>();
	h = Eigen::Matrix<float,9,12>();
	g = Eigen::Matrix<float,12,9>();
	q = Eigen::Matrix<float,9,9>();
	r = Eigen::Matrix<float,9,9>();
	eye = Eigen::Matrix<float,12,12>();
	magBJacobian = Eigen::Matrix<float,3,3>();

	x.setZero();
	p.setZero();
	f.setZero();
	h.setZero();
	g.setZero();
	q.setZero();
	r.setZero();
	eye.setZero();
	magBJacobian.setZero();

	for(int i=0;i<12;i++){
		f(i,i) = 1.0;
	}
	for(int i=0;i<3;i++){	//vel -> pos
		f(i,3+i) = S_TIMESTEP;
	}
	for(int i=0;i<3;i++){
		f(i+6,i+9) =-S_TIMESTEP;
	}

	for(int i=0;i<6;i++){
		h(i,i)= 1.0;
	}

	//rate -> attitude
	g(6,3) = S_TIMESTEP;
	g(7,4) = S_TIMESTEP;
	g(8,5) = S_TIMESTEP;
	//bias stability
	g(9,6) = S_TIMESTEP;
	g(10,7) = S_TIMESTEP;
	g(11,8) = S_TIMESTEP;

	for(int i=0;i<3;i++){
		q(i,i) = MPS2_ACL_ERROR * MPS2_ACL_ERROR;
		q(i+3,i+3) = RPS_RATE_ERROR * RPS_RATE_ERROR;
		q(i+6,i+6) = RPSPS_RATE_BIAS_RANDOMWALK * RPSPS_RATE_BIAS_RANDOMWALK;
	}

	for(int i=0;i<3;i++){
		r(i,i) = M_POS_OBS_ERROR * M_POS_OBS_ERROR;
		r(i+3,i+3) = MPS_VEL_OBS_ERROR * MPS_VEL_OBS_ERROR;
		r(i+6,i+6) = MAG_OBS_ERROR * MAG_OBS_ERROR;
	}

	for(int i=0;i<12;i++){
		eye(i,i) = 1;
	}

	magRefE = Quaternion<float>(0,cosf(RAD_MAG_DIP_ANGLE),0,sinf(RAD_MAG_DIP_ANGLE));
}

EKFilter::~EKFilter(){

}

void EKFilter::predict(float mps2Acl[3],float rpsRate[3],int32_t count){
	Quaternion<float> qAtt = Quaternion<float>(x(6),x(7),x(8),x(9));
	Eigen::Matrix<float,3,3> mBtoE = qAtt.toRotationMatix();

	///////////////////////////////////
	// Time update f
	///////////////////////////////////
	Eigen::Matrix<float,3,3>aclBJacobian;
	aclBJacobian(0,0) = 0;
	aclBJacobian(0,1) = mps2Acl[2];
	aclBJacobian(0,2) =-mps2Acl[1];
	aclBJacobian(1,0) =-mps2Acl[2];
	aclBJacobian(1,1) = 0;
	aclBJacobian(1,2) = mps2Acl[0];
	aclBJacobian(2,0) = mps2Acl[1];
	aclBJacobian(2,1) =-mps2Acl[0];
	aclBJacobian(2,2) = 0;

	Eigen::Matrix<float,3,3>aclEJacobian = mBtoE * aclBJacobian;
	for(int i=0;i<3;i++){
		for(int j=0;j<3;j++){
			f(0+i,6+j) = 0.5 * S_TIMESTEP * S_TIMESTEP * aclEJacobian(i,j);
			f(0+i,9+j) =-0.5 * S_TIMESTEP * S_TIMESTEP * S_TIMESTEP * aclEJacobian(i,j);
			f(3+i,6+j) = S_TIMESTEP * aclEJacobian(i,j);
			f(3+i,9+j) =-S_TIMESTEP *S_TIMESTEP * aclEJacobian(i,j);
		}
	}


	///////////////////////////////////
	// Setup g
	///////////////////////////////////
	for(int i=0;i<3;i++){
		for(int j=0;j<3;j++){
			g(i,j) = 0.5 * S_TIMESTEP * S_TIMESTEP * mBtoE(i,j);
			g(3+i,j) = S_TIMESTEP * mBtoE(i,j);
		}
	}

	///////////////////////////////////
	// Time update x
	///////////////////////////////////
	Quaternion<float> bAcl = Quaternion<float>(0,mps2Acl[0],mps2Acl[1],mps2Acl[2]);
	Quaternion<float> eAcl = qAtt.rotate(bAcl);

	Quaternion<float> bRate = Quaternion<float>(0,rpsRate[0]-x(10),rpsRate[1]-x(11),rpsRate[2]-x(12));
	qAtt = qAtt +  0.5 * S_TIMESTEP * qAtt * bRate;
	qAtt.normalize();

	x(0) = x(0) + S_TIMESTEP * x(3) + 0.5 * S_TIMESTEP * S_TIMESTEP * eAcl.x;
	x(1) = x(1) + S_TIMESTEP * x(4) + 0.5 * S_TIMESTEP * S_TIMESTEP * eAcl.y;
	x(2) = x(2) + S_TIMESTEP * x(5) + 0.5 * S_TIMESTEP * S_TIMESTEP * (eAcl.z + MPS2_GRAVITY);
	x(3) = x(3) + S_TIMESTEP * eAcl.x;
	x(4) = x(4) + S_TIMESTEP * eAcl.y;
	x(5) = x(5) + S_TIMESTEP * (eAcl.z + MPS2_GRAVITY);
	x(6) = qAtt.w;
	x(7) = qAtt.x;
	x(8) = qAtt.y;
	x(9) = qAtt.z;
	x(10) = 0;
	x(11) = 0;
	x(12) = 0;
//	x(10) = x(10)*0.999;
//	x(11) = x(11)*0.999;
//	x(12) = x(12)*0.999;

//	if(count%20 == 0){
//		printf("(%.3f, %.3f, %.3f), (%.3f, %.3f, %.3f)\n",eAcl.x, eAcl.y, eAcl.z,mps2Acl[0],mps2Acl[1],mps2Acl[2]);
//	}

	p = f * p * f.transpose() + g * q * g.transpose();
}

void EKFilter::update(float mPos[3], float mpsVel[3], float mag[3]){
	Eigen::Vector<float,9> z;

	Quaternion<float> qMag = Quaternion<float>(0,mag[0],mag[1],mag[2]);

	for(int i=0;i<3;i++){
		mag[i] /= qMag.norm();
		z(i) = mPos[i];
		z(i+3) = mpsVel[i];
		z(i+6) = mag[i];
	}

	Quaternion<float> qAtt = getAttitude();
	const Quaternion<float> qRefMag = Quaternion<float>(0,cosf(RAD_MAG_DIP_ANGLE),0,sinf(RAD_MAG_DIP_ANGLE));
	Quaternion<float> estMag = qAtt.con().rotate(qRefMag).normalized();

	Eigen::Vector<float,9> e;
	for(int i=0;i<6;i++){
		e(i) = z(i) - x(i);
	}
	e(6) = z(6) - estMag.x;
	e(7) = z(7) - estMag.y;
	e(8) = z(8) - estMag.z;


	Quaternion<float> magRefB = qAtt.con().rotate(magRefE);
	magBJacobian(0,1) = magRefB.z;
	magBJacobian(0,2) =-magRefB.y;
	magBJacobian(1,0) =-magRefB.z;
	magBJacobian(1,2) = magRefB.x;
	magBJacobian(2,0) = magRefB.y;
	magBJacobian(2,1) =-magRefB.x;

	for(int i=0;i<3;i++){
		for(int j=0;j<3;j++){
			h(6+i,6+j) =-magBJacobian(i,j);
		}
	}

	Eigen::Matrix<float,9,9> s = r + h * p * h.transpose();

	Eigen::Matrix<float,12,9> k = p*h.transpose()*s.inverse();

	Eigen::Vector<float,12> ke = k*e;

	for(int i=0;i<6;i++){
		x(i) = x(i) + ke(i);
	}

	Quaternion<float> deltaAtt = Quaternion<float>(0,ke(6),ke(7),ke(8));
	Quaternion<float> newAtt = (qAtt + 0.5 * qAtt * deltaAtt).normalized();

	x(6) = newAtt.w;
	x(7) = newAtt.x;
	x(8) = newAtt.y;
	x(9) = newAtt.z;

	for(int i=0;i<3;i++){
		x(10+i) = x(10+i) + ke(9+i);
	}

	p = (eye - k*h)*p;
}

void EKFilter::reset(float mPos[3], float mpsVel[3], Quaternion<float> qAttitude){
	x.setZero();
	x(0) = mPos[0];		//posX
	x(1) = mPos[1];		//posY
	x(2) = mPos[2];		//posZ
	x(3) = mpsVel[0];		//velX
	x(4) = mpsVel[1];		//velY
	x(5) = mpsVel[2];		//velZ
	x(6) = qAttitude.w;		//qw
	x(7) = qAttitude.x;		//qx
	x(8) = qAttitude.y;		//qy
	x(9) = qAttitude.z;		//qz


	p.setZero();	//initial attitude, position, velocity are oracle.
	p(0,0) = powf(M_INITIAL_POS_ERROR,2);
	p(1,1) = powf(M_INITIAL_POS_ERROR,2);
	p(2,2) = powf(M_INITIAL_POS_ERROR,2);
	p(3,3) = powf(MPS_INITIAL_VEL_ERROR,2);
	p(4,4) = powf(MPS_INITIAL_VEL_ERROR,2);
	p(5,5) = powf(MPS_INITIAL_VEL_ERROR,2);
	p(6,6) = powf(RAD_INITIAL_ATT_ERROR,2);
	p(7,7) = powf(RAD_INITIAL_ATT_ERROR,2);
	p(8,8) = powf(RAD_INITIAL_ATT_ERROR,2);
	p(9,9) = powf(RPS_INITIAL_RATE_BIAS,2);
	p(10,10) = powf(RPS_INITIAL_RATE_BIAS,2);
	p(11,11) = powf(RPS_INITIAL_RATE_BIAS,2);
}

void EKFilter::reset(){
	float mPos[3];
	float mpsVel[3];
	for(int i=0;i<3;i++){
		mPos[i] = 0;
		mpsVel[i] = 0;
	}
	Quaternion<float> att = Quaternion<float>(1,0,0,0);
	reset(mPos,mpsVel,att);
}

void EKFilter::getMPos(float mPos[3]){
	mPos[0] = x(0);
	mPos[1] = x(1);
	mPos[2] = x(2);
}

void EKFilter::getMpsVel(float mpsVel[3]){
	mpsVel[0] = x(3);
	mpsVel[1] = x(4);
	mpsVel[2] = x(5);
}

Quaternion<float> EKFilter::getAttitude(){
	return Quaternion<float>(x(6),x(7),x(8),x(9));
}

void EKFilter::getRateBias(float rpsRateBias[3]){
	rpsRateBias[0] = x(10);
	rpsRateBias[1] = x(11);
	rpsRateBias[2] = x(12);
}

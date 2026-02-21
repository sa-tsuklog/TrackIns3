/*
 * UKFilter.cpp
 *
 *  Created on: Jan 31, 2026
 *      Author: sa
 */

#include "UKFilter.h"
#include "Common/Math/Eigen/Eigen/Dense"
#include "Common/Math/Eigen/Eigen/Core"
#include "Common/Math/Eigen/Eigen/LU"
#include <iostream>

UKFilter::UKFilter(){
	wc = Eigen::Vector<float,1+2*N>();
	wm = Eigen::Vector<float,1+2*N>();
	sigmas = Eigen::Matrix<float,1+2*N,N+1>();

	wc(0) = LAMBDA / (N + LAMBDA) + 1-ALPHA*ALPHA + BETA;
	wm(0) = LAMBDA / (N + LAMBDA);
	for(int32_t i=1;i<2*N+1;i++){
		wc(i) = 1 / (2*(N + LAMBDA));
		wm(i) = 1 / (2*(N + LAMBDA));
	}

	x = Eigen::Vector<float,N+1>();
	p = Eigen::Matrix<float,N,N>();
	q = Eigen::Matrix<float,WN,WN>();
	g = Eigen::Matrix<float,N,WN>();
	r = Eigen::Matrix<float,ZN,ZN>();

	x.setZero();
	p.setZero();
	q.setZero();
	g.setZero();
	r.setZero();

	r(0,0) = M_POS_OBS_SIGMA * M_POS_OBS_SIGMA;
	r(1,1) = r(0,0);
	r(2,2) = r(0,0);
	r(3,3) = MPS_VEL_OBS_SIGMA * MPS_VEL_OBS_SIGMA;
	r(4,4) = r(3,3);
	r(5,5) = r(3,3);
	r(6,6) = MAG_OBS_SIGMA * MAG_OBS_SIGMA;
	r(7,7) = r(6,6);
	r(8,8) = r(6,6);

	for(int32_t i=0;i<3;i++){
		//discrete white noise
		q(i,i) = MPSPS_ACL_SIGMA * MPSPS_ACL_SIGMA;
		q(i+3,i+3) = RPS_RATE_SIGMA * RPS_RATE_SIGMA;
		q(i+6,i+6) = RPS_RATE_BIAS_SIGMA * RPS_RATE_BIAS_SIGMA;
		q(i+9,i+9) = MAG_BIAS_SIGMA * MAG_BIAS_SIGMA;
	}

	//rate -> attitude
	g(6,3) = S_TIMESTEP;
	g(7,4) = S_TIMESTEP;
	g(8,5) = S_TIMESTEP;
	//rate bias stability
	g(9,6) = S_TIMESTEP;
	g(10,7) = S_TIMESTEP;
	g(11,8) = S_TIMESTEP;
	//mag bias stability
	g(12,9) = S_TIMESTEP;
	g(13,10) = S_TIMESTEP;
	g(14,11) = S_TIMESTEP;


	float tmpMPos[3] = {0,0,0};
	float tmpMpsVel[3] = {0,0,0};
	Quaternion<float> tmpQAttidue = Quaternion<float>(1,0,0,0);
	reset(tmpMPos,tmpMpsVel,tmpQAttidue);
}

void UKFilter::reset(float mPos[3], float mpsVel[3], Quaternion<float> qAttitude){
	x.setZero();
	x(0) = mPos[0];
	x(1) = mPos[1];
	x(2) = mPos[2];
	x(3) = mpsVel[0];
	x(4) = mpsVel[1];
	x(5) = mpsVel[2];
	x(6) = qAttitude.w;
	x(7) = qAttitude.x;
	x(8) = qAttitude.y;
	x(9) = qAttitude.z;
	//x(10)-x(15) = 0;

	p.setZero();
	p(0,0) = INITIAL_POS_SIGMA * INITIAL_POS_SIGMA;
	p(1,1) = p(0,0);
	p(2,2) = p(0,0);
	p(3,3) = INITIAL_VEL_SIGMA * INITIAL_VEL_SIGMA;
	p(4,4) = p(3,3);
	p(5,5) = p(3,3);
	p(6,6) = INITIAL_ATT_SIGMA * INITIAL_ATT_SIGMA;
	p(7,7) = p(6,6);
	p(8,8) = p(6,6);
	p(9,9) = INITIAL_RATEBIAS_SIGMA * INITIAL_RATEBIAS_SIGMA;
	p(10,10) = p(9,9);
	p(11,11) = p(9,9);
	p(12,12) = INITIAL_MAGBIAS_SIGMA * INITIAL_MAGBIAS_SIGMA;
	p(13,13) = p(12,12);
	p(14,14) = p(12,12);
}

Eigen::Vector<float,UKFilter::N+1> UKFilter::addX(Eigen::Vector<float,N+1> x, Eigen::Vector<float,N> u){
	Eigen::Vector<float,N+1> newX = Eigen::Vector<float,N+1>();
	for(int32_t i=0;i<6;i++){
		newX(i) = x(i) + u(i);
	}
	for(int32_t i=10;i<N+1;i++){
		newX(i) = x(i) + u(i-1);
	}

	Quaternion<float> qAtt = Quaternion<float>(x(6),x(7),x(8),x(9));
	Quaternion<float> deltaW = Quaternion<float>(0,u(6),u(7),u(8));

	qAtt = qAtt + 0.5 * qAtt*deltaW;

	newX(6) = qAtt.w;
	newX(7) = qAtt.x;
	newX(8) = qAtt.y;
	newX(9) = qAtt.z;

	return newX;
}

Eigen::Vector<float,UKFilter::N> UKFilter::calcDeltaX(Eigen::Vector<float,N+1> sigmaX,Eigen::Vector<float,N+1> xAverage){
	Eigen::Vector<float,N> deltaX = Eigen::Vector<float,N>();
	for(int32_t i=0;i<6;i++){
		deltaX(i) = sigmaX(i) - xAverage(i);
	}
	for(int32_t i=9;i<N;i++){
		deltaX(i) = sigmaX(i+1) - xAverage(i+1);
	}

	Quaternion<float> qAttAverage = Quaternion<float>(xAverage(6),xAverage(7),xAverage(8),xAverage(9));
	Quaternion<float> qAttSigma   = Quaternion<float>(sigmaX(6),sigmaX(7),sigmaX(8),sigmaX(9));

	Quaternion<float> deltaW = 2*(qAttAverage.con() * qAttSigma);

	deltaX(6) = deltaW.x;
	deltaX(7) = deltaW.y;
	deltaX(8) = deltaW.z;

	return deltaX;
}

void UKFilter::calcSigmaPoints(){
	//update sigmas from x,p.
	p = (p + p.transpose())/2;
	Eigen::LLT<Eigen::Matrix<float,N,N>> llt((N+LAMBDA)*p);
	if(llt.info() != Eigen::Success){
		printf("!!!!!!!!!!!!!!Cholesky decomposition failed!!!!!!!!!!!!!!!!!!!!!!!\n");

	}
	Eigen::Matrix<float,N,N> u = llt.matrixU();

	sigmas.row(0) = x.transpose();
	for(int32_t i=0;i<N;i++){
//		sigmas.row(i+1) = x.transpose() + u.row(i);
//		sigmas.row(N+i+1) = x.transpose() - u.row(i);
		sigmas.row(i+1)   = addX(x, u.row(i).transpose()).transpose();
		sigmas.row(N+i+1) = addX(x,-u.row(i).transpose()).transpose();
	}
	//selfAjointEigenSolver<Matrix2d> eigensolver
}

Eigen::Vector<float,UKFilter::N+1> UKFilter::fx(Eigen::Vector<float,N+1> x, float mpspsAcl[3], float rpsRate[3]){
	Quaternion<float> qAtt = Quaternion<float>(x(6),x(7),x(8),x(9));

	Quaternion<float> bAcl = Quaternion<float>(0,mpspsAcl[0],mpspsAcl[1],mpspsAcl[2]);
	Quaternion<float> eAcl = qAtt.rotate(bAcl);

	Quaternion<float> bRate = Quaternion<float>(0,rpsRate[0]-x(10),rpsRate[1]-x(11),rpsRate[2]-x(12));
	qAtt = qAtt + 0.5 * S_TIMESTEP * qAtt * bRate;
	qAtt.normalize();

	x(0) = x(0) + S_TIMESTEP*x(3) + 0.5*S_TIMESTEP*S_TIMESTEP*eAcl.x;
	x(1) = x(1) + S_TIMESTEP*x(4) + 0.5*S_TIMESTEP*S_TIMESTEP*eAcl.y;
	x(2) = x(2) + S_TIMESTEP*x(5) + 0.5*S_TIMESTEP*S_TIMESTEP*(eAcl.z+MPSPS_GRAVITY);
	x(3) = x(3) + S_TIMESTEP*eAcl.x;
	x(4) = x(4) + S_TIMESTEP*eAcl.y;
	x(5) = x(5) + S_TIMESTEP*(eAcl.z+MPSPS_GRAVITY);
	x(6) = qAtt.w;
	x(7) = qAtt.x;
	x(8) = qAtt.y;
	x(9) = qAtt.z;
//	x(10) = x(10);
//	x(11) = x(11);
//	x(12) = x(12);
//	x(13) = x(13);
//	x(14) = x(14);
//	x(15) = x(15);

	return x;
}

Eigen::Vector<float,UKFilter::ZN> UKFilter::hx(Eigen::Vector<float,N+1> x){
	Eigen::Vector<float,ZN> z;
	for(int32_t i=0;i<3;i++){
		z(i) = x(i);
		z(i+3)= x(i+3);
	}

	Quaternion<float> qAtt = Quaternion<float>(x(6),x(7),x(8),x(9));

	const Quaternion<float> qRefMag = Quaternion<float>(0,cosf(RAD_MAG_DIP_ANGLE),0,sinf(RAD_MAG_DIP_ANGLE));
	Quaternion<float> estMag = qAtt.con().rotate(qRefMag).normalized();

//	printf("att = %.3lf, %.3lf, %.3lf\n",qAtt.getRadRoll()*180/M_PI,qAtt.getRadPitch()*180/M_PI,qAtt.getRadHeading()*180/M_PI);

	z(6) = estMag.x-x(13);
	z(7) = estMag.y-x(14);
	z(8) = estMag.z-x(15);

	return z;
}

void UKFilter::predict_fx(float mpspsAcl[3], float rpsRate[3]){
	x = fx(x,mpspsAcl,rpsRate);
}

void UKFilter::predict(float mpspsAcl[3], float rpsRate[3]){
	calcSigmaPoints();
	Eigen::Matrix<float,1+2*N,N+1> sigmaF = Eigen::Matrix<float,1+2*N,N+1>();
	for(int32_t i=0;i<2*N+1;i++){
		sigmaF.row(i) = fx((Eigen::Vector<float,N+1>)sigmas.row(i),mpspsAcl,rpsRate);
	}

	sigmas = sigmaF;

	x = sigmaF.transpose() * wm;
	Eigen::Matrix<float,N,N> pp = Eigen::Matrix<float,N,N>();
	pp.setZero();
	for(int32_t i=0;i<2*N+1;i++){
//		Eigen::Vector<float,N> tmp = sigmaF.row(i).transpose() - x;
		Eigen::Vector<float,N> tmp = calcDeltaX(sigmaF.row(i).transpose(),x);
		pp += wc(i) * (tmp * tmp.transpose());
	}

	//update g
	Quaternion<float> qAtt = Quaternion<float>(x(6),x(7),x(8),x(9));
	Eigen::Matrix<float,3,3> mBtoE = qAtt.toRotationMatix();
	for(int32_t i=0;i<3;i++){
		for(int32_t j=0;j<3;j++){
			g(i,j) = 0.5 * S_TIMESTEP * S_TIMESTEP * mBtoE(i,j);
			g(3+i,j) = S_TIMESTEP * mBtoE(i,j);
		}
	}

	p = pp + g*q*g.transpose();
}

void UKFilter::update(float mPos[3], float mpsVel[3], float mag[3]){
	Eigen::Matrix<float,2*N+1,ZN>sigmaH = Eigen::Matrix<float,2*N+1,ZN>();

//	printf("------------------start sigmaH--------------------\n");
	for(int32_t i=0;i<2*N+1;i++){
		sigmaH.row(i) = hx((Eigen::Vector<float,N+1>)sigmas.row(i));
//		printf("----------------sigmas(%d)------------------\n",i);
//		std::cout<<sigmas.row(i)<<std::endl;
//		printf("---------------sigmaH(%d)------------------\n",i);
//		std::cout<<sigmaH.row(i)<<std::endl;

	}
	Eigen::Vector<float,ZN> mu_z = sigmaH.transpose() * wm;
	Eigen::Matrix<float,ZN,ZN>pz = Eigen::Matrix<float,ZN,ZN>();
	Eigen::Matrix<float,N,ZN>pxz = Eigen::Matrix<float,N,ZN>();
	pz.setZero();
	pxz.setZero();
	for(int32_t i=0;i<2*N+1;i++){
		Eigen::Vector<float,N> tmp0 = calcDeltaX(sigmas.row(i).transpose(),x);
		Eigen::Vector<float,ZN> tmp1 = sigmaH.row(i).transpose() - mu_z;
		pz += wc(i) * (tmp1 * tmp1.transpose());
		pxz += wc(i) * (tmp0 * tmp1.transpose());
	}
//	printf("------------------pz1-------------------\n");
//	std::cout<<pz<<std::endl;
	pz += r;

	Eigen::Matrix<float,N,ZN>k = pxz * pz.inverse();

	Eigen::Vector<float,ZN> z = Eigen::Vector<float,ZN>();
	z(0) = mPos[0];
	z(1) = mPos[1];
	z(2) = mPos[2];
	z(3) = mpsVel[0];
	z(4) = mpsVel[1];
	z(5) = mpsVel[2];
	z(6) = mag[0];
	z(7) = mag[1];
	z(8) = mag[2];

//	printf("---------------z----------------\n");
//	std::cout<<z<<std::endl;

	Eigen::Vector<float,N> ke = k * (z - mu_z);

	Quaternion<float> qAtt = Quaternion<float>(x(6),x(7),x(8),x(9));
	Quaternion<float> deltaAtt = Quaternion<float>(0,ke(6),ke(7),ke(8));
	Quaternion<float> newAtt = (qAtt + 0.5*qAtt*deltaAtt).normalized();

//	printf("------------------pz2-------------------\n");
//	std::cout<<pz<<std::endl;
//	printf("------------------pxz-------------------\n");
//	std::cout<<pxz<<std::endl;
//	printf("att = (%.3lf, %.3lf, %.3lf,), mag = (%.3lf, %.3lf, %.3lf), (%.3lf, %.3lf, %.3lf), deltaAtt = (%.3lf, %.3lf, %.3lf)\n",qAtt.getRadRoll()*180/M_PI,qAtt.getRadPitch()*180/M_PI,qAtt.getRadHeading()*180/M_PI,z(6),z(7),z(8),mu_z(6),mu_z(7),mu_z(8),deltaAtt.x*180/M_PI,deltaAtt.y*180/M_PI,deltaAtt.z*180/M_PI);

	for(int32_t i=0;i<6;i++){	//pos, vel
		x(i) = x(i) + ke(i);
	}
	x(6) = newAtt.w;
	x(7) = newAtt.x;
	x(8) = newAtt.y;
	x(9) = newAtt.z;
	for(int32_t i=10;i<N+1;i++){	//rate bias, mag bias
		x(i) = x(i) + ke(i-1);
	}

	p = p - k * pz * k.transpose();
}

Eigen::Vector<float,UKFilter::N+1> UKFilter::getState(){
	return x;
}

Eigen::Vector<float,UKFilter::ZN> UKFilter::getHx(){
	return hx(x);
}

void UKFilter::getMPos(float mPos[3]){
	mPos[0] = x(0);
	mPos[1] = x(1);
	mPos[2] = x(2);
}
void UKFilter::getMpsVel(float mpsVel[3]){
	mpsVel[0] = x(3);
	mpsVel[1] = x(4);
	mpsVel[2] = x(5);
}
Quaternion<float> UKFilter::getQAttitude(){
	Quaternion<float> qAtt = Quaternion<float>(x(6),x(7),x(8),x(9));
	return qAtt;
}
void UKFilter::getRpsRateBias(float rateRpsBias[3]){
	rateRpsBias[0] = x(10);
	rateRpsBias[1] = x(11);
	rateRpsBias[2] = x(12);
}
void UKFilter::getMagBias(float magBias[3]){
	magBias[0] = x(13);
	magBias[1] = x(14);
	magBias[2] = x(15);
}












/*
 * EkfilterMain.cpp
 *
 *  Created on: May 18, 2025
 *      Author: sa
 */

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include "EkfilterMain.h"
#include "stdio.h"
#include "Device/Stdout/Stdout.h"
#include "Device/SCH16T/Sch16t.h"
#include "Device/BM1422/BM1422.h"
#include "Device/Power/Power.h"
#include "Device/LED/LED.h"
#include "main.h"
#include "math.h"
#include "EKFilter.h"

EkfilterMain::EkfilterMain(){

}

Quaternion<float> EkfilterMain::calcAttFromMagAcl(const float mps2Acl[3], const float mag[3]){
	const Quaternion<float> qRefAcl(0,0,0,-1);
	const Quaternion<float> qRefMag(0,cosf(EKFilter::RAD_MAG_DIP_ANGLE),0,sinf(EKFilter::RAD_MAG_DIP_ANGLE));

	Quaternion<float> qAcl = Quaternion<float>(0,mps2Acl[0],mps2Acl[1],mps2Acl[2]);
	Quaternion<float> qMag = Quaternion<float>(0,mag[0],mag[1],mag[2]);

	qAcl.normalize();
	qMag.normalize();

	Quaternion<float> qAclCross = qAcl.vectCross(qRefAcl);
	float cosAcl = qAcl.vectDot(qRefAcl);

	if(cosAcl < -1){
		cosAcl = -1;
	}
	if(cosAcl > 1){
		cosAcl = 1;
	}

	float radAclAngle = acosf(cosAcl);
	Quaternion<float> qAclAtt = Quaternion<float>(cos(radAclAngle/2),0,0,0) + qAclCross /sin(radAclAngle)*sin(radAclAngle/2);

	Quaternion<float> qMag2 = qAclAtt.rotate(qMag);	//roll, pitchを補正したMag

	float radMagHeading = -atan2f(qMag2.y,qMag2.x);

	Quaternion<float> qAtt = Quaternion<float>(cos(radMagHeading/2),0,0,sin(radMagHeading/2)) * qAclAtt;

	return qAtt;
}

void EkfilterMain::EkfilterMainTask(){
	EKFilter ekf;
	ekf.reset();

	Power::GetInstance()->power3V3AOn(true);

	vTaskDelay(100);
	Sch16t::GetInstance()->reset(false);
	vTaskDelay(40);
	BM1422::GetInstance()->init();
	Sch16t::GetInstance()->init();

	Power::GetInstance()->tusb4020Reset(false);

	float rpsRate[3];
	float mpspsAcl[3];
	float degCTemp;
	float mag[3];
	float mPosObs[3];
	float mpsVelObs[3];
	float rpsRateBias[3];

	while(1){
		Sch16t::GetInstance()->waitDReady();
		Sch16t::GetInstance()->readSensorData(rpsRate, mpspsAcl, &degCTemp);

		if(BM1422::GetInstance()->isDReady()){
			BM1422::GetInstance()->readSensorData(mag);
			break;
		}
	}

	mPosObs[0] = 0;
	mPosObs[1] = 0;
	mPosObs[2] = 0;
	mpsVelObs[0] = 0;
	mpsVelObs[1] = 0;
	mpsVelObs[2] = 0;
	Quaternion<float> qInitialAtt = calcAttFromMagAcl(mpspsAcl,mag);
	ekf.reset(mPosObs, mpsVelObs, qInitialAtt);

	double rateSum[3];
	rateSum[0] = 0.0;
	rateSum[1] = 0.0;
	rateSum[2] = 0.0;

	double radAngle[3];
	radAngle[0] = 0.0;
	radAngle[1] = 0.0;
	radAngle[2] = 0.0;
	static const int32_t BIAS_RECORD_COUNT = 5000;

	int32_t count = 0;
	bool magUpdated = false;
	while(1){
		Sch16t::GetInstance()->waitDReady();
		LED::GetInstance()->setOn(true);
		Sch16t::GetInstance()->readSensorData(rpsRate, mpspsAcl, &degCTemp);

		ekf.predict(mpspsAcl, rpsRate,count);

		magUpdated = false;
		if(BM1422::GetInstance()->isDReady()){
			BM1422::GetInstance()->readSensorData(mag);
			ekf.update(mPosObs, mpsVelObs, mag);
			magUpdated = true;
		}

		if(count % 20 == 0){
			float radRoll,radPitch, radHeading;
			Quaternion<float> qAtt = ekf.getAttitude();
			float mPos[3];
			ekf.getMPos(mPos);
			radRoll = qAtt.getRadRoll();
			radPitch = qAtt.getRadPitch();
			radHeading = qAtt.getRadHeading();

			ekf.getRateBias(rpsRateBias);

//			printf("att: %.3f, %.3f, %.3f, pos = %.3f, %.3f, %.3f\n",radRoll*180/M_PI,radPitch*180/M_PI,radHeading*180/M_PI, mPos[0],mPos[1],mPos[2]);

//			printf("att: %.3f, %.3f, %.3f\n",radRoll*180/M_PI,radPitch*180/M_PI,radHeading*180/M_PI);

//			printf("att: %.3f, %.3f, %.3f, rate = %.3f, %.3f, %.3f, bias = %.3f, %.3f, %.3f\n",radRoll*180/M_PI,radPitch*180/M_PI,radHeading*180/M_PI,(rpsRate[0]-rpsRateBias[0])*1000,(rpsRate[1]-rpsRateBias[1])*1000,(rpsRate[2]-rpsRateBias[2])*1000,rpsRateBias[0]*1000,rpsRateBias[1]*1000,rpsRateBias[2]*1000);


//			Quaternion<float> aclMagAtt = calcAttFromMagAcl(mpspsAcl,mag);
//			float radAclMagRoll = aclMagAtt.getRadRoll();
//			float radAclMagPitch = aclMagAtt.getRadPitch();
//			float radAclMagHeading = aclMagAtt.getRadHeading();
//			printf("att: %.3f, %.3f, %.3f, aclMagAtt = %.3f, %.3f, %.3f\n",radRoll*180/M_PI,radPitch*180/M_PI,radHeading*180/M_PI, radAclMagRoll*180/M_PI,radAclMagPitch*180/M_PI,radAclMagHeading*180/M_PI);


//			printf("att: %.3f, %.3f, %.3f, mag = %.3f, %.3f, %.3f\n",radRoll*180/M_PI,radPitch*180/M_PI,radHeading*180/M_PI,mag[0],mag[1],mag[2]);

		}

//		if(count%10 == 0){
//			printf("%d,%.6f,%.6f,%.6f,%.3f,%.3f,%.3f,%d,%.3f,%.3f,%.3f\n",count,rpsRate[0],rpsRate[1],rpsRate[2],mpspsAcl[0],mpspsAcl[1],mpspsAcl[2],magUpdated,mag[0],mag[1],mag[2]);
//		}

		if(count < BIAS_RECORD_COUNT){
			if(count % 100 == 0){
				printf("%d\n",count);
			}
		}else if(count < BIAS_RECORD_COUNT*2){
			rateSum[0] += rpsRate[0];
			rateSum[1] += rpsRate[1];
			rateSum[2] += rpsRate[2];
			if(count % 100 == 0){
				printf("%d\n",count);
			}
		}else{
			float time = (count -BIAS_RECORD_COUNT*2)/737.5;
			radAngle[0] += (rpsRate[0] - rateSum[0]/BIAS_RECORD_COUNT)/737.5;
			radAngle[1] += (rpsRate[1] - rateSum[1]/BIAS_RECORD_COUNT)/737.5;
			radAngle[2] += (rpsRate[2] - rateSum[2]/BIAS_RECORD_COUNT)/737.5;
			if(count %20 == 0){
				printf("%.3f [s], %.3lf, %.3lf, %.3lf [deg]\n",time,radAngle[0]*180/M_PI,radAngle[1]*180/M_PI,radAngle[2]*180/M_PI);
			}
		}


		LED::GetInstance()->setOn(false);

		count++;
	}
}

void prvEkfilterMainTaskEntry(const void *pvParameters){
	EkfilterMain::GetInstance()->EkfilterMainTask();
}



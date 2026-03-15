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
#include "EkfSensorManagement.h"
#include "stdio.h"
#include "Device/Stdout/Stdout.h"
#include "Device/LED/LED.h"
#include "main.h"
#include "math.h"
#include "EKFilter.h"
#include "UKFilter.h"
#include "Common/HID/JoypadHid.h"

#include "usb_device.h"
#include "usbd_customhid.h"

extern USBD_HandleTypeDef hUsbDeviceFS;

EkfilterMain::EkfilterMain(){
	tapDetectedCount = 0;
	radRefHeading = 0;
	refAtt = Quaternion<float>::fromEuler(0, 0, RAD_REF_HEADING_CORRECTION).con()* Quaternion<float>::fromEuler(0, RAD_REF_PITCH_CORRECTION, 0).con() * Quaternion<float>::fromEuler(RAD_REF_ROLL_CORRECTION,0,0).con() * Quaternion<float>::fromEuler(RAD_REF_ROLL_BASE,RAD_REF_PITCH_BASE,0);
	rx = 0.0;
	ry = 0.0;
	rz = 0.0;
	omegaX = 0.0;
	omegaY = 0.0;
	omegaZ = 0.0;
}

Quaternion<float> EkfilterMain::calcAttFromAcl(const float mps2Acl[3]){
	const Quaternion<float> qRefAcl(0,0,0,-1);

	Quaternion<float> qAcl = Quaternion<float>(0,mps2Acl[0],mps2Acl[1],mps2Acl[2]);

	qAcl.normalize();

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

	return qAclAtt;
}

float EkfilterMain::radRemapHeading(float radHeading){
	if(radHeading < -RAD_HEADING_GAIN2_START_POINT){
		return UKFRAD_TO_JOYRAD_HEADING_GAIN2 * radHeading - HEADING_SECTION2_OFFSET;
	}else if(radHeading < -RAD_HEADING_GAIN1_END_POINT){
		return -HEADING_TRANSITION1_ALPHA * radHeading * radHeading + HEADING_TRANSITION1_BETA * radHeading - HEADING_TRANSITION1_GAMMA;
	}else if(radHeading < -RAD_HEADING_GAIN1_START_POINT){
		return UKFRAD_TO_JOYRAD_HEADING_GAIN1 * radHeading - HEADING_SECTION1_OFFSET;
	}else if(radHeading < -RAD_HEADING_GAIN0_END_POINT){
		return -HEADING_TRANSITION0_ALPHA * radHeading * radHeading + HEADING_TRANSITION0_BETA * radHeading - HEADING_TRANSITION0_GAMMA;
	}else if(radHeading < RAD_HEADING_GAIN0_END_POINT){
		return UKFRAD_TO_JOYRAD_HEADING_GAIN0 * radHeading + HEADING_SECTION0_OFFSET;
	}else if(radHeading < RAD_HEADING_GAIN1_START_POINT){
		return HEADING_TRANSITION0_ALPHA * radHeading * radHeading + HEADING_TRANSITION0_BETA * radHeading + HEADING_TRANSITION0_GAMMA;
	}else if(radHeading < RAD_HEADING_GAIN1_END_POINT){
		return UKFRAD_TO_JOYRAD_HEADING_GAIN1 * radHeading + HEADING_SECTION1_OFFSET;
	}else if(radHeading < RAD_HEADING_GAIN2_START_POINT){
		return HEADING_TRANSITION1_ALPHA * radHeading * radHeading + HEADING_TRANSITION1_BETA * radHeading + HEADING_TRANSITION1_GAMMA;
	}else{
		return UKFRAD_TO_JOYRAD_HEADING_GAIN2 * radHeading + HEADING_SECTION2_OFFSET;
	}
}
float EkfilterMain::radRemapPitch(float radPitch){
	if(radPitch < -RAD_PITCH_GAIN2_START_POINT){
		return UKFRAD_TO_JOYRAD_PITCH_GAIN2 * radPitch - PITCH_SECTION2_OFFSET;
	}else if(radPitch < -RAD_PITCH_GAIN1_END_POINT){
		return -PITCH_TRANSITION1_ALPHA * radPitch * radPitch + PITCH_TRANSITION1_BETA * radPitch - PITCH_TRANSITION1_GAMMA;
	}else if(radPitch < -RAD_PITCH_GAIN1_START_POINT){
		return UKFRAD_TO_JOYRAD_PITCH_GAIN1 * radPitch - PITCH_SECTION1_OFFSET;
	}else if(radPitch < -RAD_PITCH_GAIN0_END_POINT){
		return -PITCH_TRANSITION0_ALPHA * radPitch * radPitch + PITCH_TRANSITION0_BETA * radPitch - PITCH_TRANSITION0_GAMMA;
	}else if(radPitch < RAD_PITCH_GAIN0_END_POINT){
		return UKFRAD_TO_JOYRAD_PITCH_GAIN0 * radPitch + PITCH_SECTION0_OFFSET;
	}else if(radPitch < RAD_PITCH_GAIN1_START_POINT){
		return PITCH_TRANSITION0_ALPHA * radPitch * radPitch + PITCH_TRANSITION0_BETA * radPitch + PITCH_TRANSITION0_GAMMA;
	}else if(radPitch < RAD_PITCH_GAIN1_END_POINT){
		return UKFRAD_TO_JOYRAD_PITCH_GAIN1 * radPitch + PITCH_SECTION1_OFFSET;
	}else if(radPitch < RAD_PITCH_GAIN2_START_POINT){
		return PITCH_TRANSITION1_ALPHA * radPitch * radPitch + PITCH_TRANSITION1_BETA * radPitch + PITCH_TRANSITION1_GAMMA;
	}else{
		return UKFRAD_TO_JOYRAD_PITCH_GAIN2 * radPitch + PITCH_SECTION2_OFFSET;
	}
}
float EkfilterMain::radRemapRoll(float radRoll){
	return radRoll;
}


void EkfilterMain::sendReport(int32_t count,Quaternion<float> qAtt){
	float tmpRx,tmpRy,tmpRz;
	tmpRx = qAtt.getRadRoll()/M_PI;
	tmpRy = radRemapPitchqAtt.getRadPitch())/(M_PI/2);
	tmpRz = radRemapHeading(qAtt.getRadHeading())/M_PI;

	float joypadServoGainRx;
	float joypadServoGainRy;
	float joypadServoGainRz;

	if(tmpRx - rx < -JOYPAD_SERVO_GAIN_THRESHOLD || tmpRx -rx > JOYPAD_SERVO_GAIN_THRESHOLD){
		joypadServoGainRx = JOYPAD_SERVO_GAIN;
	}else{
		joypadServoGainRx = (JOYPAD_SERVO_GAIN-JOYPAD_SERVO_GAIN_FLOOR) * fabsf(tmpRx-rx)/JOYPAD_SERVO_GAIN_THRESHOLD + JOYPAD_SERVO_GAIN_FLOOR;
	}

	if(tmpRy - ry < -JOYPAD_SERVO_GAIN_THRESHOLD || tmpRy -ry > JOYPAD_SERVO_GAIN_THRESHOLD){
		joypadServoGainRy = JOYPAD_SERVO_GAIN;
	}else{
		joypadServoGainRy = (JOYPAD_SERVO_GAIN-JOYPAD_SERVO_GAIN_FLOOR) * fabsf(tmpRy-ry)/JOYPAD_SERVO_GAIN_THRESHOLD + JOYPAD_SERVO_GAIN_FLOOR;
	}

	if(tmpRz - rz < -JOYPAD_SERVO_GAIN_THRESHOLD || tmpRz -rz > JOYPAD_SERVO_GAIN_THRESHOLD){
		joypadServoGainRz = JOYPAD_SERVO_GAIN;
	}else{
		joypadServoGainRz = (JOYPAD_SERVO_GAIN-JOYPAD_SERVO_GAIN_FLOOR) * fabsf(tmpRz-rz)/JOYPAD_SERVO_GAIN_THRESHOLD + JOYPAD_SERVO_GAIN_FLOOR;
	}

	omegaX = omegaX*JOYPAD_SERVO_I_SMOOTHING_FACTOR * omegaX + (1-JOYPAD_SERVO_I_SMOOTHING_FACTOR)*(tmpRx-rx);
	omegaY = omegaY*JOYPAD_SERVO_I_SMOOTHING_FACTOR * omegaY + (1-JOYPAD_SERVO_I_SMOOTHING_FACTOR)*(tmpRy-ry);
	omegaZ = omegaZ*JOYPAD_SERVO_I_SMOOTHING_FACTOR * omegaZ + (1-JOYPAD_SERVO_I_SMOOTHING_FACTOR)*(tmpRz-rz);

	rx = rx + joypadServoGainRx*omegaX;
	ry = ry + joypadServoGainRy*omegaY;
	rz = rz + joypadServoGainRz*omegaZ;

//	float remapRy = radRemapPitch(tmpRy);
//	float remapRz = radRemapPitch(tmpRz);
//	ry = radRemapPitch(ry * M_PI/2) / (M_PI/2);
//	rz = radRemapHeading(rz * M_PI)/ M_PI;

	printf("%.3f, %.3f, %.3f\n",omegaX,omegaY,omegaZ);

	if(rx < -1.0f){
		rx = -1.0f;
	}else if(rx > 1.0f){
		rx = 1.0f;
	}
	if(ry < -1.0f){
		ry = -1.0f;
	}else if(ry > 1.0f){
		ry = 1.0f;
	}
	if(rz < -1.0f){
		rz = -1.0f;
	}else if(rz > 1.0f){
		rz = 1.0f;
	}

//	if(count%8 == 0){
//		printf("(%.3f, %.3f, %.3f) gain=(%.3f, %.3f, %.3f)\n",rx,ry,rz,joypadServoGainRx,joypadServoGainRy,joypadServoGainRz);
//	}

	struct joypadHID_t joypadHID;
	joypadHID.reportId = 1;
	joypadHID.axisX = 32768;
	joypadHID.axisY = 32768 - 32767*rx;	//首の傾きで左右移動するためrxをy軸に入力
	joypadHID.axisZ = 32767*cos(rx);	//首の傾けると微妙に下に移動
	joypadHID.axisRx = 32768 - 32767*rx;
	joypadHID.axisRy = 32768 - 32767*ry;
	joypadHID.axisRz = 32768 + 32767*rz;
//	joypadHID.buttons = 0x00;
//	joypadHID.reportId = 1;
//	joypadHID.axisX = 32768;
//	joypadHID.axisY = 32768;
//	joypadHID.axisZ = 32768;
//	joypadHID.axisRx = 32768;
//	joypadHID.axisRy = 32768;
//	joypadHID.axisRz = 32768;
//	joypadHID.buttons = 0x00;

	uint8_t ret;
	if(hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED){
		ret = USBD_CUSTOM_HID_SendReport(&hUsbDeviceFS, (uint8_t*)&joypadHID, sizeof(struct joypadHID_t));
		if(ret == USBD_BUSY){
//			printf("joypad busy\n");
		}
	}
	if(count%16 == 0){
//		printf("(%d, %d, %d)\n",joypadHID.axisRx,joypadHID.axisRy,joypadHID.axisRz);
	}
}

void EkfilterMain::EkfilterMainTask(){
	UKFilter ukf;

	InsData insData;
	float rpsRate[3];
	float mpspsAcl[3];
	float degCTemp;

	float mPosObs[3];
	float mpsVelObs[3];

	for(int32_t j=0;j<3;j++){
		mPosObs[j] = 0.0f;
		mpsVelObs[j] = 0.0f;
	}

	float mEstPos[3];
	float mpsEstVel[3];
	Quaternion<float> qEstAtt;
	float rpsEstRateBias[3];

	insData = EkfSensorManagement::GetInstance()->getInsData(portMAX_DELAY);
	Quaternion<float> qInitialAtt = calcAttFromAcl(mpspsAcl);
	ukf.reset(mPosObs,mpsVelObs,qInitialAtt);

	Quaternion<float> relativeInitialAtt = qInitialAtt * refAtt.con();

	int32_t count = 0;
	while(1){
		insData = EkfSensorManagement::GetInstance()->getInsData(portMAX_DELAY);
		ukf.predict(insData.mpspsAcl,insData.rpsRate);
		ukf.update(mPosObs,mpsVelObs);

		ukf.getMPos(mEstPos);
		ukf.getMpsVel(mpsEstVel);
		qEstAtt = ukf.getQAttitude();
		ukf.getRpsRateBias(rpsEstRateBias);

		Quaternion<float> relativeAtt_noHeadingCorrection = qEstAtt*refAtt.con();

		float tmpRadHeading = relativeAtt_noHeadingCorrection.getRadHeading();
		float tmpRefHeading;
		if(tmpRadHeading > radRefHeading + RAD_DYNAMIC_REF_HEADING_THRESHOLD){
			tmpRefHeading = radRefHeading + RAD_DYNAMIC_REF_HEADING_THRESHOLD;
		}else if(tmpRadHeading < radRefHeading - RAD_DYNAMIC_REF_HEADING_THRESHOLD){
			tmpRefHeading = radRefHeading - RAD_DYNAMIC_REF_HEADING_THRESHOLD;
		}else{
			tmpRefHeading = radRefHeading;
		}
		radRefHeading = radRefHeading * DYNAMIC_REF_HEADING_SMOOTHING_FACTOR + tmpRefHeading * (1-DYNAMIC_REF_HEADING_SMOOTHING_FACTOR);

		Quaternion<float> qRefHeading = Quaternion<float>::fromEuler(0, 0, radRefHeading);
		Quaternion<float> relativeAtt = qRefHeading.con() * relativeAtt_noHeadingCorrection;


		if(detectLookdown(count, relativeAtt_noHeadingCorrection)){
			radRefHeading = relativeAtt_noHeadingCorrection.getRadHeading();
		}

		if(count %2 == 0){
			LED::GetInstance()->setOn(true);

			sendReport(count,relativeAtt);

			if(count %8 == 0){
//				printf("pos[m] = (%.3f, %.3f, %.3f), vel[m/s] = (%.3f, %.3f, %.3f), att[deg] = (%.3f, %.3f, %.3f), rate[deg/s] = (%.6f, %.6f, %.6f)\n",mEstPos[0],mEstPos[1],mEstPos[2],mpsEstVel[0],mpsEstVel[1],mpsEstVel[2],qEstAtt.getRadRoll()*180/M_PI,qEstAtt.getRadPitch()*180/M_PI,qEstAtt.getRadHeading()*180/M_PI,(insData.rpsRate[0]-rpsEstRateBias[0])*180/M_PI,(insData.rpsRate[1]-rpsEstRateBias[1])*180/M_PI,(insData.rpsRate[2]-rpsEstRateBias[2])*180/M_PI);
//				printf("pos[m] = (%.3f, %.3f, %.3f), vel[m/s] = (%.3f, %.3f, %.3f), att[deg] = (%.3f, %.3f, %.3f), rate[deg/s] = (%.6f, %.6f, %.6f), refHeading[deg] = %.3lf\n",mEstPos[0],mEstPos[1],mEstPos[2],mpsEstVel[0],mpsEstVel[1],mpsEstVel[2],relativeAtt.getRadRoll()*180/M_PI,relativeAtt.getRadPitch()*180/M_PI,relativeAtt.getRadHeading()*180/M_PI,(insData.rpsRate[0]-rpsEstRateBias[0])*180/M_PI,(insData.rpsRate[1]-rpsEstRateBias[1])*180/M_PI,(insData.rpsRate[2]-rpsEstRateBias[2])*180/M_PI,radRefHeading*180/M_PI);
//				printf("ref = (%.3f,%.3f,%.3f,%.3f), est = (%.3f,%.3f,%.3f,%.3f), relative = (%.3f,%.3f,%.3f,%.3f)\n",refAtt.w,refAtt.x,refAtt.y,refAtt.z,qEstAtt.w,qEstAtt.x,qEstAtt.y,qEstAtt.z,relativeAtt.w,relativeAtt.x,relativeAtt.y,relativeAtt.z);
			}

			LED::GetInstance()->setOn(false);
		}



		count++;
	}
}

bool EkfilterMain::detectDoubleTap(int32_t count, Quaternion<float> eAcl){
	eAcl.z += 9.8;
	float absAcl = sqrt(eAcl.x*eAcl.x + eAcl.y*eAcl.y + eAcl.z*eAcl.z);

	bool doubleTapDetected = false;
	if(count > tapDetectedCount + COUNTS_TAP_DEADTIME){
		if(absAcl > MPSPS_TAP_THRESHOLD){
			if(count < tapDetectedCount + COUNTS_TAP_DURATION){
				doubleTapDetected = true;
			}
			tapDetectedCount = count;
		}
	}

	return doubleTapDetected;
}

bool EkfilterMain::detectLookdown(int32_t count, Quaternion<float> qAtt){
	float radPitch = qAtt.getRadPitch();
	if(radPitch < RAD_LOOKDOWN_PITCH_THRESHOLD){
		lookdownCount++;
	}else{
		lookdownCount = 0;
	}

	if(count %10 == 0){
//		printf("%d, %d\n",lookdownCount,LOOKDOWN_COUNT_THRESHOLD);
	}

	if(lookdownCount > LOOKDOWN_COUNT_THRESHOLD){
		lookdownDetected = true;
	}

	if(lookdownDetected){
		if(radPitch > RAD_LOOKDOWN_RELEASE_PITCH_THRESHOLD){
			lookdownDetected = false;
			return true;
		}
	}
	return false;
}


void prvEkfilterMainTaskEntry(const void *pvParameters){
	EkfilterMain::GetInstance()->EkfilterMainTask();
}



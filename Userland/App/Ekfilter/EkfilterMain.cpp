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
	radDynamicRefHeading = 0;
	refAtt = Quaternion<float>::fromEuler(RAD_REF_ROLL_CORRECTION, RAD_REF_PITCH_CORRECTION, RAD_REF_HEADING_CORRECTION).con() * Quaternion<float>::fromEuler(RAD_REF_ROLL_BASE,RAD_REF_PITCH_BASE,0);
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

void EkfilterMain::sendReport(float mX, float mY, float mZ, Quaternion<float> qAtt){
	float x,y,z,rx,ry,rz;

	struct joypadHID_t joypadHID;
	joypadHID.buttons = 0;
	x = 32767 + 32768 * mX;
	y = 32767 + 32768 * mY;
	z = 32767 + 32768 * mZ;
	rx = 32767 + 32768 * qAtt.getRadRoll()/M_PI;
	ry = 32767 + 32768 * qAtt.getRadPitch()/(M_PI/2);
	rz = 32767 + 32768 * qAtt.getRadHeading()/M_PI;

	if(x < 0){
		x = 0;
	}else if(x > 65534){
		x = 65534;
	}
	if(y < 0){
		y = 0;
	}else if(y > 65534){
		y = 65534;
	}
	if(z < 0){
		z = 0;
	}else if(z > 65534){
		z = 65534;
	}
	if(rx < 0){
		rx = 0;
	}else if(rx > 65534){
		rx = 65534;
	}
	if(ry < 0){
		ry = 0;
	}else if(ry > 65534){
		ry = 65534;
	}
	if(rz < 0){
		rz = 0;
	}else if(rz > 65534){
		rz = 65534;
	}

	joypadHID.reportId = 1;
	joypadHID.axisX = x;
	joypadHID.axisY = rx;	//首の傾きで左右移動するためrxをy軸に入力
	joypadHID.axisZ = z;
	joypadHID.axisRx = rx;
	joypadHID.axisRy = ry;
	joypadHID.axisRz = rz;

	joypadHID.buttons = 0x00;

	uint8_t ret;
	if(hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED){
		ret = USBD_CUSTOM_HID_SendReport(&hUsbDeviceFS, (uint8_t*)&joypadHID, sizeof(struct joypadHID_t));
		if(ret == USBD_BUSY){
			printf("joypad busy\n");
		}
	}
}

void EkfilterMain::EkfilterMainTask(){
	UKFilter ukf;

	InsData insData;
	float rpsRate[3];
	float mpspsAcl[3];
	float mag[3];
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
	float estMagBias[3];

	while(1){
		insData = EkfSensorManagement::GetInstance()->getInsData(portMAX_DELAY);
		if(insData.magUpdate){
			break;
		}
	}

	Quaternion<float> qInitialAtt = calcAttFromMagAcl(mpspsAcl,mag);
	ukf.reset(mPosObs,mpsVelObs,qInitialAtt);

	Quaternion<float> relativeInitialAtt = qInitialAtt * refAtt.con();
	radDynamicRefHeading =relativeInitialAtt.getRadHeading();

	int32_t count = 0;
	while(1){
		insData = EkfSensorManagement::GetInstance()->getInsData(portMAX_DELAY);
		ukf.predict(insData.mpspsAcl,insData.rpsRate);

		if(insData.magUpdate){
			ukf.update(mPosObs,mpsVelObs,insData.mag);
		}

		Quaternion<float> bAcl = Quaternion<float>(0,insData.mpspsAcl[0],insData.mpspsAcl[1],insData.mpspsAcl[2]);
		Quaternion<float> eAcl = qEstAtt.rotate(bAcl);

		bool doubleTapDetected = detectDoubleTap(count, eAcl);

		if(doubleTapDetected){
			attResetCountdown = COUNTS_ATT_RESET_DELAY;
			printf("double tap\n");
		}
		if(attResetCountdown > 0){
			attResetCountdown--;
		}
		if(attResetCountdown == 1 || count == 100){
			relativeInitialAtt = qEstAtt * refAtt.con();
			radDynamicRefHeading = relativeInitialAtt.getRadHeading();
			printf("att reset\n");
		}


		if(count %2 == 0){
			LED::GetInstance()->setOn(true);
//			float magAbs = sqrt(insData.mag[0]*insData.mag[0] + insData.mag[1] * insData.mag[1] + insData.mag[2] * insData.mag[2]);
//			printf("%d, acl[m/s^2] = (%.3f,%.3f,%.3f), rate[deg/s] = (%.3f, %.3f, %.3f), mag[] = (%.3f, %.3f, %.3f), magAbs = %.3f, temp[degC] = %.3f\n",count,insData.mpspsAcl[0],insData.mpspsAcl[1],insData.mpspsAcl[2],insData.rpsRate[0],insData.rpsRate[1],insData.rpsRate[2],insData.mag[0],insData.mag[1],insData.mag[2],magAbs,insData.degCTemp);

			ukf.getMPos(mEstPos);
			ukf.getMpsVel(mpsEstVel);
			qEstAtt = ukf.getQAttitude();
			ukf.getRpsRateBias(rpsEstRateBias);
			ukf.getMagBias(estMagBias);

			Quaternion<float> qRefHeading = Quaternion<float>::fromEuler(0, 0, radDynamicRefHeading);
			Quaternion<float> relativeAtt = qEstAtt*refAtt.con();
			float radRelativeHeading = relativeAtt.getRadHeading();
			if(radRelativeHeading - radDynamicRefHeading > M_PI){
				radRelativeHeading -= 2*M_PI;
			}else if(radRelativeHeading - radDynamicRefHeading < -M_PI){
				radRelativeHeading += 2*M_PI;
			}

			radDynamicRefHeading = radDynamicRefHeading * DYNAMIC_REF_HEADING_SMOOTHING_FACTOR + radRelativeHeading * (1-DYNAMIC_REF_HEADING_SMOOTHING_FACTOR);

			if(radDynamicRefHeading > M_PI){
				radDynamicRefHeading -= 2*M_PI;
			}else if(radDynamicRefHeading < -M_PI){
				radDynamicRefHeading += 2*M_PI;
			}

			Quaternion<float> relativeAtt2 = qRefHeading.con() * relativeAtt;

			sendReport(mEstPos[0], mEstPos[1], mEstPos[2], relativeAtt2);

			if(count %8 == 0){
//				printf("pos[m] = (%.3f, %.3f, %.3f), vel[m/s] = (%.3f, %.3f, %.3f), att[deg] = (%.3f, %.3f, %.3f), rate[deg/s] = (%.6f, %.6f, %.6f), mag = (%.3f, %.3f, %.3f)\n",mEstPos[0],mEstPos[1],mEstPos[2],mpsEstVel[0],mpsEstVel[1],mpsEstVel[2],qEstAtt.getRadRoll()*180/M_PI,qEstAtt.getRadPitch()*180/M_PI,qEstAtt.getRadHeading()*180/M_PI,(insData.rpsRate[0]-rpsEstRateBias[0])*180/M_PI,(insData.rpsRate[1]-rpsEstRateBias[1])*180/M_PI,(insData.rpsRate[2]-rpsEstRateBias[2])*180/M_PI,insData.mag[0],insData.mag[1],insData.mag[2]);
				printf("pos[m] = (%.3f, %.3f, %.3f), vel[m/s] = (%.3f, %.3f, %.3f), att[deg] = (%.3f, %.3f, %.3f), rate[deg/s] = (%.6f, %.6f, %.6f), refHeading[deg] = %.3lf\n",mEstPos[0],mEstPos[1],mEstPos[2],mpsEstVel[0],mpsEstVel[1],mpsEstVel[2],relativeAtt2.getRadRoll()*180/M_PI,relativeAtt2.getRadPitch()*180/M_PI,relativeAtt2.getRadHeading()*180/M_PI,(insData.rpsRate[0]-rpsEstRateBias[0])*180/M_PI,(insData.rpsRate[1]-rpsEstRateBias[1])*180/M_PI,(insData.rpsRate[2]-rpsEstRateBias[2])*180/M_PI,radDynamicRefHeading*180/M_PI);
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

void prvEkfilterMainTaskEntry(const void *pvParameters){
	EkfilterMain::GetInstance()->EkfilterMainTask();
}



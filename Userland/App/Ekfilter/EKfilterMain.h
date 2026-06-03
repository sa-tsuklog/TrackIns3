/*
 * EKfilterMain.h
 *
 *  Created on: May 18, 2025
 *      Author: sa
 */

#pragma once

#ifdef __cplusplus

#include "Common/Math/Quaternion.h"

class EkfilterMain {
	// Singleton pattern definition
private:
	EkfilterMain();
	EkfilterMain(const EkfilterMain& rhs);
	EkfilterMain& operator=(const EkfilterMain& rhs);
	virtual ~EkfilterMain() {}
public:
	static EkfilterMain* GetInstance() {
		static EkfilterMain instance;
		return &instance;
	}

	// Class definition
private:
	static constexpr float MPSPS_TAP_THRESHOLD = 20;
	static constexpr int32_t COUNTS_TAP_DEADTIME = 5;
	static constexpr int32_t COUNTS_TAP_DURATION = 40;
	static constexpr int32_t COUNTS_ATT_RESET_DELAY = 200;
	int32_t tapDetectedCount = 0;
	int32_t attResetCountdown = 0;
	Quaternion<float> refAtt;
//	static constexpr float RAD_REF_ROLL_BASE = 0;
//	static constexpr float RAD_REF_PITCH_BASE = 0;
//	static constexpr float RAD_REF_ROLL_CORRECTION = 0;
//	static constexpr float RAD_REF_PITCH_CORRECTION = 0;
	static constexpr float RAD_REF_ROLL_BASE = M_PI/2;
	static constexpr float RAD_REF_PITCH_BASE = M_PI/2;
		static constexpr float RAD_REF_ROLL_CORRECTION = (7.0)/180.0*M_PI;
		static constexpr float RAD_REF_PITCH_CORRECTION = (8.0)/180.0*M_PI;
	static constexpr float RAD_REF_HEADING_CORRECTION = 0;
	static constexpr float DYNAMIC_REF_HEADING_SMOOTHING_FACTOR = 0.9998;
//	static constexpr float DYNAMIC_REF_HEADING_SMOOTHING_FACTOR = 1.0;
	static constexpr float RAD_DYNAMIC_REF_HEADING_THRESHOLD = 0.5*M_PI/180;
	float radRefHeading;

	static constexpr float RAD_LOOKDOWN_PITCH_THRESHOLD = -30 * M_PI/180;
	static constexpr float RAD_LOOKDOWN_RELEASE_PITCH_THRESHOLD = -5 * M_PI/180;
	static constexpr int32_t LOOKDOWN_COUNT_THRESHOLD = int32_t(1 * (11800.0/16/8));
	int32_t lookdownCount;
	bool lookdownDetected;

//	static constexpr float JOYPAD_SERVO_GAIN_THRESHOLD = 20.0 /180;
	static constexpr float RAD_JOYPAD_SERVO_GAIN_THRESHOLD = 10.0*M_PI/180;
	static constexpr float JOYPAD_SERVO_GAIN = 0.6;
	static constexpr float JOYPAD_SERVO_GAIN_FLOOR = 0.01;
	static constexpr float JOYPAD_SERVO_I_SMOOTHING_FACTOR = 0.6;

	static constexpr float UKFRAD_TO_JOYRAD_HEADING_GAIN0 = 4.0;
	static constexpr float UKFRAD_TO_JOYRAD_HEADING_GAIN1 = 6;
	static constexpr float UKFRAD_TO_JOYRAD_HEADING_GAIN2 = 0;
	static constexpr float RAD_HEADING_GAIN0_START_POINT = 0 * M_PI/180;
	static constexpr float RAD_HEADING_GAIN0_END_POINT = 4 * M_PI/180;
	static constexpr float RAD_HEADING_GAIN1_START_POINT = 8 * M_PI/180;
	static constexpr float RAD_HEADING_GAIN1_END_POINT = 34 * M_PI/180;
	static constexpr float RAD_HEADING_GAIN2_START_POINT = 36.6 * M_PI/180;
	static constexpr float RAD_HEADING_GAIN2_END_POINT = 180 * M_PI/180;
	static constexpr float RAD_HEADING_LIMIT = RAD_HEADING_GAIN2_START_POINT;

	static constexpr float HEADING_SECTION0_OFFSET = 0;
	static constexpr float HEADING_TRANSITION0_ALPHA = 0.5 * (UKFRAD_TO_JOYRAD_HEADING_GAIN1 - UKFRAD_TO_JOYRAD_HEADING_GAIN0) / (RAD_HEADING_GAIN1_START_POINT - RAD_HEADING_GAIN0_END_POINT);
	static constexpr float HEADING_TRANSITION0_BETA = UKFRAD_TO_JOYRAD_HEADING_GAIN0 - 2*HEADING_TRANSITION0_ALPHA*RAD_HEADING_GAIN0_END_POINT;
	static constexpr float HEADING_TRANSITION0_GAMMA = UKFRAD_TO_JOYRAD_HEADING_GAIN0 * RAD_HEADING_GAIN0_END_POINT + HEADING_SECTION0_OFFSET - HEADING_TRANSITION0_ALPHA * RAD_HEADING_GAIN0_END_POINT * RAD_HEADING_GAIN0_END_POINT - HEADING_TRANSITION0_BETA * RAD_HEADING_GAIN0_END_POINT;
	static constexpr float HEADING_SECTION1_OFFSET = HEADING_TRANSITION0_ALPHA * RAD_HEADING_GAIN1_START_POINT * RAD_HEADING_GAIN1_START_POINT + HEADING_TRANSITION0_BETA * RAD_HEADING_GAIN1_START_POINT + HEADING_TRANSITION0_GAMMA - UKFRAD_TO_JOYRAD_HEADING_GAIN1*RAD_HEADING_GAIN1_START_POINT;

	static constexpr float HEADING_TRANSITION1_ALPHA = 0.5 * (UKFRAD_TO_JOYRAD_HEADING_GAIN2 - UKFRAD_TO_JOYRAD_HEADING_GAIN1) / (RAD_HEADING_GAIN2_START_POINT - RAD_HEADING_GAIN1_END_POINT);
	static constexpr float HEADING_TRANSITION1_BETA = UKFRAD_TO_JOYRAD_HEADING_GAIN1 - 2*HEADING_TRANSITION1_ALPHA*RAD_HEADING_GAIN1_END_POINT;
	static constexpr float HEADING_TRANSITION1_GAMMA = UKFRAD_TO_JOYRAD_HEADING_GAIN1 * RAD_HEADING_GAIN1_END_POINT + HEADING_SECTION1_OFFSET - HEADING_TRANSITION1_ALPHA * RAD_HEADING_GAIN1_END_POINT * RAD_HEADING_GAIN1_END_POINT - HEADING_TRANSITION1_BETA * RAD_HEADING_GAIN1_END_POINT;
	static constexpr float HEADING_SECTION2_OFFSET = HEADING_TRANSITION1_ALPHA * RAD_HEADING_GAIN2_START_POINT * RAD_HEADING_GAIN2_START_POINT + HEADING_TRANSITION1_BETA * RAD_HEADING_GAIN2_START_POINT + HEADING_TRANSITION1_GAMMA - UKFRAD_TO_JOYRAD_HEADING_GAIN2*RAD_HEADING_GAIN2_START_POINT;

	static constexpr float UKFRAD_TO_JOYRAD_PITCH_GAIN0 = 4;
	static constexpr float UKFRAD_TO_JOYRAD_PITCH_GAIN1 = 6;
	static constexpr float UKFRAD_TO_JOYRAD_PITCH_GAIN2 = 0;
	static constexpr float RAD_PITCH_GAIN0_START_POINT = 0 * M_PI/180;
	static constexpr float RAD_PITCH_GAIN0_END_POINT = 4 * M_PI/180;
	static constexpr float RAD_PITCH_GAIN1_START_POINT = 8 * M_PI/180;
	static constexpr float RAD_PITCH_GAIN1_END_POINT = 17 * M_PI/180;
	static constexpr float RAD_PITCH_GAIN2_START_POINT = 37 * M_PI/180;
	static constexpr float RAD_PITCH_GAIN2_END_POINT = 180 * M_PI/180;
	static constexpr float RAD_PITCH_LIMIT = RAD_PITCH_GAIN2_START_POINT;

	static constexpr float PITCH_SECTION0_OFFSET = 0;
	static constexpr float PITCH_TRANSITION0_ALPHA = 0.5 * (UKFRAD_TO_JOYRAD_PITCH_GAIN1 - UKFRAD_TO_JOYRAD_PITCH_GAIN0) / (RAD_PITCH_GAIN1_START_POINT - RAD_PITCH_GAIN0_END_POINT);
	static constexpr float PITCH_TRANSITION0_BETA = UKFRAD_TO_JOYRAD_PITCH_GAIN0 - 2*PITCH_TRANSITION0_ALPHA*RAD_PITCH_GAIN0_END_POINT;
	static constexpr float PITCH_TRANSITION0_GAMMA = UKFRAD_TO_JOYRAD_PITCH_GAIN0 * RAD_PITCH_GAIN0_END_POINT + PITCH_SECTION0_OFFSET - PITCH_TRANSITION0_ALPHA * RAD_PITCH_GAIN0_END_POINT * RAD_PITCH_GAIN0_END_POINT - PITCH_TRANSITION0_BETA * RAD_PITCH_GAIN0_END_POINT;
	static constexpr float PITCH_SECTION1_OFFSET = PITCH_TRANSITION0_ALPHA * RAD_PITCH_GAIN1_START_POINT * RAD_PITCH_GAIN1_START_POINT + PITCH_TRANSITION0_BETA * RAD_PITCH_GAIN1_START_POINT + PITCH_TRANSITION0_GAMMA - UKFRAD_TO_JOYRAD_PITCH_GAIN1*RAD_PITCH_GAIN1_START_POINT;

	static constexpr float PITCH_TRANSITION1_ALPHA = 0.5 * (UKFRAD_TO_JOYRAD_PITCH_GAIN2 - UKFRAD_TO_JOYRAD_PITCH_GAIN1) / (RAD_PITCH_GAIN2_START_POINT - RAD_PITCH_GAIN1_END_POINT);
	static constexpr float PITCH_TRANSITION1_BETA = UKFRAD_TO_JOYRAD_PITCH_GAIN1 - 2*PITCH_TRANSITION1_ALPHA*RAD_PITCH_GAIN1_END_POINT;
	static constexpr float PITCH_TRANSITION1_GAMMA = UKFRAD_TO_JOYRAD_PITCH_GAIN1 * RAD_PITCH_GAIN1_END_POINT + PITCH_SECTION1_OFFSET - PITCH_TRANSITION1_ALPHA * RAD_PITCH_GAIN1_END_POINT * RAD_PITCH_GAIN1_END_POINT - PITCH_TRANSITION1_BETA * RAD_PITCH_GAIN1_END_POINT;
	static constexpr float PITCH_SECTION2_OFFSET = PITCH_TRANSITION1_ALPHA * RAD_PITCH_GAIN2_START_POINT * RAD_PITCH_GAIN2_START_POINT + PITCH_TRANSITION1_BETA * RAD_PITCH_GAIN2_START_POINT + PITCH_TRANSITION1_GAMMA - UKFRAD_TO_JOYRAD_PITCH_GAIN2*RAD_PITCH_GAIN2_START_POINT;

	static constexpr float RAD_HEADING_SUPPRESSION_OVER_PITCH_90DEG = 30 * M_PI/180;

	static constexpr float RAD_ROLL_LIMIT = M_PI/2;

	static constexpr float RAD_DCS_ANGLE_LIMIT_ROLL = M_PI/2;
	static constexpr float RAD_DCS_ANGLE_LIMIT_PITCH = 130 * M_PI/180;
	static constexpr float RAD_DCS_ANGLE_LIMIT_HEADING = 200 * M_PI/180;


	float radRx,radRy,radRz;
	float omegaX,omegaY,omegaZ;

	Quaternion<float> calcAttFromAcl(const float mps2Acl[3]);
	bool detectDoubleTap(int32_t count, Quaternion<float> eAcl);
	bool detectLookdown(int32_t count, Quaternion<float> qAtt);
	void sendReport(int32_t count,Quaternion<float> qAtt);
	float radRemapHeading(float radHeading);
	float radRemapPitch(float radPitch);
	float radRemapRoll(float radRoll);
public:
	void EkfilterMainTask();
};

#endif

#ifdef __cplusplus
extern "C"{
#endif
void prvEkfilterMainTaskEntry(const void* pvParameters);
#ifdef __cplusplus
}
#endif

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
	static constexpr float RAD_REF_ROLL_BASE = M_PI/2;
	static constexpr float RAD_REF_PITCH_BASE = M_PI/2;
	static constexpr float RAD_REF_ROLL_CORRECTION = (12.0)/180.0*M_PI;
	static constexpr float RAD_REF_PITCH_CORRECTION = (6.0)/180.0*M_PI;
	static constexpr float RAD_REF_HEADING_CORRECTION = 0;
	static constexpr float DYNAMIC_REF_HEADING_SMOOTHING_FACTOR = 0.9999;
	float radDynamicRefHeading;

	Quaternion<float> calcAttFromMagAcl(const float mps2Acl[3], const float mag[3]);
	bool detectDoubleTap(int32_t count, Quaternion<float> eAcl);
	void sendReport(float mX, float mY, float mZ, Quaternion<float> qAtt);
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

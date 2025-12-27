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
	Quaternion<float> calcAttFromMagAcl(const float mps2Acl[3], const float mag[3]);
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

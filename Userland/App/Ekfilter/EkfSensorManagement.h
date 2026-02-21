/*
 * EkfSensorManagement.hpp
 *
 *  Created on: Feb 11, 2026
 *      Author: sa
 */

#pragma once

#ifdef __cplusplus

#include "FreeRTOS.h"
#include "queue.h"

typedef struct{
	float rpsRate[3];
	float mpspsAcl[3];
	float degCTemp;
	float mag[3];
	bool magUpdate;
}InsData;


class EkfSensorManagement {
	// Singleton pattern definition
private:
	EkfSensorManagement();
	EkfSensorManagement(const EkfSensorManagement& rhs);
	EkfSensorManagement& operator=(const EkfSensorManagement& rhs);
	virtual ~EkfSensorManagement() {}
public:
	static EkfSensorManagement* GetInstance() {
		static EkfSensorManagement instance;
		return &instance;
	}

	// Class definition
private:
	static constexpr int32_t NUM_AVERAGE = 8;
	static constexpr int32_t INS_QUEUE_DEPTH = 4;
	xQueueHandle insQueue;
public:
	void EkfSensorManagementTask();
	InsData getInsData(portTickType waitTime);
};

#endif

#ifdef __cplusplus
extern "C"{
#endif
void prvEkfSensorManagementTaskEntry(const void* pvParameters);
#ifdef __cplusplus
}
#endif

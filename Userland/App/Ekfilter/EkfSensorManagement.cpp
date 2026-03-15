/*
 * EkfSensorManagement.cpp
 *
 *  Created on: Feb 11, 2026
 *      Author: sa
 */

#include "FreeRTOS.h"
#include "task.h"

#include "EkfSensorManagement.h"
#include "Device/SCH16T/Sch16t.h"
#include "Device/BM1422/BM1422.h"
#include "Device/Power/Power.h"
#include "Device/AudioDAC/AudioDAC.h"

EkfSensorManagement::EkfSensorManagement(){
	insQueue = xQueueCreate(INS_QUEUE_DEPTH,sizeof(InsData));
	if(insQueue == NULL){
	while(1){}
	}
	vQueueAddToRegistry(insQueue,"ins");
}

void EkfSensorManagement::EkfSensorManagementTask(){
	Power::GetInstance()->tusb4020Reset(true);
	vTaskDelay(10);
	Power::GetInstance()->power3V3AOn(true);
	Power::GetInstance()->power1V1On(true);
	AudioDAC::GetInstance()->setMAmp(0);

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

	InsData insData;

	insData.mag[0]= 0.0f;
	insData.mag[1]= 0.0f;
	insData.mag[2]= 0.0f;

	while(1){
		for(int32_t j=0;j<3;j++){
			insData.rpsRate[j] = 0.0f;
			insData.mpspsAcl[j] = 0.0f;
		}
		insData.degCTemp = 0.0f;
		insData.magUpdate = false;

		for(int32_t i=0;i<NUM_AVERAGE;i++){
			Sch16t::GetInstance()->waitDReady();
			Sch16t::GetInstance()->readSensorData(rpsRate, mpspsAcl, &degCTemp);
			for(int32_t j=0;j<3;j++){
				insData.rpsRate[j] += rpsRate[j];
				insData.mpspsAcl[j] += mpspsAcl[j];
			}
			insData.degCTemp += degCTemp;

			if(BM1422::GetInstance()->isDReady()){
				BM1422::GetInstance()->readSensorData(mag);
				insData.magUpdate = true;
				for(int32_t j=0;j<3;j++){
					insData.mag[j] = mag[j];
				}
			}
		}

		for(int32_t j=0;j<3;j++){
			insData.rpsRate[j] /= NUM_AVERAGE;
			insData.mpspsAcl[j] /= NUM_AVERAGE;
		}
		insData.degCTemp /= NUM_AVERAGE;

		xQueueSend(insQueue,&insData,0);
	}
}

InsData EkfSensorManagement::getInsData(portTickType waitTime){
	InsData insData;
	xQueueReceive(insQueue,&insData,waitTime);
	return insData;
}

void prvEkfSensorManagementTaskEntry(const void *pvParameters){
	EkfSensorManagement::GetInstance()->EkfSensorManagementTask();
}



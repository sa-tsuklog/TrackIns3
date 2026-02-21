/*
 * BM1422.h
 *
 *  Created on: May 31, 2025
 *      Author: sa
 */

#pragma once

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include "stdint.h"
#include "i2c.h"

class BM1422 {
	// Singleton pattern definition
private:
	BM1422();
	BM1422(const BM1422& rhs);
	BM1422& operator=(const BM1422& rhs);
	virtual ~BM1422() {}
public:
	static BM1422* GetInstance() {
		static BM1422 instance;
		return &instance;
	}

	// Class definition
private:
	static const int8_t DEV_ADDRESS = 0x0E << 1;
	I2C_HandleTypeDef* hi2c;
	SemaphoreHandle_t rwCompleteSem;

	static constexpr float MAG_OFFSET[3] ={
			-0.10753708,
			-0.1085721,
			-0.15320915
	};
	static constexpr float MAG_OFFSET_GAIN = 0.19/2;
	static constexpr float MAG_SCALE = 1/0.140;	//uT単位から+-1にスケール

	void read(uint8_t regAddress, uint8_t* data, uint8_t size);
	void writeSingle(uint8_t regAddress,uint8_t data);
	void write16b(uint8_t regAddress, uint16_t data);
public:
	void i2c1DmaRxCompleteIrqHandle();
	void init();
	bool isDReady();
	void readSensorData(float mag[3]);
	void test();
};

void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *hi2c);

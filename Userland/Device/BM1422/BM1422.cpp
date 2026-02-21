/*
 * BM1422.cpp
 *
 *  Created on: May 31, 2025
 *      Author: sa
 */

#include "BM1422.h"
#include "i2c.h"
#include "main.h"
#include "stdio.h"


BM1422::BM1422(){
	hi2c = &hi2c1;
	rwCompleteSem = xSemaphoreCreateBinary();
}

void BM1422::read(uint8_t regAddress, uint8_t* data, uint8_t size){
	HAL_I2C_Mem_Read_DMA(hi2c, DEV_ADDRESS, regAddress, 1, data, size);
	xSemaphoreTake(rwCompleteSem,portMAX_DELAY);
}

void BM1422::writeSingle(uint8_t regAddress,uint8_t data){
//	HAL_I2C_Mem_Write_DMA(hi2c, DEV_ADDRESS, regAddress, 1, &data, 1);
	HAL_I2C_Mem_Write(hi2c, DEV_ADDRESS, regAddress, 1, &data, 1, 100);
//	xSemaphoreTake(rwCompleteSem,portMAX_DELAY);
}

void BM1422::write16b(uint8_t regAddress,uint16_t data){
	uint8_t buf[2];
	buf[0] = data >> 8;
	buf[1] = data & 0xFF;
	HAL_I2C_Mem_Write_DMA(hi2c, DEV_ADDRESS, regAddress, 1, buf, 2);
	xSemaphoreTake(rwCompleteSem,portMAX_DELAY);
}

void BM1422::init(){
	writeSingle(0x1B,0x68);//Control Setting1
	vTaskDelay(10);
	writeSingle(0x1B,0xC8);//Control Setting1
	writeSingle(0x5C,0x00);//Control Setting4
	writeSingle(0x5D,0x00);//Control Setting4
	writeSingle(0x1C,0x0C);//Control Setting2
//	int16_t offsetX = static_cast<int16_t>(-MAG_OFFSET[0] * 0x2000);
//	int16_t offsetY = static_cast<int16_t>(-MAG_OFFSET[1] * 0x2000);
//	int16_t offsetZ = static_cast<int16_t>(-MAG_OFFSET[2] * 0x2000);
	writeSingle(0x1D,0x40);//Control Setting3
}

bool BM1422::isDReady(){
	return HAL_GPIO_ReadPin(BM1422_DRDY_GPIO_Port, BM1422_DRDY_Pin);
}

void BM1422::readSensorData(float mag[3]){
	uint8_t buf[6];
	read(0x10,buf,6);

	int16_t rawMag0 = buf[1] << 8 | buf[0];
	int16_t rawMag1 = buf[3] << 8 | buf[2];
	int16_t rawMag2 = buf[5] << 8 | buf[4];

	if(rawMag0 & 0x2000){
		rawMag0 |= 0xC000;
	}
	if(rawMag1 & 0x2000){
		rawMag1 |= 0xC000;
	}
	if(rawMag2 & 0x2000){
		rawMag2 |= 0xC000;
	}

	mag[0] = (float(rawMag1)/0x2000 - MAG_OFFSET[1]) * MAG_SCALE;
	mag[1] = (float(rawMag0)/0x2000 - MAG_OFFSET[0]) * MAG_SCALE;
	mag[2] =-(float(rawMag2)/0x2000 - MAG_OFFSET[2]) * MAG_SCALE;
}

void BM1422::test(){
	uint8_t wia = 0xFF;
	read(0x0F,&wia,1);
	printf("WAI: 0x%x\n",wia);

}

void BM1422::i2c1DmaRxCompleteIrqHandle(){
	BaseType_t higherPriorityTaskWoken;
	xSemaphoreGiveFromISR(rwCompleteSem,&higherPriorityTaskWoken);
	portYIELD_FROM_ISR(higherPriorityTaskWoken);
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c){
	BM1422::GetInstance()->i2c1DmaRxCompleteIrqHandle();
}

void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c){
	BM1422::GetInstance()->i2c1DmaRxCompleteIrqHandle();
}

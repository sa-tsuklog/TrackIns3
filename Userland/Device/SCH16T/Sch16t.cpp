/*
 * Sch16t.cpp
 *
 *  Created on: May 18, 2025
 *      Author: sa
 */

#include "Sch16t.h"
#include "spi.h"
#include "main.h"
#include "stdio.h"
#include "FreeRTOS.h"
#include "task.h"
#include "math.h"

constexpr uint8_t Sch16t::CRC8_LUT[];

Sch16t::Sch16t(){
	hspi = &hspi1;
	HAL_GPIO_WritePin(SCH16T_RSTN_GPIO_Port,SCH16T_RSTN_Pin,GPIO_PIN_SET);
	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_SET);
	rwCompleteSem = xSemaphoreCreateBinary();
	drdySem = xSemaphoreCreateBinary();


	constructWriteBuf(&writeBufForSensorRead[0], 0x000A, 0, false);
	constructWriteBuf(&writeBufForSensorRead[6], 0x000B, 0, false);
	constructWriteBuf(&writeBufForSensorRead[12], 0x000C, 0, false);
	constructWriteBuf(&writeBufForSensorRead[18], 0x000D, 0, false);
	constructWriteBuf(&writeBufForSensorRead[24], 0x000E, 0, false);
	constructWriteBuf(&writeBufForSensorRead[30], 0x000F, 0, false);
	constructWriteBuf(&writeBufForSensorRead[36], 0x0010, 0, false);
	constructWriteBuf(&writeBufForSensorRead[42], 0x0037, 0, false);
}

uint8_t Sch16t::crc8_40b(const uint8_t* data){
	uint8_t crc = CRC_INITIAL;
	for(int32_t i=0;i<5;i++){
		crc = CRC8_LUT[crc ^ data[i]];
	}
	return crc;
}

void Sch16t::constructWriteBuf(uint8_t* writeBuf,uint16_t targetAddress, uint32_t data, bool isWrite){
	//write data
	//[0] [7:0] = TA[9:2]
	//[1] [7:6] = TA[1:0]
	//      [5] = RW
	//      [4] = 0
	//      [3] = FT(1 in 48 bit mode)
	//    [2:0] = AE[7:5](reserved)
	//[2] [7:4] = AE[7:5](reserved)
	//    [3:0] = data[19:16]
	//[3] [7:0] = data[15:8]
	//[4] [7:0] = data[7:0]
	//[5] [7:0] = CRC8

	//read data
	//[0]   [7] = D
	//    [6:0] = SA[9:3]
	//[1] [7:5] = SA[2:0]
	//      [4] = IDS
	//      [3] = CE
	//    [2:1] = S1
	//      [0] = DCNT[3]
	//[2] [7:5] = DCNT[2:0]
	//      [4] = reserved
	//    [3:0] = DATA[19:16]
	//[3] [7:0] = DATA[15:8]
	//[4] [7:0] = DATA[7:0]
	//[5] [7:0] = CRC8

	writeBuf[0] = targetAddress >> 2;
	writeBuf[1] = (targetAddress & 0x03) << 6 | isWrite<<5 | 1<<3;
	writeBuf[2] = (data>>16) & 0x0F;
	writeBuf[3] = (data>>8) & 0xFF;
	writeBuf[4] = data & 0xFF;
	writeBuf[5] = crc8_40b(writeBuf);
}

uint32_t Sch16t::read48(uint16_t targetAddress){
	uint8_t writeBuf[6];
	uint8_t readBuf[6];

	constructWriteBuf(writeBuf, targetAddress, 0, false);

	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_RESET);
	HAL_SPI_TransmitReceive_DMA(hspi, writeBuf, readBuf, 6);
	xSemaphoreTake(rwCompleteSem,portMAX_DELAY);
	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_SET);

	constructWriteBuf(writeBuf, 0x37, 0, false);

	for(int i=0;i<12;i++){
		readBuf[i] = 0;
	}

	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_RESET);
	HAL_SPI_TransmitReceive_DMA(hspi, writeBuf, readBuf, 6);
	xSemaphoreTake(rwCompleteSem,portMAX_DELAY);
	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_SET);

	uint32_t ret = ((readBuf[2]&0x0F)<<16) | (readBuf[3]<<8) | (readBuf[4]);
	return ret;
}

void Sch16t::write48(uint16_t targetAddress,uint32_t data){
	uint8_t writeBuf[6];
	uint8_t readBuf[6];

	constructWriteBuf(writeBuf, targetAddress, data, true);

	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_RESET);
	HAL_SPI_TransmitReceive_DMA(hspi, writeBuf, readBuf, 6);
	xSemaphoreTake(rwCompleteSem,portMAX_DELAY);
	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_SET);

	constructWriteBuf(writeBuf, 0x0037, 0, false);

	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_RESET);
	HAL_SPI_TransmitReceive_DMA(hspi, writeBuf, readBuf, 6);
	xSemaphoreTake(rwCompleteSem,portMAX_DELAY);
	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_SET);
}

void Sch16t::reset(bool rst){
	if(rst){
		HAL_GPIO_WritePin(SCH16T_RSTN_GPIO_Port, SCH16T_RSTN_Pin, GPIO_PIN_RESET);
	}else{
		HAL_GPIO_WritePin(SCH16T_RSTN_GPIO_Port, SCH16T_RSTN_Pin, GPIO_PIN_SET);
	}
}

void Sch16t::init(){
	write48(0x0028,0x1324);//CTRL_RATE
	write48(0x0029,0x1324);//ACC12
	write48(0x002A,0x0000);//ACC3
	write48(0x0025,0x0092);//FILT_RATE
	write48(0x0026,0x0092);//FILT_ACC12
	write48(0x0027,0x0092);//FILT_ACC3
	write48(0x0033,0x202C);//CTRL_USER_IF
	write48(0x0035,0x0001);//CTRL_MODE (EN_SENSOR=1)
	vTaskDelay(215);
	write48(0x0035,0x0003);//(EOI=1)
	vTaskDelay(3);
}

void Sch16t::waitDReady(){
	xSemaphoreTake(drdySem,portMAX_DELAY);
}

void Sch16t::readSensorData(float rpsRate[3],float mpspsAcl[3],float* degCTemp){
	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_RESET);
	HAL_SPI_TransmitReceive_DMA(hspi, &writeBufForSensorRead[0], &readBufForSensorRead[0], 6);
	xSemaphoreTake(rwCompleteSem,portMAX_DELAY);
	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_SET);

	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_RESET);
	HAL_SPI_TransmitReceive_DMA(hspi, &writeBufForSensorRead[6], &readBufForSensorRead[6], 6);
	xSemaphoreTake(rwCompleteSem,portMAX_DELAY);
	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_SET);

	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_RESET);
	HAL_SPI_TransmitReceive_DMA(hspi, &writeBufForSensorRead[12], &readBufForSensorRead[12], 6);
	xSemaphoreTake(rwCompleteSem,portMAX_DELAY);
	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_SET);

	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_RESET);
	HAL_SPI_TransmitReceive_DMA(hspi, &writeBufForSensorRead[18], &readBufForSensorRead[18], 6);
	xSemaphoreTake(rwCompleteSem,portMAX_DELAY);
	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_SET);

	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_RESET);
	HAL_SPI_TransmitReceive_DMA(hspi, &writeBufForSensorRead[24], &readBufForSensorRead[24], 6);
	xSemaphoreTake(rwCompleteSem,portMAX_DELAY);
	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_SET);

	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_RESET);
	HAL_SPI_TransmitReceive_DMA(hspi, &writeBufForSensorRead[30], &readBufForSensorRead[30], 6);
	xSemaphoreTake(rwCompleteSem,portMAX_DELAY);
	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_SET);

	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_RESET);
	HAL_SPI_TransmitReceive_DMA(hspi, &writeBufForSensorRead[36], &readBufForSensorRead[36], 6);
	xSemaphoreTake(rwCompleteSem,portMAX_DELAY);
	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_SET);

	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_RESET);
	HAL_SPI_TransmitReceive_DMA(hspi, &writeBufForSensorRead[42], &readBufForSensorRead[42], 6);
	xSemaphoreTake(rwCompleteSem,portMAX_DELAY);
	HAL_GPIO_WritePin(SPI1_NSS_GPIO_Port,SPI1_NSS_Pin,GPIO_PIN_SET);

//	uint32_t ret = ((readBuf[2]&0x0F)<<16) | (readBuf[3]<<8) | (readBuf[4]);
	int32_t rawRateX = (readBufForSensorRead[8]&0x0F)<<16 | readBufForSensorRead[9]<<8 | readBufForSensorRead[10];
	int32_t rawRateY = (readBufForSensorRead[14]&0x0F)<<16 | readBufForSensorRead[15]<<8 | readBufForSensorRead[16];
	int32_t rawRateZ = (readBufForSensorRead[20]&0x0F)<<16 | readBufForSensorRead[21]<<8 | readBufForSensorRead[22];
	int32_t rawAclX = (readBufForSensorRead[26]&0x0F)<<16 | readBufForSensorRead[27]<<8 | readBufForSensorRead[28];
	int32_t rawAclY = (readBufForSensorRead[32]&0x0F)<<16 | readBufForSensorRead[33]<<8 | readBufForSensorRead[34];
	int32_t rawAclZ = (readBufForSensorRead[38]&0x0F)<<16 | readBufForSensorRead[39]<<8 | readBufForSensorRead[40];
	int32_t rawTemp = (readBufForSensorRead[44]&0x0F)<<16 | readBufForSensorRead[45]<<8 | readBufForSensorRead[46];

	if(rawRateX & 0x80000){
		rawRateX |= 0xFFF00000;
	}
	if(rawRateY & 0x80000){
		rawRateY |= 0xFFF00000;
	}
	if(rawRateZ & 0x80000){
		rawRateZ |= 0xFFF00000;
	}
	if(rawAclX & 0x80000){
		rawAclX |= 0xFFF00000;
	}
	if(rawAclY & 0x80000){
		rawAclY |= 0xFFF00000;
	}
	if(rawAclZ & 0x80000){
		rawAclZ |= 0xFFF00000;
	}
	if(rawTemp & 0x80000){
		rawTemp |= 0xFFF00000;
	}


	rpsRate[0] =-rawRateY / 1600.0 * M_PI/180;
	rpsRate[1] =-rawRateX / 1600.0 * M_PI/180;
	rpsRate[2] =-rawRateZ / 1600.0 * M_PI/180;
	mpspsAcl[0] =-rawAclY / 3200.0;
	mpspsAcl[1] =-rawAclX / 3200.0;
	mpspsAcl[2] =-rawAclZ / 3200.0;
	*degCTemp = (rawTemp >> 4) / 100.0;
}

void Sch16t::test(){
	uint32_t data = read48(0x0028);
	printf("0x%x\n",data);
}

void Sch16t::spi1DmaRxCompleteIrqHandle(){
	BaseType_t higherPriorityTaskWoken;
	xSemaphoreGiveFromISR(rwCompleteSem,&higherPriorityTaskWoken);
	portYIELD_FROM_ISR(higherPriorityTaskWoken);
}

void Sch16t::drdyIrqHandle(){
	BaseType_t higherPriorityTaskWoken;
	xSemaphoreGiveFromISR(drdySem,&higherPriorityTaskWoken);
	portYIELD_FROM_ISR(higherPriorityTaskWoken);
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi){
	Sch16t::GetInstance()->spi1DmaRxCompleteIrqHandle();
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
	Sch16t::GetInstance()->drdyIrqHandle();
}

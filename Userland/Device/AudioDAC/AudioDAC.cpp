/*
 * DAC.cpp
 *
 *  Created on: Dec 29, 2025
 *      Author: sa
 */
#include <Device/AudioDAC/AudioDAC.h>
#include "stm32f4xx.h"
#include "dac.h"
#include "tim.h"
#include "math.h"
#include "main.h"

AudioDAC::AudioDAC(){
	HAL_TIM_Base_Stop(&htim6);
	DAC_ChannelConfTypeDef dacConfig;
	dacConfig.DAC_Trigger = DAC_TRIGGER_T6_TRGO;
	dacConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
	HAL_DAC_ConfigChannel(&hdac, &dacConfig, DAC_CHANNEL_1);
	HAL_DAC_Start_DMA(&hdac, DAC_CHANNEL_1, (uint32_t*)buf, BUFFER_LENGTH, DAC_ALIGN_12B_R);
}

void AudioDAC::setValue(uint16_t val){
	HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, val);
}

void AudioDAC::startDAC(bool start){
	if(start){
		HAL_TIM_Base_Start(&htim6);
	}else{
		HAL_TIM_Base_Stop(&htim6);
	}
}

uint16_t* AudioDAC::getBuf(){
	return buf;
}

int32_t AudioDAC::getBufferLength(){
	return BUFFER_LENGTH;
}

void AudioDAC::setMAmp(bool enable){
	if(enable){
		HAL_GPIO_WritePin(PCM2912_MAMP_GPIO_Port, PCM2912_MAMP_Pin, GPIO_PIN_SET);
	}else{
		HAL_GPIO_WritePin(PCM2912_MAMP_GPIO_Port, PCM2912_MAMP_Pin, GPIO_PIN_RESET);
	}
}

void AudioDAC::setMMute(bool enable){
	if(enable){
		HAL_GPIO_WritePin(PCM2912_MMUTE_GPIO_Port, PCM2912_MMUTE_Pin, GPIO_PIN_SET);
	}else{
		HAL_GPIO_WritePin(PCM2912_MMUTE_GPIO_Port, PCM2912_MMUTE_Pin, GPIO_PIN_RESET);
	}
}

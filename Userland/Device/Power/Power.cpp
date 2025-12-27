/*
 * Power.cpp
 *
 *  Created on: May 30, 2025
 *      Author: sa
 */

#include "Power.h"
#include "main.h"

Power::Power(){

}

void Power::power1V1On(bool on){
	if(on){
		HAL_GPIO_WritePin(PWR_EN_1V1_EN_GPIO_Port,PWR_EN_1V1_EN_Pin,GPIO_PIN_SET);
	}else{
		HAL_GPIO_WritePin(PWR_EN_1V1_EN_GPIO_Port,PWR_EN_1V1_EN_Pin,GPIO_PIN_RESET);
	}
}

void Power::power3V3AOn(bool on){
	if(on){
		HAL_GPIO_WritePin(PWR_EN_3V3A_GPIO_Port,PWR_EN_3V3A_Pin,GPIO_PIN_SET);
	}else{
		HAL_GPIO_WritePin(PWR_EN_3V3A_GPIO_Port,PWR_EN_3V3A_Pin,GPIO_PIN_RESET);
	}
}

void Power::tusb4020Reset(bool rst){
	if(rst){
		HAL_GPIO_WritePin(TUSB_GRSTZ_GPIO_Port, TUSB_GRSTZ_Pin, GPIO_PIN_RESET);
	}else{
		HAL_GPIO_WritePin(TUSB_GRSTZ_GPIO_Port, TUSB_GRSTZ_Pin, GPIO_PIN_SET);
	}
}

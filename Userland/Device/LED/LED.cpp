/*
 * LED.cpp
 *
 *  Created on: Jun 15, 2025
 *      Author: sa
 */

#include "main.h"
#include "LED.h"

LED::LED(){

}

void LED::setOn(bool on){
	if(on){
		HAL_GPIO_WritePin(LED_GPIO_GPIO_Port,LED_GPIO_Pin,GPIO_PIN_SET);
	}else{
		HAL_GPIO_WritePin(LED_GPIO_GPIO_Port,LED_GPIO_Pin,GPIO_PIN_RESET);
	}
}

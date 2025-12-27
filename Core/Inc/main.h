/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define LED_GPIO_Pin GPIO_PIN_13
#define LED_GPIO_GPIO_Port GPIOC
#define PWR_EN_1V1_EN_Pin GPIO_PIN_3
#define PWR_EN_1V1_EN_GPIO_Port GPIOC
#define SCH16T_DRY_Pin GPIO_PIN_4
#define SCH16T_DRY_GPIO_Port GPIOC
#define SCH16T_DRY_EXTI_IRQn EXTI4_IRQn
#define SCH16T_RSTN_Pin GPIO_PIN_5
#define SCH16T_RSTN_GPIO_Port GPIOC
#define SPI1_NSS_Pin GPIO_PIN_0
#define SPI1_NSS_GPIO_Port GPIOB
#define PWR_EN_3V3A_Pin GPIO_PIN_11
#define PWR_EN_3V3A_GPIO_Port GPIOB
#define ICM_DRDY_Pin GPIO_PIN_6
#define ICM_DRDY_GPIO_Port GPIOC
#define BM1422_DRDY_Pin GPIO_PIN_9
#define BM1422_DRDY_GPIO_Port GPIOC
#define nPCM2912_PLAY_Pin GPIO_PIN_2
#define nPCM2912_PLAY_GPIO_Port GPIOD
#define nPCM2912_REC_Pin GPIO_PIN_3
#define nPCM2912_REC_GPIO_Port GPIOB
#define PCM2912_MMUTE_Pin GPIO_PIN_4
#define PCM2912_MMUTE_GPIO_Port GPIOB
#define nPCM2912_SSPND_Pin GPIO_PIN_5
#define nPCM2912_SSPND_GPIO_Port GPIOB
#define PCM2912_MAMP_Pin GPIO_PIN_8
#define PCM2912_MAMP_GPIO_Port GPIOB
#define TUSB_GRSTZ_Pin GPIO_PIN_9
#define TUSB_GRSTZ_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "App/Ekfilter/EKfilterMain.h"
#include "App/Ekfilter/EkfSensorManagement.h"
#include "Device/Stdout/Stdout.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
typedef StaticTask_t osStaticThreadDef_t;
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for ekfMainTask */
osThreadId_t ekfMainTaskHandle;
uint32_t ekfMainBuffer[ 4096 ];
osStaticThreadDef_t ekfMainControlBlock;
const osThreadAttr_t ekfMainTask_attributes = {
  .name = "ekfMainTask",
  .cb_mem = &ekfMainControlBlock,
  .cb_size = sizeof(ekfMainControlBlock),
  .stack_mem = &ekfMainBuffer[0],
  .stack_size = sizeof(ekfMainBuffer),
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for stdoutTxTask */
osThreadId_t stdoutTxTaskHandle;
uint32_t stdoutTxTaskBuffer[ 128 ];
osStaticThreadDef_t stdoutTxTaskControlBlock;
const osThreadAttr_t stdoutTxTask_attributes = {
  .name = "stdoutTxTask",
  .cb_mem = &stdoutTxTaskControlBlock,
  .cb_size = sizeof(stdoutTxTaskControlBlock),
  .stack_mem = &stdoutTxTaskBuffer[0],
  .stack_size = sizeof(stdoutTxTaskBuffer),
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for ekfSensorTask */
osThreadId_t ekfSensorTaskHandle;
uint32_t ekfSensorTaskBuffer[ 256 ];
osStaticThreadDef_t ekfSensorTaskControlBlock;
const osThreadAttr_t ekfSensorTask_attributes = {
  .name = "ekfSensorTask",
  .cb_mem = &ekfSensorTaskControlBlock,
  .cb_size = sizeof(ekfSensorTaskControlBlock),
  .stack_mem = &ekfSensorTaskBuffer[0],
  .stack_size = sizeof(ekfSensorTaskBuffer),
  .priority = (osPriority_t) osPriorityHigh,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void ekfMainTaskEntry(void *argument);
void stdoutTxTaskEntry(void *argument);
void ekfSensorTaskEntry(void *argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of ekfMainTask */
  ekfMainTaskHandle = osThreadNew(ekfMainTaskEntry, NULL, &ekfMainTask_attributes);

  /* creation of stdoutTxTask */
  stdoutTxTaskHandle = osThreadNew(stdoutTxTaskEntry, NULL, &stdoutTxTask_attributes);

  /* creation of ekfSensorTask */
  ekfSensorTaskHandle = osThreadNew(ekfSensorTaskEntry, NULL, &ekfSensorTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_ekfMainTaskEntry */
/**
  * @brief  Function implementing the ekfMainTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_ekfMainTaskEntry */
void ekfMainTaskEntry(void *argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN ekfMainTaskEntry */
  prvEkfilterMainTaskEntry(NULL);
  /* USER CODE END ekfMainTaskEntry */
}

/* USER CODE BEGIN Header_stdoutTxTaskEntry */
/**
* @brief Function implementing the stdoutTxTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_stdoutTxTaskEntry */
void stdoutTxTaskEntry(void *argument)
{
  /* USER CODE BEGIN stdoutTxTaskEntry */
  /* Infinite loop */
  stdoutTxTask(NULL);
  /* USER CODE END stdoutTxTaskEntry */
}

/* USER CODE BEGIN Header_ekfSensorTaskEntry */
/**
* @brief Function implementing the ekfSensorTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_ekfSensorTaskEntry */
void ekfSensorTaskEntry(void *argument)
{
  /* USER CODE BEGIN ekfSensorTaskEntry */
  /* Infinite loop */
  prvEkfSensorManagementTaskEntry(NULL);
  /* USER CODE END ekfSensorTaskEntry */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */


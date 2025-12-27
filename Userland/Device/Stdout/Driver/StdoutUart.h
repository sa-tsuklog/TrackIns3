/*
 * StdoutUart.h
 *
 *  Created on: 2019/04/27
 *      Author: mail2
 */

#pragma once

#ifdef __cplusplus
#include <Common/Console/StreamReader/Interfaces/StreamReader.h>
#include <Common/Console/StreamWriter/Interfaces/StreamWriter.h>
#include <Device/Stdout/StdoutConfig.h>
#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"

#include "stm32f4xx_hal.h"


class StdoutUart :public StreamReader,public StreamWriter{
  // Singleton pattern definition
private:
  StdoutUart();
  StdoutUart(const StdoutUart& rhs);
  StdoutUart& operator=(const StdoutUart& rhs);
  virtual ~StdoutUart() {}
public:
  static StdoutUart* GetInstance() {
      static StdoutUart instance;
      return &instance;
  }

  // Class definition
private:
  UART_HandleTypeDef* huart;
  SemaphoreHandle_t txCompleteSem;
  xQueueHandle txQueue;
  xQueueHandle rxQueue;

public:
  virtual uint32_t getChar(uint32_t msBlockTime);
  virtual uint32_t getChar();
  virtual void putChar(uint32_t c);
  xQueueHandle getTxQueue(){ return txQueue; }
  //xQueueHandle getTxQueue(){ return NULL;}

  // Task definition
public:
  void prvTxTask(const void *pvParameters);

  void stdoutUartTxDmaIrqHandler();
  void stdoutUartRxIrqHandler();
};



#endif



#ifdef __cplusplus
extern "C"{
#endif
void stdoutUartTxDmaIrqHandlerEntry(DMA_HandleTypeDef* DmaHandle);
void stdoutUartRxIrqHandlerEntry();

#ifdef __cplusplus
}
#endif

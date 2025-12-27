/*
 * StdoutUart.cpp
 *
 *  Created on: 2019/04/27
 *      Author: mail2
 */


#include <Common/Console/Ascii/Ascii.h>
#include <Device/Stdout/Driver/StdoutUart.h>
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#include "usart.h"

//char txDmaBuf[StdoutConfig::TX_BUFFERSIZE] __attribute__ ((section(".RAM_D2"))) __attribute__ ((aligned (4)));
char txDmaBuf[StdoutConfig::TX_BUFFERSIZE] __attribute__ ((aligned (4)));

StdoutUart::StdoutUart(){
  huart = &huart1;
  txQueue = NULL;

  txQueue = xQueueCreate(StdoutConfig::TX_BUFFERSIZE,sizeof(char));
  if(txQueue == NULL){
    while(1){}
  }
  vQueueAddToRegistry(txQueue,"u1tx");

  txCompleteSem = xSemaphoreCreateBinary();
  if(txCompleteSem == NULL){
	  while(1){}
  }

  rxQueue = xQueueCreate(StdoutConfig::RX_BUFFERSIZE,sizeof(char));
  if(rxQueue == NULL){
    while(1){}
  }
  vQueueAddToRegistry(rxQueue,"u1rx");

  huart->Instance->CR1 |= USART_CR1_RXNEIE;
}

void StdoutUart::prvTxTask(const void *pvParameters)
{
  //portTickType xLastWakeTime = xTaskGetTickCount();
  while(1){
    int numTx=0;
    if((numTx = uxQueueMessagesWaiting(txQueue)) != 0 && (huart->gState == HAL_UART_STATE_READY)){
      for(int i=0;i<numTx;i++){
        char c;
        xQueueReceive(txQueue,&c,0);
        txDmaBuf[i] = c;
      }

      HAL_StatusTypeDef result;
      result= HAL_UART_Transmit_DMA(huart,(uint8_t*)txDmaBuf,numTx);
    }else{
      vTaskDelay(10);
    }
  }
}

uint32_t StdoutUart::getChar(uint32_t msBlockTime){
  uint8_t c;
  if(xQueueReceive(rxQueue,&c,msBlockTime) == pdTRUE){
    return c;
  }else{
  }


}

uint32_t StdoutUart::getChar(){
  return getChar(portMAX_DELAY);
}

void StdoutUart::putChar(uint32_t c){
  xQueueSend(txQueue,&c,portMAX_DELAY);
}

void StdoutUart::stdoutUartRxIrqHandler(){
  uint8_t c;
  HAL_UART_Receive(huart,&c,1,1000);
  portBASE_TYPE dummy;
  xQueueSendFromISR(rxQueue,&c,&dummy);
}

void stdoutUartRxIrqHandlerEntry(){
  StdoutUart::GetInstance()->stdoutUartRxIrqHandler();
}

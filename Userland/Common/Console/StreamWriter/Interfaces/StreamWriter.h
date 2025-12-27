/*
 * StreamWriter.cpp
 *
 *  Created on: 2016/06/15
 *      Author: sa
 */

#pragma once

#ifdef __cplusplus
#include "FreeRTOS.h"
#include "queue.h"

class StreamWriter{
public:
	StreamWriter(){};
	virtual ~StreamWriter(){};
	virtual void putChar(uint32_t c) = 0;
	virtual QueueHandle_t getTxQueue() = 0;

};

#endif

#ifdef __cplusplus
extern "C"{
#endif
#ifdef __cplusplus
}
#endif

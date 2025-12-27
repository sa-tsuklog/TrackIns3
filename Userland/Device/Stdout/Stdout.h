/*
 * Stdout.h
 *
 *  Created on: 2014/06/08
 *      Author: sa
 */

#pragma once

#ifdef __cplusplus
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include <Device/Stdout/StdoutConfig.h>
#include <Common/Console/StreamReader/Interfaces/BufferedReader.h>
#include <Common/Console/StreamWriter/Interfaces/StreamWriter.h>



class Stdout {
	// Singleton pattern definition
private:
	Stdout();
	Stdout(const Stdout& rhs);
	Stdout& operator=(const Stdout& rhs);
	virtual ~Stdout();
public:
	static Stdout* GetInstance() {
		static Stdout instance;
		return &instance;
	}

	// Class definition
private:
	TaskHandle_t u1txHandle;
	
	
	StreamReader* escReader;
	BufferedReader* reader;
	StreamWriter* writer;
public:
	
	uint8_t* readLine();
	uint32_t getChar(uint32_t msBlockTime);
	uint32_t getChar();
	xQueueHandle getTxQueue();
	void putChar(uint8_t c);
	void setEcho(int newValue);
	void func();
};

#endif



#ifdef __cplusplus
extern "C"{
#endif
void stdoutTxTask(const void* pvParameters);

#ifdef __cplusplus
}
#endif

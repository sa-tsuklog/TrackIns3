/*
 * Stdout.cpp
 *
 *  Created on: 2014/06/08
 *      Author: sa
 */

#include <Common/Console/StreamReader/EditableLineReader.h>
#include <Common/Console/StreamReader/Wrapper/EscapeSequenceReader.h>
#include <Device/Stdout/Driver/StdoutUart.h>
#include <Device/Stdout/Stdout.h>
#include <Device/Stdout/StdoutConfig.h>

Stdout::Stdout(){
	u1txHandle = NULL;

	writer = StdoutUart::GetInstance();
	StreamReader* hwReader = StdoutUart::GetInstance();
	this->escReader = new EscapeSequenceReader(hwReader);
	if(escReader == NULL){
		while(1){}
	}
	setvbuf(stdout,NULL,_IOLBF,256);
	reader = new EditableLineReader(escReader,StdoutConfig::LINE_BUF_SIZE,StdoutConfig::COMMAND_LOG_DEPTH,stdout);
	if(reader == NULL){
		while(1){}
	}
}

Stdout::~Stdout(){
	delete escReader;
	delete reader;
}

uint32_t Stdout::getChar(uint32_t msBlockTime){
	return reader->getChar(msBlockTime);
}

uint32_t Stdout::getChar(){
	return reader->getChar();
}

uint8_t* Stdout::readLine(){
	return reader->readLine();
}

xQueueHandle Stdout::getTxQueue(){
	return writer->getTxQueue();
}

void Stdout::putChar(uint8_t c){
	writer->putChar(c);
}

void Stdout::setEcho(int newValue){
	reader->setEcho(newValue);
}

void Stdout::func(){
  return;
}

void stdoutTxTask(const void* pvParameters){
  Stdout::GetInstance();
  StdoutUart::GetInstance()->prvTxTask(pvParameters);
}

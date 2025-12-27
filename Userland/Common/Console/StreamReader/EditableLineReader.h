/*
 * EditableLineReader.h
 *
 *  Created on: 2016/06/16
 *      Author: sa
 */

#ifndef EDITABLELINEREADER_H_
#define EDITABLELINEREADER_H_

#include <Common/Console/Command/Command.h>
#include <Common/Console/StreamReader/Interfaces/BufferedReader.h>
#include <Common/Console/StreamReader/Interfaces/StreamReader.h>
#include <Common/Console/StreamReader/lib/CommandLog.h>
#include "stdio.h"

class EditableLineReader:public BufferedReader{
private:
	StreamReader* reader;
	command_t* commandList;
	CommandLog commandLog;
	uint8_t* lineBuf;
	uint32_t lineLength;
	
	FILE* echoFp;
	
	int appendCharToLine(char c,int* ioLineBufCursor,int* ioLineBufEnd);
	void printArrowLeft();
	void printArrowRight();
	void printLineClear();
	void printNumberDititInAscii(uint32_t num);
	void printNumberInAscii(uint32_t num);
	void printMoveCursorTo(uint32_t cursorPos);
	int handleTab(int* ioLineBufCursor,int* ioLineBufEnd);
	void handleDoubleTab(int lineBufCursor,int lineBufEnd);
	void setCommandList(command_t* commandList);
public:
	EditableLineReader(StreamReader* reader,uint32_t lineLength,uint32_t logDepth,FILE* echoFp);
	~EditableLineReader();
	
	uint32_t getChar(uint32_t msBlockTime);
	uint32_t getChar();
	uint8_t* readLine(uint32_t msBlockTime);
	uint8_t* readLine();
};

#endif /* EDITABLELINEREADER_H_ */

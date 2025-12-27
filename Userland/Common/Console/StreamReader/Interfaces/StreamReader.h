/*
 * StreamReader.h
 *
 *  Created on: 2016/06/15
 *      Author: sa
 */

#pragma once

#ifdef __cplusplus
#include "stdint.h"

class StreamReader{
public:
	StreamReader(){};
	virtual ~StreamReader(){};
	virtual uint32_t getChar(uint32_t msBlockTime) = 0;
	virtual uint32_t getChar() = 0;
};

#endif

#ifdef __cplusplus
extern "C"{
#endif
#ifdef __cplusplus
}
#endif

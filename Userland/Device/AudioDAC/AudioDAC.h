/*
 * DAC.h
 *
 *  Created on: Dec 29, 2025
 *      Author: sa
 */

#pragma once

#include "stdint.h"

class AudioDAC {
	// Singleton pattern definition
private:
	AudioDAC();
	AudioDAC(const AudioDAC& rhs);
	AudioDAC& operator=(const AudioDAC& rhs);
	virtual ~AudioDAC() {}
public:
	static AudioDAC* GetInstance() {
		static AudioDAC instance;
		return &instance;
	}

	// Class definition
private:
	static const int32_t BUFFER_LENGTH = 192;
	uint16_t buf[BUFFER_LENGTH];
public:
	void setValue(uint16_t val);
	void startDAC(bool start);
	uint16_t* getBuf();
	int32_t getBufferLength();

	void setMAmp(bool enable);
	void setMMute(bool enable);
};

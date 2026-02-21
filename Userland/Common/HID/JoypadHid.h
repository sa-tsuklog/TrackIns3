/*
 * JoypadHid.h
 *
 *  Created on: Feb 12, 2026
 *      Author: sa
 */

#pragma once

#pragma pack(1)
struct joypadHID_t{
	uint8_t reportId;
	uint64_t buttons;
	uint16_t axisX;
	uint16_t axisY;
	uint16_t axisZ;
	uint16_t axisRx;
	uint16_t axisRy;
	uint16_t axisRz;
};

#pragma pack()

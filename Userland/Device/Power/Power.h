/*
 * Power.h
 *
 *  Created on: May 30, 2025
 *      Author: sa
 */

#pragma once

class Power {
	// Singleton pattern definition
private:
	Power();
	Power(const Power& rhs);
	Power& operator=(const Power& rhs);
	virtual ~Power() {}
public:
	static Power* GetInstance() {
		static Power instance;
		return &instance;
	}

	// Class definition
private:
public:
	void power1V1On(bool on);
	void power3V3AOn(bool on);
	void tusb4020Reset(bool rst);
};

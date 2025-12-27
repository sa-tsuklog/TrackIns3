/*
 * LED.h
 *
 *  Created on: Jun 15, 2025
 *      Author: sa
 */

#pragma once

class LED {
	// Singleton pattern definition
private:
	LED();
	LED(const LED& rhs);
	LED& operator=(const LED& rhs);
	virtual ~LED() {}
public:
	static LED* GetInstance() {
		static LED instance;
		return &instance;
	}

	// Class definition
private:
public:
	void setOn(bool on);
};

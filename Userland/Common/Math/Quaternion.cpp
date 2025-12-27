/*
 * Quaternion.cpp
 *
 *  Created on: May 1, 2025
 *      Author: sa
 */

#include "Quaternion.h"
#include "math.h"
#include "stdio.h"


template <>
float Quaternion<float>::sqrtt(float a){
	return sqrtf(a);
}

template <>
float Quaternion<float>::sint(float a){
	return sinf(a);
}

template <>
float Quaternion<float>::cost(float a){
	return cosf(a);
}

template <>
float Quaternion<float>::tant(float a){
	return tanf(a);
}
template <>
float Quaternion<float>::asint(float a){
	return asinf(a);
}

template <>
float Quaternion<float>::acost(float a){
	return acosf(a);
}

template <>
float Quaternion<float>::atan2t(float a, float b){
	return atan2f(a,b);
}

template <>
void Quaternion<float>::print() const{
	printf("%.3f,\t%.3f,\t%.3f,\t%.3f\n",this->w,this->x,this->y,this->z);
}

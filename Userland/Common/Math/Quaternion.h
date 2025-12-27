/*
 * Quaternion.h
 *
 *  Created on: May 1, 2025
 *      Author: sa
 */

#pragma once

#include "math.h"
#include "Eigen/Eigen/Eigen"

template <typename T = double>
class Quaternion{
private:
	static T sqrtt(T a);
	static T sint(T a);
	static T cost(T a);
	static T tant(T a);
	static T asint(T a);
	static T acost(T a);
	static T atan2t(T a, T b);

public:
	T w,x,y,z;
    Quaternion();
    Quaternion(T w, T x, T y, T z);
    Quaternion(const Quaternion& orig);
    static Quaternion fromEuler(T radRoll, T radPitch, T radHeading);
    static Quaternion fromRotationMatrix(Eigen::Matrix<T,3,3> m);
    ~Quaternion();
    Quaternion clone() const;
    Quaternion add(const Quaternion& q1) const;
    Quaternion sub(const Quaternion& q1) const;
    Quaternion mul(const Quaternion& q1) const;
    Quaternion mul(T a) const;
    Quaternion con() const;
    T abs() const;
    T normalize();
    Quaternion normalized() const;
    T norm() const;
    Quaternion rotate(const Quaternion& vect) const;
    T getRadRoll() const;
    T getRadPitch() const;
    T getRadHeading() const;
    void getRadRollPitchHeading(T* roll, T* pitch, T* heading) const;
    T getRadSlant() const;
    T vectDot(const Quaternion& vect) const;
    Quaternion vectCross(const Quaternion& vect) const;
    void print() const;
    void printDegRollPitchHeading() const;

    friend Quaternion operator+(const Quaternion &q0, const Quaternion & q1){return q0.add(q1);};
    friend Quaternion operator-(const Quaternion &q0, const Quaternion & q1){return q0.sub(q1);};
    friend Quaternion operator*(const Quaternion &q0, const Quaternion & q1){return q0.mul(q1);};
    friend Quaternion operator*(const Quaternion&q0, T a){return q0.mul(a);};
    friend Quaternion operator*(T a, const Quaternion&q0){return q0.mul(a);};
    friend Quaternion operator/(const Quaternion&q0, T a){return q0.mul(1.0/a);};

    Eigen::Matrix<T,3,3> toRotationMatix();
};

template <typename T>
T Quaternion<T>::sqrtt(T a){
	return sqrt(a);
}

template <typename T>
T Quaternion<T>::sint(T a){
	return sin(a);
}

template <typename T>
T Quaternion<T>::cost(T a){
	return cos(a);
}

template <typename T>
T Quaternion<T>::tant(T a){
	return tan(a);
}
template <typename T>
T Quaternion<T>::asint(T a){
	return asin(a);
}

template <typename T>
T Quaternion<T>::acost(T a){
	return acos(a);
}

template <typename T>
T Quaternion<T>::atan2t(T a, T b){
	return atan2(a,b);
}

template <typename T>
Quaternion<T>::Quaternion() {
    this->w = this->x = this->y = this->z = 0;
}

template <typename T>
Quaternion<T>::Quaternion(T w, T x, T y, T z) {
    this->w = w;
    this->x = x;
    this->y = y;
    this->z = z;
}

template <typename T>
Quaternion<T>::Quaternion(const Quaternion<T>& orig){
	this->w = orig.w;
	this->x = orig.x;
	this->y = orig.y;
	this->z = orig.z;
}

template <typename T>
Quaternion<T> Quaternion<T>::fromEuler(T radRoll, T radPitch, T radHeading){
	T w,x,y,z;
	w = sint(radRoll/2)*sint(radPitch/2)*sint(radHeading/2) + cost(radRoll/2)*cost(radPitch/2)*cost(radHeading/2);
	x = sint(radRoll/2)*cost(radPitch/2)*cost(radHeading/2) - cost(radRoll/2)*sint(radPitch/2)*sint(radHeading/2);
	y = sint(radRoll/2)*cost(radPitch/2)*sint(radHeading/2) + cost(radRoll/2)*sint(radPitch/2)*cost(radHeading/2);
	z =-sint(radRoll/2)*sint(radPitch/2)*cost(radHeading/2) + cost(radRoll/2)*cost(radPitch/2)*sint(radHeading/2);

	return Quaternion<T>(w,x,y,z);
}

template <typename T>
Quaternion<T> Quaternion<T>::fromRotationMatrix(Eigen::Matrix<T,3,3> m){
	T qw4_2 =  m(0,0) + m(1,1) + m(2,2) + 1;
	T qx4_2 =  m(0,0) - m(1,1) - m(2,2) + 1;
	T qy4_2 = -m(0,0) + m(1,1) - m(2,2) + 1;
	T qz4_2 = -m(0,0) - m(1,1) + m(2,2) + 1;

	printf("%.3lf, %.3lf, %.3lf, %.3lf\n",qw4_2,qx4_2,qy4_2,qz4_2);

	T max_wx = qw4_2 > qx4_2 ? qw4_2:qx4_2;
	int32_t mode_wx = qw4_2 > qx4_2 ? 0 : 1;
	T max_yz = qy4_2 > qz4_2 ? qy4_2: qz4_2;
	int32_t mode_yz = qy4_2 > qz4_2 ? 2 : 3;
	int32_t mode = max_wx > max_yz ? mode_wx : mode_yz;

	T w,x,y,z;
	printf("mode = %d\n",mode);
	if(mode == 0){
		T qw4 = 2*sqrtt(qw4_2);
		w = qw4 / 4;
		x = (m(2,1) - m(1,2))/qw4;
		y = (m(0,2) - m(2,0))/qw4;
		z = (m(1,0) - m(0,1))/qw4;
	}else if(mode == 1){
		T qx4 = 2 * sqrtt(qx4_2);
		w = (m(2,1) - m(1,2)) / qx4;
		x = qx4/4;
		y = (m(1,0) + m(0,1))/qx4;
		z = (m(0,2) + m(2,0))/qx4;

	}else if(mode == 2){
		T qy4 = 2 * sqrtt(qy4_2);
		w = (m(0,2) - m(2,0))/qy4;
		x = (m(1,0) + m(0,1))/qy4;
		y = qy4 / 4;
		z = (m(2,1) + m(1,2))/qy4;
	}else{
		T qz4 = 2 * sqrtt(qz4_2);
		w = (m(1,0) - m(0,1))/qz4;
		x = (m(0,2) + m(2,0))/qz4;
		y = (m(2,1) + m(1,2))/qz4;
		z = qz4/4;
	}

	if(w >= 0){
		return Quaternion<T>(w,x,y,z);
	}else{
		return Quaternion<T>(-w,-x,-y,-z);
	}

}

template <typename T>
Quaternion<T>::~Quaternion() {
}

template <typename T>
Quaternion<T> Quaternion<T>::clone() const{
	return Quaternion<T>(this->w, this->x, this->y, this->z);
}

template <typename T>
Quaternion<T> Quaternion<T>::add(const Quaternion<T>& q1) const{
    return Quaternion<T>(this->w + q1.w, this->x + q1.x, this->y + q1.y, this->z + q1.z);
}

template <typename T>
Quaternion<T> Quaternion<T>::sub(const Quaternion<T>& q1) const{
	return Quaternion<T>(this->w - q1.w, this->x - q1.x, this->y - q1.y, this->z - q1.z);
}

template <typename T>
Quaternion<T> Quaternion<T>::mul(const Quaternion<T>& q1) const{
    T w,x,y,z;

    w = this->w * q1.w - this->x * q1.x - this->y * q1.y - this->z * q1.z;
    x = this->w * q1.x + this->x * q1.w + this->y * q1.z - this->z * q1.y;
    y = this->w * q1.y - this->x * q1.z + this->y * q1.w + this->z * q1.x;
    z = this->w * q1.z + this->x * q1.y - this->y * q1.x + this->z * q1.w;

    return Quaternion<T>(w,x,y,z);
}

template <typename T>
Quaternion<T> Quaternion<T>::mul(T a) const{
	return Quaternion<T>(this->w*a, this->x*a, this->y*a, this->z*a);
}

template <typename T>
Quaternion<T> Quaternion<T>::con() const{
	return Quaternion<T>(this->w, -this->x, -this->y, -this->z);
}

template <typename T>
T Quaternion<T>::abs() const{
	return sqrtt(this->w*this->w + this->x*this->x + this->y*this->y + this->z*this->z);
}

template <typename T>
T Quaternion<T>::norm() const{
	return abs();
}

template <typename T>
T Quaternion<T>::normalize(){
	T tNorm = norm();
	this->w/=tNorm;
	this->x/=tNorm;
	this->y/=tNorm;
	this->z/=tNorm;

	return tNorm;
}

template <typename T>
Quaternion<T> Quaternion<T>::normalized() const{
	T tNorm = norm();
	return Quaternion(this->w/tNorm,this->x/tNorm,this->y/tNorm,this->z/tNorm);
}

template <typename T>
Quaternion<T> Quaternion<T>::rotate(const Quaternion<T>& vect) const{
	return this->mul(vect).mul(this->con());
}

template <typename T>
T Quaternion<T>::getRadRoll() const{
	return atan2t(2*y*z + 2*x*w,2*w*w + 2*z*z -1);
}

template <typename T>
T Quaternion<T>::getRadPitch() const{
	T val = -(2*x*z - 2*y*w);
	if(val < -1.0){
		return -M_PI/2;
	}else if(val > 1.0){
		return M_PI/2;
	}else{
		return asint(val);
	}
}

template <typename T>
T Quaternion<T>::getRadHeading() const{
	return atan2t(2*x*y+2*z*w,2*w*w+2*x*x-1);
}



template <typename T>
void Quaternion<T>::getRadRollPitchHeading(T* roll, T* pitch, T* heading) const{
	*roll = getRadRoll();
	*pitch = getRadPitch();
	*heading = getRadHeading();
}

template <typename T>
T Quaternion<T>::getRadSlant() const{
	T radHeading = this->getRadHeading();

	Quaternion<T> tmpQ1 = Quaternion<T>(cos(-radHeading / 2), 0.0, 0.0, sin(-radHeading / 2));
	tmpQ1 = tmpQ1.mul(&this);

	return 2 * acost(tmpQ1.w);
}

template <typename T>
T Quaternion<T>::vectDot(const Quaternion<T>& vect) const{
	return this->x * vect.x + this->y * vect.y + this->z * vect.z;
}

template <typename T>
Quaternion<T> Quaternion<T>::vectCross(const Quaternion<T>& vect) const{
    T x, y, z;
    x = this->y * vect.z - this->z * vect.y;
    y = this->z * vect.x - this->x * vect.z;
    z = this->x * vect.y - this->y * vect.x;

    return Quaternion<T>(0, x,y,z);
}

template <typename T>
void Quaternion<T>::print() const{
	printf("%.3lf,\t%.3lf,\t%.3lf,\t%.3lf\n",this->w,this->x,this->y,this->z);
}

template <typename T>
void Quaternion<T>::printDegRollPitchHeading() const{
	T radRoll,radPitch,radHeading;
	getRadRollPitchHeading(&radRoll,&radPitch,&radHeading);

	printf("%.3lf, %.3lf, %.3lf[deg]\n",radRoll*180/M_PI,radPitch*180/M_PI,radHeading*180/M_PI);
}

template <typename T>
Eigen::Matrix<T,3,3> Quaternion<T>::toRotationMatix(){
	Eigen::Matrix<T,3,3> m;
	m(0,0) = 2*w*w + 2*x*x - 1;
	m(0,1) = 2*x*y - 2*z*w;
	m(0,2) = 2*x*z + 2*y*w;
	m(1,0) = 2*x*y + 2*z*w;
	m(1,1) = 2*w*w + 2*y*y - 1;
	m(1,2) = 2*y*z - 2*x*w;
	m(2,0) = 2*x*z - 2*y*w;
	m(2,1) = 2*y*z + 2*x*w;
	m(2,2) = 2*w*w + 2*z*z -1;

	return m;
}

















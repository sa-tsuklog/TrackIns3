/*
 * myFileHandle.h
 *
 *  Created on: 2014/05/28
 *      Author: sa
 */

#ifndef MYFILEHANDLE_H_
#define MYFILEHANDLE_H_

#include "stdio.h"

#ifdef __cplusplus
 extern "C" {
#endif

#define MAX_FILEHANDLE_NUM 4
#define FILEHANDLE_OFFSET 10
#define BLOCKING_STDOUT "/blockingStdout"

int myRead (int file, char * ptr, int len);
int myLseek (int file, int ptr, int dir);
int myWrite (int file, char * ptr, int len);
int mySync(int file);
int myOpen(const char *path,int mode);
int myClose (int file);

int initFatFs();
int myFsync(FILE* fp);

#ifdef __cplusplus
}
#endif

#endif /* MYFILEHANDLE_H_ */

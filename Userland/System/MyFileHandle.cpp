/*
 * myFileHandle.c
 *
 *  Created on: 2014/05/28
 *      Author: sa
 */
#include <Device/Stdout/Stdout.h>
#include <fcntl.h>
#include <System/MyFileHandle.h>

#include "string.h"

#ifdef __cplusplus
 extern "C" {
#endif

//file handle
//1-2 :stdin,stdout,stderr
//3-9 :mapped to usart.
//10- :mapped to sdcard.


int fileHandleInUse[MAX_FILEHANDLE_NUM];

/***************************************************************************/

int myRead (int file, char * ptr, int len)
{
	return 0;
}

/***************************************************************************/

int myLseek (int file, int ptr, int dir)
{
	return 0;
}

/***************************************************************************/

int myWrite (int file, char * ptr, int len)
{
	unsigned int ret=0;
	if(file == 1){
	  if(Stdout::GetInstance()->getTxQueue() != NULL){
	    for(int i=0;i<len;i++){
           if(xQueueSendToBackFromISR(Stdout::GetInstance()->getTxQueue(),&ptr[i],(BaseType_t *)pdFALSE)!=pdPASS){
             ret--;
           }else{
           }
         }
       }
	}else if(file == 2){//stdout
	  ret = len;
	}else if(file == 3){
	}else if(file == 4){
	}else if(file == 5 || file == 6 || file ==7 || file == 8){//LOGGER_CH0-3
		//Logger::GetInstance()->appendLog(file-5,ptr,len);
	}else if(file == 9){//blocking stdout
		ret = len;
		if(Stdout::GetInstance()->getTxQueue() != NULL){
			for(int i=0;i<len;i++){
				if(xQueueSendToBack(Stdout::GetInstance()->getTxQueue(),&ptr[i],portMAX_DELAY)!=pdPASS){
					ret--;
				}else{
				}
			}
		}
	}
	
	return ret;
}

int mySync(int file){
	return 0;
}

int initFatFs(){
	return 0;
}

int myOpen(const char *path,int mode){
	if(strncmp(path,BLOCKING_STDOUT,strlen(BLOCKING_STDOUT))==0){
		return 9;
	}
	
	return -1;
}

/***************************************************************************/

int myClose (int file)
{
	if(file < FILEHANDLE_OFFSET || FILEHANDLE_OFFSET+MAX_FILEHANDLE_NUM <= file){
		//printf("close: invalid file %d\r\n",file);
		return -1;
	}
	
	int id = file - FILEHANDLE_OFFSET;
	if(fileHandleInUse[id] != 1){
		//printf("id %d is not open\r\n",id);
		return -1;
	}
	
}

int myFsync(FILE* fp){
	return mySync(fp->_file);
}

#ifdef __cplusplus
}
#endif

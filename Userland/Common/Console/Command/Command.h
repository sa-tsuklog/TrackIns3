/*
 * Command.h
 *
 *  Created on: 2019/04/25
 *      Author: mail2
 */

#ifndef COMMON_CONSOLE_COMMAND_COMMAND_H_
#define COMMON_CONSOLE_COMMAND_COMMAND_H_

typedef struct{
  const char* command;
  void (*function)(char* arg);
}command_t;

#endif /* COMMON_CONSOLE_COMMAND_COMMAND_H_ */

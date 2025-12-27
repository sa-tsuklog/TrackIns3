/*
 * StdoutConfig.h
 *
 *  Created on: 2016/04/05
 *      Author: sa
 */

#ifndef STDOUTCONFIG_H_
#define STDOUTCONFIG_H_

#ifdef __cplusplus
extern "C"{

class StdoutConfig{
public:
  static const int32_t TX_BUFFERSIZE = 512;
  static const int32_t RX_BUFFERSIZE = 512;
  static const int32_t LINE_BUF_SIZE = 512;
  static const int32_t COMMAND_LOG_DEPTH = 8;
};


#endif
#ifdef __cplusplus
}
#endif



#endif /* STDOUTCONFIG_H_ */

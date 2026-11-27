#ifndef __PID_H__
#define __PID_H__

#include "stm32f1xx_hal.h"

// pid.h 添加以下内容
#define TRACK_MODE 0x01
extern uint8_t Operation_Mode;

// 循迹PID参数
extern float Track_Kp;
extern float Track_Kd;

void Control(void);	//每隔10ms调用一次

#endif

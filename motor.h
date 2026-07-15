#ifndef __MOTOR_H
#define __MOTOR_H

#include "ti_msp_dl_config.h"

/* 定义电机最大速度，必须与 SysConfig 中 Timer Period 的值保持一致 */
#define MOTOR_MAX_SPEED 1000 

void Motor_Init(void);
void Motor_SetSpeed(int leftSpeed, int rightSpeed);
void Motor_Stop(void);

#endif /* __MOTOR_H */
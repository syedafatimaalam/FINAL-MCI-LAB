#ifndef MOTOR_H
#define MOTOR_H
#include "main.h"
void Motor_Control(int16_t pwm);
HAL_StatusTypeDef Motor_Start(void);
void Motor_EmergencyStop(void);
#endif
#ifndef MOTOR_H
#define MOTOR_H
#include "main.h"
void Motor_Control(int16_t pwm);
void Motor_Differential(int16_t left, int16_t right);
HAL_StatusTypeDef Motor_Start(void);
void Motor_EmergencyStop(void);
#endif
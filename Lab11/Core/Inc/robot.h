#ifndef ROBOT_H
#define ROBOT_H
#include "main.h"
void Robot_Init(void);
void Robot_Update(TIM_HandleTypeDef *htim);
void Robot_StartTimer(void);
extern volatile uint8_t line_enabled, line_armed;
extern volatile float debug_line_error, debug_turn, line_kp, line_kd;
extern volatile int16_t debug_left_pwm, debug_right_pwm;
#endif
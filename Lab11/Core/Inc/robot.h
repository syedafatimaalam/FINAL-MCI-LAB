#ifndef ROBOT_H
#define ROBOT_H
#include "main.h"
void Robot_Init(void);
void Robot_Update(TIM_HandleTypeDef *htim);
void Robot_StartTimer(void);
#endif
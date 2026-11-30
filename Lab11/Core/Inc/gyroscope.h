#ifndef GYROSCOPE_H
#define GYROSCOPE_H
#include "main.h"
HAL_StatusTypeDef Gyroscope_Init(void);
HAL_StatusTypeDef gyro_read_y(void);
HAL_StatusTypeDef calibrate_gyro_y(void);
float Gyroscope_Rate(void);
#endif
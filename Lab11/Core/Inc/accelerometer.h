#ifndef ACCELEROMETER_H
#define ACCELEROMETER_H
#include "main.h"
typedef struct {
    float ax, ay, az;
    float offset_x, offset_y, offset_z;
    float roll, pitch;
} LSM_Data;
HAL_StatusTypeDef Init_LSM(void);
HAL_StatusTypeDef Read_LSM(LSM_Data *s);
HAL_StatusTypeDef Accelerometer_Check(void);
#endif
#ifndef ANGLE_ESTIMATION_H
#define ANGLE_ESTIMATION_H
#include "main.h"
void Angle_Init(float reference);
float Angle_Update(float acc, float rate);
#endif
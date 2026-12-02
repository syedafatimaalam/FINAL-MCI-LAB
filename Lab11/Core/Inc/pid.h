#ifndef PID_H
#define PID_H

#include "main.h"

int16_t PID_Update(float error, float gy, uint8_t moving);

void PID_Reset(void);

extern volatile float debug_integral;
extern volatile float debug_p_term;
extern volatile float debug_i_term;
extern volatile float debug_d_term;

#endif
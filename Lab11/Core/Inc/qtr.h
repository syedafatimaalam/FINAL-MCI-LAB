#ifndef QTR_H
#define QTR_H

#include "main.h"

extern volatile uint8_t qtr_raw[4];
extern volatile uint8_t line_detected;

float QTR_ReadError(void);

#endif
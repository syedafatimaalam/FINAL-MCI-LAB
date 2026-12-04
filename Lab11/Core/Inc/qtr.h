#ifndef QTR_H
#define QTR_H
#include "main.h"
#define QTR_COUNT 8
extern volatile uint16_t qtr_raw[QTR_COUNT];
extern volatile uint8_t qtr_black[QTR_COUNT];
extern volatile uint16_t qtr_black_threshold;
extern volatile uint16_t qtr_threshold[QTR_COUNT];
extern volatile uint8_t line_detected, qtr_black_count, qtr_fault;
HAL_StatusTypeDef QTR_Init(void);
float QTR_ReadError(void);
#endif
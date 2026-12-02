#include "qtr.h"

#define BLACK_STATE GPIO_PIN_SET

volatile uint8_t qtr_raw[4] = {0};
volatile uint8_t line_detected = 0;

float QTR_ReadError(void)
{
    // Read four IR sensors
    qtr_raw[0] = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_0);
    qtr_raw[1] = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_1);
    qtr_raw[2] = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_2);
    qtr_raw[3] = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_3);

    // Detect black surface
    int s1 = (qtr_raw[0] == BLACK_STATE);
    int s2 = (qtr_raw[1] == BLACK_STATE);
    int s3 = (qtr_raw[2] == BLACK_STATE);
    int s4 = (qtr_raw[3] == BLACK_STATE);

    int sum = s1 + s2 + s3 + s4;

    // No black line detected
    if (sum == 0)
    {
        line_detected = 0;
        return 0.0f;
    }

    line_detected = 1;

    // Weighted average line position
    return (-3.0f * s1
            -1.0f * s2
            +1.0f * s3
            +3.0f * s4) / sum;
}
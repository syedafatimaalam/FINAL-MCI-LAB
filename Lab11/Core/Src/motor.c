#include "motor.h"

#define MAX_PWM 350
extern TIM_HandleTypeDef htim4;
void Motor_Control(int16_t pwm)
{
    // Limit PWM
    if (pwm > MAX_PWM)
        pwm = MAX_PWM;

    if (pwm < -MAX_PWM)
        pwm = -MAX_PWM;

    // Stop motors
    if (pwm == 0)
    {
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0);

        HAL_GPIO_WritePin(GPIOB,
                          GPIO_PIN_0 | GPIO_PIN_1 |
                          GPIO_PIN_10 | GPIO_PIN_11,
                          GPIO_PIN_RESET);
        return;
    }

    // Forward
    if (pwm > 0)
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);

        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_RESET);
    }
    // Backward
    else
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);

        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_SET);

        pwm = -pwm;
    }

    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, pwm);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, pwm);
}

HAL_StatusTypeDef Motor_Start(void)
{
    static uint8_t started = 0;

    if (started)
    {
        return HAL_OK;
    }

    Motor_Control(0);

    if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4) != HAL_OK)
    {
        HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_3);
        return HAL_ERROR;
    }

    started = 1;

    return HAL_OK;
}

void Motor_EmergencyStop(void) { if(htim4.Instance==TIM4) { __HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_3,0); __HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_4,0); } HAL_GPIO_WritePin(GPIOB,GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_10|GPIO_PIN_11,GPIO_PIN_RESET); }

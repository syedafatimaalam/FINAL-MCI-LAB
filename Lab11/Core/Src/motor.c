#include "motor.h"

#define MAX_PWM 350
extern TIM_HandleTypeDef htim4;
static int16_t clamp_pwm(int16_t p)
{
    if (p > MAX_PWM) return MAX_PWM;
    if (p < -MAX_PWM) return -MAX_PWM;
    return p;
}

void Motor_Differential(int16_t left, int16_t right)
{
    left = clamp_pwm(left);
    right = clamp_pwm(right);
    /* Set each direction pair atomically using the GPIO BSRR register. */
    uint32_t set = (left > 0 ? GPIO_PIN_0 : left < 0 ? GPIO_PIN_1 : 0U)
                 | (right > 0 ? GPIO_PIN_10 : right < 0 ? GPIO_PIN_11 : 0U);
    uint32_t mask = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_10 | GPIO_PIN_11;
    if (!left) __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);
    if (!right) __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0);
    GPIOB->BSRR = set | ((mask & ~set) << 16U);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, left < 0 ? -left : left);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, right < 0 ? -right : right);
}

void Motor_Control(int16_t pwm)
{
    Motor_Differential(pwm, pwm);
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
#include "robot.h"
#include "accelerometer.h"
#include "gyroscope.h"
#include "angle_estimation.h"
#include "pid.h"
#include "motor.h"
#include <math.h>

/* Configuration */
#define MOTOR_SIGN       (1)
#define GYRO_SIGN        (-1.0f)
#define DT               0.01f
#define TARGET_SAMPLES   100
#define SAFETY_ANGLE     25.0f

/* Debug and plotting variables */
volatile float debug_target = 0.0f;
volatile float debug_acc = 0.0f;
volatile float debug_angle = 0.0f;
volatile float debug_rate = 0.0f;
volatile float debug_error = 0.0f;
volatile float debug_gyro_angle = 0.0f;

volatile int16_t debug_pwm = 0;
volatile uint32_t debug_ticks = 0;
volatile uint8_t debug_fallen = 0;

extern TIM_HandleTypeDef htim2;

static LSM_Data sensor = {0};
static float target_angle = 0.0f;


/* ========================================
   ROBOT INITIALIZATION
   ======================================== */

void Robot_Init(void)
{
    // LED OFF: calibration in progress
    HAL_GPIO_WritePin(GPIOE, LD4_Pin, GPIO_PIN_RESET);

    HAL_Delay(100);

    // Initialize accelerometer and gyroscope
    if (Accelerometer_Check() != HAL_OK ||
        Init_LSM() != HAL_OK ||
        Gyroscope_Init() != HAL_OK)
    {
        Error_Handler();
    }

    HAL_Delay(200);

    // Calibrate gyroscope offset
    if (calibrate_gyro_y() != HAL_OK)
    {
        Error_Handler();
    }

    // Automatically calculate target angle
    float sum = 0.0f;

    for (int i = 0; i < TARGET_SAMPLES; i++)
    {
        if (Read_LSM(&sensor) != HAL_OK)
        {
            Error_Handler();
        }

        if (!isfinite(sensor.pitch))
        {
            Error_Handler();
        }

        sum += sensor.pitch;

        HAL_Delay(10);
    }

    // Automatic target angle — NOT hardcoded
    target_angle = sum / (float)TARGET_SAMPLES;

    // Initialize complementary filter
    Angle_Init(target_angle);

    // Initialize plotting variables
    debug_target = target_angle;
    debug_gyro_angle = target_angle;
    debug_angle = target_angle;
    debug_acc = target_angle;
    debug_error = 0.0f;
    debug_rate = 0.0f;
    debug_pwm = 0;
    debug_ticks = 0;
    debug_fallen = 0;

    // Start motor PWM ONLY ONCE
    if (Motor_Start() != HAL_OK)
    {
        Error_Handler();
    }

    Motor_Control(0);

    // LED ON: calibration complete
    HAL_GPIO_WritePin(GPIOE, LD4_Pin, GPIO_PIN_SET);
}


/* ========================================
   START CONTROL TIMER
   ======================================== */

void Robot_StartTimer(void)
{
    HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);
    HAL_NVIC_SetPriority(TIM2_IRQn, 2, 0);

    __HAL_TIM_SET_COUNTER(&htim2, 0);
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);

    if (HAL_TIM_Base_Start_IT(&htim2) != HAL_OK)
    {
        Error_Handler();
    }
}


/* ========================================
   BALANCING CONTROL LOOP — 100 Hz
   ======================================== */

void Robot_Update(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM2)
    {
        return;
    }

    // Read accelerometer and gyroscope
    if (Read_LSM(&sensor) != HAL_OK ||
        gyro_read_y() != HAL_OK)
    {
        debug_pwm = 0;
        Motor_Control(0);

        Error_Handler();
        return;
    }

    // Corrected gyroscope direction
    float gy = GYRO_SIGN * Gyroscope_Rate();

    // Check sensor validity
    if (!isfinite(sensor.pitch) ||
        !isfinite(gy))
    {
        debug_fallen = 1;
        debug_pwm = 0;

        Motor_Control(0);
        return;
    }

    // Integrated gyroscope angle for plotting
    debug_gyro_angle += gy * DT;

    // Complementary filter
    float angle = Angle_Update(sensor.pitch, gy);

    // Calculate angle error
    float error = target_angle - angle;

    // Update live plotting variables
    debug_ticks++;
    debug_acc = sensor.pitch;
    debug_angle = angle;
    debug_rate = gy;
    debug_error = error;

    // Stop for invalid calculations
    if (!isfinite(angle) ||
        !isfinite(error))
    {
        debug_fallen = 1;
        debug_pwm = 0;

        Motor_Control(0);
        return;
    }

    // Safety cutoff with 100 ms automatic recovery
    static uint16_t recovery_count = 0;

    if (fabsf(error) > SAFETY_ANGLE)
    {
        debug_fallen = 1;
        recovery_count = 0;
    }

    if (debug_fallen)
    {
        debug_pwm = 0;
        Motor_Control(0);

        if (fabsf(error) < 5.0f &&
            fabsf(gy) < 5.0f)
        {
            recovery_count++;

            if (recovery_count >= 10)
            {
                debug_fallen = 0;
                recovery_count = 0;
            }
        }
        else
        {
            recovery_count = 0;
        }

        return;
    }

    // Calculate PD controller output
    int16_t pwm = PID_Update(error, gy);

    // Check timer overrun
    if (__HAL_TIM_GET_FLAG(htim, TIM_FLAG_UPDATE))
    {
        debug_pwm = 0;
        Motor_Control(0);

        Error_Handler();
        return;
    }

    // Corrected motor direction
    debug_pwm = MOTOR_SIGN * pwm;

    // Apply motor PWM
    Motor_Control(debug_pwm);
}
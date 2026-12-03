// #include "robot.h"
// #include "accelerometer.h"
// #include "gyroscope.h"
// #include "angle_estimation.h"
// #include "pid.h"
// #include "motor.h"
// #include <math.h>
// #include "qtr.h"

// /* Configuration */
// #define MOTOR_SIGN       (1)
// #define GYRO_SIGN        (-1.0f)
// #define DT               0.01f
// #define TARGET_SAMPLES   100
// #define SAFETY_ANGLE     25.0f

// /* Debug and plotting variables */
// volatile float debug_target = 0.0f;
// volatile float debug_acc = 0.0f;
// volatile float debug_angle = 0.0f;
// volatile float debug_rate = 0.0f;
// volatile float debug_error = 0.0f;
// volatile float debug_gyro_angle = 0.0f;

// volatile float forward_lean = 0.5f;
// volatile float debug_line_error = 0.0f;
// volatile uint8_t line_enabled = 1;
// volatile int16_t forward_pwm = 45;

// volatile int16_t debug_pwm = 0;
// volatile uint32_t debug_ticks = 0;
// volatile uint8_t debug_fallen = 0;

// extern TIM_HandleTypeDef htim2;

// static LSM_Data sensor = {0};
// static float target_angle = 0.0f;

// /* One-second motor command statistics, refreshed every 100 control calls.
//  * Observe these instead of a single paused PWM sample. */
// volatile uint32_t trace_windows = 0;
// volatile uint32_t trace_line_samples = 0;
// volatile uint32_t trace_positive = 0;
// volatile uint32_t trace_negative = 0;
// volatile uint32_t trace_zero = 0;
// volatile uint32_t trace_below_min = 0;
// volatile uint32_t trace_cancel = 0;
// volatile uint32_t trace_fallen = 0;
// volatile int32_t trace_mean_pwm = 0;
// volatile int32_t trace_mean_balance = 0;
// volatile int32_t trace_mean_bias = 0;
// volatile uint32_t trace_ccr_mismatch = 0;
// extern TIM_HandleTypeDef htim4;

// static void Trace_Motor(int16_t balance, int16_t bias, int16_t output)
// {
//     static uint32_t n, line, pos, neg, zero, low, cancel, fallen, mismatch;
//     static int32_t sum, sum_balance, sum_bias;
//     uint32_t magnitude = output < 0 ? (uint32_t)(-output) : (uint32_t)output;
//     Motor_Control(output);
//     n++;
//     line += (line_detected != 0);
//     fallen += (debug_fallen != 0);
//     pos += (output > 0);
//     neg += (output < 0);
//     zero += (output == 0);
//     low += (magnitude > 0 && magnitude < 40);
//     cancel += (bias != 0 && output == 0 && balance == -bias);
//     mismatch += (__HAL_TIM_GET_COMPARE(&htim4, TIM_CHANNEL_3) != magnitude ||
//                  __HAL_TIM_GET_COMPARE(&htim4, TIM_CHANNEL_4) != magnitude);
//     sum += output;
//     sum_balance += balance;
//     sum_bias += bias;
//     if (n == 100)
//     {
//         trace_line_samples = line;
//         trace_positive = pos;
//         trace_negative = neg;
//         trace_zero = zero;
//         trace_below_min = low;
//         trace_cancel = cancel;
//         trace_fallen = fallen;
//         trace_mean_pwm = sum / 100;
//         trace_mean_balance = sum_balance / 100;
//         trace_mean_bias = sum_bias / 100;
//         trace_ccr_mismatch = mismatch;
//         trace_windows++;
//         n = line = pos = neg = zero = low = cancel = fallen = mismatch = 0;
//         sum = sum_balance = sum_bias = 0;
//     }
// }



// /* ========================================
//    ROBOT INITIALIZATION
//    ======================================== */

// void Robot_Init(void)
// {
//     // LED OFF: calibration in progress
//     HAL_GPIO_WritePin(GPIOE, LD4_Pin, GPIO_PIN_RESET);

//     HAL_Delay(100);

//     // Initialize accelerometer and gyroscope
//     if (Accelerometer_Check() != HAL_OK ||
//         Init_LSM() != HAL_OK ||
//         Gyroscope_Init() != HAL_OK)
//     {
//         Error_Handler();
//     }

//     HAL_Delay(200);

//     // Calibrate gyroscope offset
//     if (calibrate_gyro_y() != HAL_OK)
//     {
//         Error_Handler();
//     }

//     // Automatically calculate target angle
//     float sum = 0.0f;

//     for (int i = 0; i < TARGET_SAMPLES; i++)
//     {
//         if (Read_LSM(&sensor) != HAL_OK)
//         {
//             Error_Handler();
//         }

//         if (!isfinite(sensor.pitch))
//         {
//             Error_Handler();
//         }

//         sum += sensor.pitch;

//         HAL_Delay(10);
//     }

//     // Automatic target angle — NOT hardcoded
//     target_angle = sum / (float)TARGET_SAMPLES;

//     // Initialize complementary filter
//     Angle_Init(target_angle);
//     PID_Reset();

//     // Initialize plotting variables
//     debug_target = target_angle;
//     debug_gyro_angle = target_angle;
//     debug_angle = target_angle;
//     debug_acc = target_angle;
//     debug_error = 0.0f;
//     debug_rate = 0.0f;
//     debug_pwm = 0;
//     debug_ticks = 0;
//     debug_fallen = 0;

//     // Start motor PWM ONLY ONCE
//     if (Motor_Start() != HAL_OK)
//     {
//         Error_Handler();
//     }

//     Motor_Control(0);

//     // LED ON: calibration complete
//     HAL_GPIO_WritePin(GPIOE, LD4_Pin, GPIO_PIN_SET);
// }


// /* ========================================
//    START CONTROL TIMER
//    ======================================== */

// void Robot_StartTimer(void)
// {
//     HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);
//     HAL_NVIC_SetPriority(TIM2_IRQn, 2, 0);

//     __HAL_TIM_SET_COUNTER(&htim2, 0);
//     __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);

//     if (HAL_TIM_Base_Start_IT(&htim2) != HAL_OK)
//     {
//         Error_Handler();
//     }
// }


// /* ========================================
//    BALANCING CONTROL LOOP — 100 Hz
//    ======================================== */

// void Robot_Update(TIM_HandleTypeDef *htim)
// {
//     if (htim->Instance != TIM2)
//     {
//         return;
//     }

//     // Read accelerometer and gyroscope
//     if (Read_LSM(&sensor) != HAL_OK ||
//         gyro_read_y() != HAL_OK)
//     {
//         debug_pwm = 0;
//         Trace_Motor(0, 0, 0);

//         Error_Handler();
//         return;
//     }

//     // Corrected gyroscope direction
//     float gy = GYRO_SIGN * Gyroscope_Rate();

//     // Check sensor validity
//     if (!isfinite(sensor.pitch) ||
//         !isfinite(gy))
//     {
//         debug_fallen = 1;
//         debug_pwm = 0;

//         Trace_Motor(0, 0, 0);
//         return;
//     }

//     // Integrated gyroscope angle for plotting
//     debug_gyro_angle += gy * DT;

//     // Complementary filter
//     float angle = Angle_Update(sensor.pitch, gy);

//     // Calculate angle error
//     //float error = target_angle - angle;

//     debug_line_error = QTR_ReadError();

// float desired_angle = target_angle;

// static uint8_t previous_motion = 0;
// static float previous_lean = 0.0f;

// uint8_t motion_active =
//     line_enabled &&
//     line_detected &&
//     !debug_fallen;

// // Reset integral when motion command changes
// if (motion_active != previous_motion ||
//     forward_lean != previous_lean)
// {
//     PID_Reset();
// }

// previous_motion = motion_active;
// previous_lean = forward_lean;

// if (motion_active)
// {
//     desired_angle += forward_lean;
// }

//     float error = desired_angle - angle;
//     float safety_error = target_angle - angle;

// debug_target = desired_angle;

//     // Update live plotting variables
//     debug_ticks++;
//     debug_acc = sensor.pitch;
//     debug_angle = angle;
//     debug_rate = gy;
//     debug_error = error;

//     // Stop for invalid calculations
//     if (!isfinite(angle) ||
//         !isfinite(error))
//     {
//         debug_fallen = 1;
//         debug_pwm = 0;

//         Trace_Motor(0, 0, 0);
//         return;
//     }

//     // Safety cutoff with 100 ms automatic recovery
//     static uint16_t recovery_count = 0;

//     if (fabsf(safety_error) > SAFETY_ANGLE)
//     {
//         debug_fallen = 1;
//         recovery_count = 0;
//     }

//     if (debug_fallen)
// {
//     PID_Reset();

//     debug_pwm = 0;
//     Trace_Motor(0, 0, 0);

// if (fabsf(safety_error) < 5.0f &&
//     fabsf(gy) < 5.0f)
//         {
//             recovery_count++;

//             if (recovery_count >= 10)
//             {
//                 debug_fallen = 0;
//                 recovery_count = 0;
//             }
//         }
//         else
//         {
//             recovery_count = 0;
//         }

//         return;
//     }

//     // Calculate PD controller output
//     int16_t pwm = PID_Update(error, gy, motion_active);

//     // Check timer overrun
//     if (__HAL_TIM_GET_FLAG(htim, TIM_FLAG_UPDATE))
//     {
//         debug_pwm = 0;
//         Trace_Motor(0, 0, 0);

//         Error_Handler();
//         return;
//     }

//     int16_t balance = MOTOR_SIGN * pwm;
//     int16_t applied_bias = 0;
//     int32_t output = balance;

// // Experimental forward contribution
// if (line_enabled && line_detected && !debug_fallen)
// {
//     int16_t bias = forward_pwm;

//     if (bias > 40)
//         bias = 40;

//     if (bias < -40)
//         bias = -40;

//     applied_bias = bias;
//     output += bias;
// }

// // Preserve PWM safety limits
// if (output > 350)
//     output = 350;

// if (output < -350)
//     output = -350;

// debug_pwm = (int16_t)output;

// Trace_Motor(balance, applied_bias, debug_pwm);
// }


#include "robot.h"
#include "accelerometer.h"
#include "gyroscope.h"
#include "angle_estimation.h"
#include "pid.h"
#include "motor.h"
#include <math.h>
#include "qtr.h"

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

volatile float forward_lean = 3.0f;
volatile float debug_applied_lean = 0.0f;
static float drive_lean = 0.0f;
volatile float debug_line_error = 0.0f;
volatile uint8_t line_enabled = 0;


volatile int16_t debug_pwm = 0;
volatile uint32_t debug_ticks = 0;
volatile uint8_t debug_fallen = 0;

extern TIM_HandleTypeDef htim2;

static LSM_Data sensor = {0};
static float target_angle = 0.0f;

/* Debounce USER button at 100 Hz; require release before first press. */
static void Robot_UpdateButton(void)
{
    static uint8_t stable = 1U;
    static uint8_t count = 0U;
    uint8_t pressed = (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_SET);

    if (pressed == stable)
    {
        count = 0U;
        return;
    }
    if (++count < 3U) return;
    count = 0U;
    stable = pressed;
    if (stable && !debug_fallen)
    {
        line_enabled = !line_enabled;
        PID_Reset();
    }
}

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
    PID_Reset();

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
        PID_Reset();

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
        line_enabled = 0;
        drive_lean = 0.0f;
        debug_applied_lean = 0.0f;
        debug_pwm = 0;

        Motor_Control(0);
        PID_Reset();
        return;
    }

    // Integrated gyroscope angle for plotting
    debug_gyro_angle += gy * DT;

    // Complementary filter
    float angle = Angle_Update(sensor.pitch, gy);

    // Calculate angle error
    //float error = target_angle - angle;

    Robot_UpdateButton();
    debug_line_error = QTR_ReadError();

    // Friend's ramped target shift, in our own angle convention.
    uint8_t motion_active = line_enabled && line_detected && !debug_fallen;
    float requested = motion_active ? forward_lean : 0.0f;
    if (!isfinite(requested)) requested = 0.0f;
    if (requested > 3.0f) requested = 3.0f;
    if (requested < -3.0f) requested = -3.0f;
    const float step = 2.0f * DT;
    if (drive_lean < requested - step) drive_lean += step;
    else if (drive_lean > requested + step) drive_lean -= step;
    else drive_lean = requested;
    if (debug_fallen) drive_lean = 0.0f;
    debug_applied_lean = drive_lean;
    float desired_angle = target_angle + drive_lean;
    static uint8_t previous_motion = 0;
    uint8_t moving = motion_active || (drive_lean != 0.0f);
    if (moving != previous_motion) PID_Reset();
    previous_motion = moving;

    float error = desired_angle - angle;
    float safety_error = target_angle - angle;

debug_target = desired_angle;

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
        line_enabled = 0;
        drive_lean = 0.0f;
        debug_applied_lean = 0.0f;
        debug_pwm = 0;

        Motor_Control(0);
        PID_Reset();
        return;
    }

    // Safety cutoff with 100 ms automatic recovery
    static uint16_t recovery_count = 0;

    if (fabsf(safety_error) > SAFETY_ANGLE)
    {
        debug_fallen = 1;
        line_enabled = 0;
        drive_lean = 0.0f;
        debug_applied_lean = 0.0f;
        recovery_count = 0;
    }

    if (debug_fallen)
{
    PID_Reset();

    debug_pwm = 0;
    Motor_Control(0);
        PID_Reset();

if (fabsf(safety_error) < 5.0f &&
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
    int16_t pwm = PID_Update(error, gy, moving);

    // Check timer overrun
    if (__HAL_TIM_GET_FLAG(htim, TIM_FLAG_UPDATE))
    {
        debug_pwm = 0;
        Motor_Control(0);
        PID_Reset();

        Error_Handler();
        return;
    }

    // No independent forward PWM bias.
    debug_pwm = MOTOR_SIGN * pwm;
    Motor_Control(debug_pwm);
}
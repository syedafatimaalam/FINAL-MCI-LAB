#include "robot.h"
#include "accelerometer.h"
#include "gyroscope.h"
#include "angle_estimation.h"
#include "pid.h"
#include "motor.h"
#include <math.h>

/* ========================================
   CONFIGURATION
   ======================================== */

#define MOTOR_SIGN        (1)
#define GYRO_SIGN         (-1.0f)
#define DT                0.01f
#define TARGET_SAMPLES    100
#define SAFETY_ANGLE      25.0f

/* Forward movement configuration */

#define WALK_DELAY_TICKS  200U
#define WALK_LEAN         8.0f //8
#define WALK_RAMP_RATE    2.0f
#define WALK_SIGN         1.0f

/* ========================================
   DEBUG VARIABLES
   ======================================== */

volatile float debug_target = 0.0f;
volatile float debug_acc = 0.0f;
volatile float debug_angle = 0.0f;
volatile float debug_rate = 0.0f;
volatile float debug_error = 0.0f;
volatile float debug_gyro_angle = 0.0f;

volatile float debug_applied_lean = 0.0f;
volatile float forward_lean = WALK_LEAN;

volatile int16_t debug_pwm = 0;
volatile uint32_t debug_ticks = 0;
volatile uint8_t debug_fallen = 0;
volatile uint8_t motion_active = 0;

/* Retained for compatibility with existing robot.h */

volatile float debug_line_error = 0.0f;
volatile uint8_t line_enabled = 0;
volatile int16_t forward_pwm = 0;

/* ========================================
   PRIVATE VARIABLES
   ======================================== */

extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim4;
extern volatile uint8_t control_flag;
extern volatile uint32_t control_overruns;

static LSM_Data sensor = {0};

static float target_angle = 0.0f;
static float drive_lean = 0.0f;

static uint32_t walk_ticks = 0;
static uint8_t previous_motion = 0;
static uint16_t recovery_count = 0;

/* ========================================
   MOTOR COMMAND STATISTICS
   ======================================== */

volatile uint32_t trace_windows = 0;
volatile uint32_t trace_line_samples = 0;
volatile uint32_t trace_positive = 0;
volatile uint32_t trace_negative = 0;
volatile uint32_t trace_zero = 0;
volatile uint32_t trace_below_min = 0;
volatile uint32_t trace_cancel = 0;
volatile uint32_t trace_fallen = 0;

volatile int32_t trace_mean_pwm = 0;
volatile int32_t trace_mean_balance = 0;
volatile int32_t trace_mean_bias = 0;

volatile uint32_t trace_ccr_mismatch = 0;

static void Trace_Motor(int16_t balance,
                        int16_t bias,
                        int16_t output)
{
    static uint32_t n = 0;
    static uint32_t moving = 0;
    static uint32_t pos = 0;
    static uint32_t neg = 0;
    static uint32_t zero = 0;
    static uint32_t low = 0;
    static uint32_t cancel = 0;
    static uint32_t fallen = 0;
    static uint32_t mismatch = 0;

    static int32_t sum = 0;
    static int32_t sum_balance = 0;
    static int32_t sum_bias = 0;

    uint32_t magnitude =
        output < 0 ?
        (uint32_t)(-output) :
        (uint32_t)output;

    Motor_Control(output);

    n++;

    moving += (motion_active != 0);
    fallen += (debug_fallen != 0);

    pos += (output > 0);
    neg += (output < 0);
    zero += (output == 0);

    low += (magnitude > 0 && magnitude < 40);

    cancel += (bias != 0 &&
               output == 0 &&
               balance == -bias);

    mismatch +=
        (__HAL_TIM_GET_COMPARE(&htim4,
                              TIM_CHANNEL_3) != magnitude ||
         __HAL_TIM_GET_COMPARE(&htim4,
                              TIM_CHANNEL_4) != magnitude);

    sum += output;
    sum_balance += balance;
    sum_bias += bias;

    if (n == 100)
    {
        trace_line_samples = moving;
        trace_positive = pos;
        trace_negative = neg;
        trace_zero = zero;
        trace_below_min = low;
        trace_cancel = cancel;
        trace_fallen = fallen;

        trace_mean_pwm = sum / 100;
        trace_mean_balance = sum_balance / 100;
        trace_mean_bias = sum_bias / 100;

        trace_ccr_mismatch = mismatch;

        trace_windows++;

        n = moving = pos = neg = zero = 0;
        low = cancel = fallen = mismatch = 0;

        sum = sum_balance = sum_bias = 0;
    }
}

/* ========================================
   RESET FORWARD MOVEMENT
   ======================================== */

static void Reset_Movement(void)
{
    drive_lean = 0.0f;
    walk_ticks = 0;

    motion_active = 0;
    previous_motion = 0;

    debug_applied_lean = 0.0f;
    debug_target = target_angle;
}

/* ========================================
   ROBOT INITIALIZATION
   ======================================== */

void Robot_Init(void)
{
    // LED OFF: calibration in progress
    HAL_GPIO_WritePin(GPIOE,
                      LD4_Pin,
                      GPIO_PIN_RESET);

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

    // Automatically calculate upright target angle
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

    target_angle = sum / (float)TARGET_SAMPLES;

    // Initialize complementary filter
    Angle_Init(target_angle);

    // Reset PID controller
    PID_Reset();

    // Reset movement
    Reset_Movement();

    recovery_count = 0;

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

    // Start motor PWM only once
    if (Motor_Start() != HAL_OK)
    {
        Error_Handler();
    }

    Motor_Control(0);

    // LED ON: calibration complete
    HAL_GPIO_WritePin(GPIOE,
                      LD4_Pin,
                      GPIO_PIN_SET);
}

/* ========================================
   START CONTROL TIMER
   ======================================== */

void Robot_StartTimer(void)
{
    HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);
    HAL_NVIC_SetPriority(TIM2_IRQn, 2, 0);

    __HAL_TIM_SET_COUNTER(&htim2, 0);

    __HAL_TIM_CLEAR_FLAG(&htim2,
                         TIM_FLAG_UPDATE);

    if (HAL_TIM_Base_Start_IT(&htim2) != HAL_OK)
    {
        Error_Handler();
    }
}

/* ========================================
   BALANCING AND FORWARD MOVEMENT
   CONTROL LOOP — 100 Hz
   ======================================== */

void Robot_Update(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM2)
    {
        return;
    }

    /* ====================================
       READ SENSORS
       ==================================== */

    if (Read_LSM(&sensor) != HAL_OK ||
        gyro_read_y() != HAL_OK)
    {
        debug_pwm = 0;

        Reset_Movement();
        PID_Reset();

        Trace_Motor(0, 0, 0);

        Error_Handler();
        return;
    }

    // Correct gyroscope direction
    float gy = GYRO_SIGN * Gyroscope_Rate();

    // Validate sensor readings
    if (!isfinite(sensor.pitch) ||
        !isfinite(gy))
    {
        debug_fallen = 1;
        debug_pwm = 0;
        recovery_count = 0;

        Reset_Movement();
        PID_Reset();

        Trace_Motor(0, 0, 0);

        return;
    }

    // Integrated gyro angle for plotting
    debug_gyro_angle += gy * DT;

    // Complementary filter
    float angle = Angle_Update(sensor.pitch, gy);

    /* ====================================
       UPDATE DEBUG VARIABLES
       ==================================== */

    debug_ticks++;
    debug_acc = sensor.pitch;
    debug_angle = angle;
    debug_rate = gy;

    // Validate calculated angle
    if (!isfinite(angle))
    {
        debug_fallen = 1;
        debug_pwm = 0;
        recovery_count = 0;

        Reset_Movement();
        PID_Reset();

        Trace_Motor(0, 0, 0);

        return;
    }

    /* ====================================
       SAFETY CUTOFF
       ==================================== */

    float safety_error = target_angle - angle;

    if (fabsf(safety_error) > SAFETY_ANGLE)
    {
        debug_fallen = 1;
        recovery_count = 0;
    }

    /* ====================================
       AUTOMATIC RECOVERY
       ==================================== */

    if (debug_fallen)
    {
        Reset_Movement();
        PID_Reset();

        debug_error = safety_error;
        debug_pwm = 0;

        Trace_Motor(0, 0, 0);

        // Recover when upright and stationary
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

    /* ====================================
       AUTOMATIC FORWARD MOVEMENT
       ==================================== */

    // Initially balance for two seconds
    if (walk_ticks < WALK_DELAY_TICKS)
    {
        walk_ticks++;
        drive_lean = 0.0f;
    }
    else
    {
        // Requested forward lean
        float requested = forward_lean;

        if (!isfinite(requested))
        {
            requested = 0.0f;
        }

        // Limit maximum requested lean
        if (requested > WALK_LEAN)
        {
            requested = WALK_LEAN;
        }

        if (requested < -WALK_LEAN)
        {
            requested = -WALK_LEAN;
        }

        // Gradually change target lean
        float step = WALK_RAMP_RATE * DT;

        if (drive_lean < requested - step)
        {
            drive_lean += step;
        }
        else if (drive_lean > requested + step)
        {
            drive_lean -= step;
        }
        else
        {
            drive_lean = requested;
        }
    }

    // Movement mode disables stationary PID deadband
    motion_active = (fabsf(drive_lean) > 0.001f);

    // Reset integral only when movement mode changes
    if (motion_active != previous_motion)
    {
        PID_Reset();
    }

    previous_motion = motion_active;

    /* ====================================
       MOVING TARGET ANGLE
       ==================================== */

    debug_applied_lean = WALK_SIGN * drive_lean;

    float desired_angle =
        target_angle + debug_applied_lean;

    float error = desired_angle - angle;

    debug_target = desired_angle;
    debug_error = error;

    /* ====================================
       PID BALANCING CONTROLLER
       ==================================== */

    int16_t pwm = PID_Update(error,
                             gy,
                             motion_active);

    /* ====================================
       CHECK TIMER OVERRUN
       ==================================== */

    /* The ISR may already have cleared UIF, so also check its flag. */
    if (control_flag || __HAL_TIM_GET_FLAG(htim, TIM_FLAG_UPDATE))
    {
        control_overruns++;
        debug_pwm = 0;

        Reset_Movement();
        PID_Reset();

        Trace_Motor(0, 0, 0);

        Error_Handler();
        return;
    }

    /* ====================================
       MOTOR OUTPUT
       ==================================== */

    debug_pwm = MOTOR_SIGN * pwm;

    // No independent forward PWM bias
    // Both motors controlled by balancing PID

    Trace_Motor(debug_pwm, 0, debug_pwm);
}
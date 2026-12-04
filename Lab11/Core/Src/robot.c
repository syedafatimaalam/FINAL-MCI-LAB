#include "robot.h"
#include "accelerometer.h"
#include "gyroscope.h"
#include "angle_estimation.h"
#include "pid.h"
#include "motor.h"
#include "qtr.h"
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
#define WALK_LEAN         6.0f //6
#define WALK_RAMP_RATE    2.0f
#define SPEED_FILTER_TAU  0.30f
#define SPEED_BRAKE_MAX   2.0f
#define WALK_SIGN         1.0f
#define LINE_PERIOD_TICKS 2U
#define LINE_START_SAMPLES 10U
#define LINE_START_CENTRE 1.0f
#define LINE_TURN_SLOW 0.0f
#define LINE_TURN_MAX 30.0f
#define LINE_TURN_SIGN 1.0f
#define MOTOR_PWM_LIMIT 350.0f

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
/* Signed average motor command: a proxy for effort, NOT wheel speed. */
volatile float debug_drive_effort = 0.0f;
volatile float drive_effort_target = 85.0f;
volatile float drive_effort_gain = 0.0f;
/* Set to -1 if forward travel produces negative common PWM. */
volatile int8_t drive_effort_sign = 1;
volatile float debug_requested_lean = 0.0f;

volatile int16_t debug_pwm = 0;
volatile uint32_t debug_ticks = 0;
volatile uint8_t debug_fallen = 0;
volatile uint8_t motion_active = 0;

/* Retained for compatibility with existing robot.h */

volatile float debug_line_error = 0.0f;
/* 1 = line mode (wait for centred line); 0 = balance only; 2 = straight walk. */
volatile uint8_t line_enabled = 0; /* Safe startup: select 2 for continuous straight test. */
volatile float line_kp = 30.0f, line_kd = 1.8f;
volatile float debug_turn = 0.0f;
volatile int16_t debug_left_pwm = 0, debug_right_pwm = 0;
volatile uint8_t line_armed = 0;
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
static uint8_t line_div = 0, line_prev_valid = 0;
static uint16_t line_seen_count = 0;
static float line_prev = 0.0f, line_turn_request = 0.0f;

/* Experimental effort-feedback governor. No encoder speed measurement. */
static void Motion_Reset(void)
{
    debug_drive_effort = 0.0f;
    debug_requested_lean = 0.0f;
}

static float Motion_Lean_Request(float scale)
{
    float peak = forward_lean;
    if (!isfinite(peak) || peak <= 0.0f) return 0.0f;
    if (peak > WALK_LEAN) peak = WALK_LEAN;
    float target = drive_effort_target;
    float gain = drive_effort_gain;
    if (!isfinite(target) || !isfinite(gain) || target <= 0.0f || gain < 0.0f)
        return 0.0f;
    if (target > 200.0f) target = 200.0f;
    if (gain > 0.1f) gain = 0.1f;
    /* Start with full allowed lean, reduce it as effort rises.
       Signed feedback permits a limited braking reference. */
    float requested = peak * scale;
    float excess = debug_drive_effort - target * scale;
    if (excess > 0.0f) requested -= gain * excess;
    if (requested < -SPEED_BRAKE_MAX) requested = -SPEED_BRAKE_MAX;
    return requested;
}

static void Line_Reset(void)
{
    line_armed = 0;
    line_seen_count = 0;
    line_prev_valid = 0;
    line_turn_request = 0.0f;
}

static void Line_Update(void)
{
    if (++line_div < LINE_PERIOD_TICKS) return;
    line_div = 0;
    debug_line_error = QTR_ReadError();
    if (line_enabled != 1 || !line_detected || debug_fallen || qtr_fault)
    {
        Line_Reset();
        return;
    }
    float p = debug_line_error;
    if (!line_armed)
    {
        if (fabsf(p) <= LINE_START_CENTRE)
        {
            if (++line_seen_count >= LINE_START_SAMPLES) line_armed = 1;
        }
        else line_seen_count = 0;
    }
    float d = line_prev_valid ? (p - line_prev) / (DT * LINE_PERIOD_TICKS) : 0.0f;
    line_prev = p;
    line_prev_valid = 1;
    float turn = LINE_TURN_SIGN * (line_kp * p + line_kd * d);
    if (!isfinite(turn)) turn = 0.0f;
    if (turn > LINE_TURN_MAX) turn = LINE_TURN_MAX;
    if (turn < -LINE_TURN_MAX) turn = -LINE_TURN_MAX;
    line_turn_request = line_armed ? turn : 0.0f;
}

static int16_t Line_Steering(int16_t balance)
{
    if (line_enabled != 1 || !line_armed || !line_detected ||
        qtr_fault || debug_fallen || !motion_active) return 0;
    float headroom = MOTOR_PWM_LIMIT - fabsf((float)balance);
    if (headroom < 0.0f) headroom = 0.0f;
    float turn = line_turn_request;
    if (turn > headroom) turn = headroom;
    if (turn < -headroom) turn = -headroom;
    return (int16_t)turn;
}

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

    int16_t turn = Line_Steering(output);
    debug_turn = (float)turn;
    debug_left_pwm = output + turn;
    debug_right_pwm = output - turn;
    Motor_Differential(debug_left_pwm, debug_right_pwm);

    n++;

    moving += (line_enabled == 1 && line_armed && line_detected);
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
                              TIM_CHANNEL_3) != (uint32_t)fabsf((float)debug_left_pwm) ||
         __HAL_TIM_GET_COMPARE(&htim4,
                              TIM_CHANNEL_4) != (uint32_t)fabsf((float)debug_right_pwm));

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
    Line_Reset();
    Motion_Reset();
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

    /* ADC initialisation takes place before starting the control timer. */
    if (QTR_Init() != HAL_OK) Error_Handler();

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

        line_enabled = 0;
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

        line_enabled = 0;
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

        line_enabled = 0;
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
        line_enabled = 0;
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

    Line_Update();

    /* Continuous motion: no fixed-duration pulse or timed return to zero. */
    uint8_t permitted = (line_enabled == 2U) ||
        (line_enabled == 1U && line_armed && line_detected && !qtr_fault);
    float requested = 0.0f;
    if (!permitted)
    {
        walk_ticks = 0;
        Motion_Reset();
    }
    else
    {
        if (walk_ticks < WALK_DELAY_TICKS) walk_ticks++;
        /* Average the previous common PWM command, not the steering PWM. */
        float effort = (drive_effort_sign < 0 ? -1.0f : 1.0f) * (float)debug_pwm;
        debug_drive_effort += (DT / (SPEED_FILTER_TAU + DT)) *
                              (effort - debug_drive_effort);
        if (walk_ticks >= WALK_DELAY_TICKS)
        {
            float scale = line_enabled == 1U ?
                1.0f - LINE_TURN_SLOW * fabsf(debug_line_error) : 1.0f;
            requested = Motion_Lean_Request(scale);
        }
    }
    if (!isfinite(requested)) requested = 0.0f;
    if (requested > WALK_LEAN) requested = WALK_LEAN;
    if (requested < -SPEED_BRAKE_MAX) requested = -SPEED_BRAKE_MAX;
    debug_requested_lean = requested;

    float step = WALK_RAMP_RATE * DT;
    if (drive_lean < requested - step)
        drive_lean += step;
    else if (drive_lean > requested + step)
        drive_lean -= step;
    else
        drive_lean = requested;

    // Movement mode disables stationary PID deadband
    motion_active = (permitted && walk_ticks >= WALK_DELAY_TICKS) ||
                    (fabsf(drive_lean) > 0.001f);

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

        line_enabled = 0;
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
#include "pid.h"
#include <math.h>

#define KP 50.0f
#define KD 3.2f
#define KI 0.5f

#define DT 0.01f

#define MAX_PWM 350
#define MIN_PWM 40

#define ANGLE_DEADBAND 0.2f
#define RATE_DEADBAND 2.0f

#define INTEGRAL_LIMIT 50.0f

volatile float debug_integral = 0.0f;
volatile float debug_p_term = 0.0f;
volatile float debug_i_term = 0.0f;
volatile float debug_d_term = 0.0f;


/* Reset integral controller */
void PID_Reset(void)
{
    debug_integral = 0.0f;
    debug_p_term = 0.0f;
    debug_i_term = 0.0f;
    debug_d_term = 0.0f;
}


/* PID controller */
int16_t PID_Update(float error, float gy, uint8_t moving)
{
    // Safety protection
    if (!isfinite(error) || !isfinite(gy))
    {
        PID_Reset();
        return 0;
    }

    // Deadband
    // Deadband only during stationary balancing
if (!moving &&
    fabsf(error) < ANGLE_DEADBAND &&
    fabsf(gy) < RATE_DEADBAND)
{
    PID_Reset();
    return 0;
}

    // Proportional and derivative terms
    debug_p_term = KP * error;
    debug_d_term = -KD * gy;

    // Calculate candidate integral
    float candidate = debug_integral + error * DT;

    // Integral limiting
    if (candidate > INTEGRAL_LIMIT)
        candidate = INTEGRAL_LIMIT;

    if (candidate < -INTEGRAL_LIMIT)
        candidate = -INTEGRAL_LIMIT;

    // Calculate candidate controller output
    float candidate_control =
        debug_p_term +
        KI * candidate +
        debug_d_term;

    // Anti-windup protection
    if ((candidate_control <= MAX_PWM &&
         candidate_control >= -MAX_PWM) ||
        (candidate_control > MAX_PWM && error < 0.0f) ||
        (candidate_control < -MAX_PWM && error > 0.0f))
    {
        debug_integral = candidate;
    }

    // Integral term
    debug_i_term = KI * debug_integral;

    // Complete PID controller
    float control =
        debug_p_term +
        debug_i_term +
        debug_d_term;

    // Motor dead-zone compensation
    if (control > 0 && control < MIN_PWM)
        control = MIN_PWM;

    else if (control < 0 && control > -MIN_PWM)
        control = -MIN_PWM;

    // Maximum PWM limit
    if (control > MAX_PWM)
        control = MAX_PWM;

    if (control < -MAX_PWM)
        control = -MAX_PWM;

    return (int16_t)control;
}



// #include "pid.h"
// #include <math.h>

// #define KP 40.0f
// #define KD 1.9f
// #define KI 0.0f  // Friend drives with KI disabled; tune later if needed

// #define DT 0.01f

// #define MAX_PWM 350
// #define MIN_PWM 40

// #define ANGLE_DEADBAND 0.2f
// #define RATE_DEADBAND 2.0f

// #define INTEGRAL_LIMIT 50.0f

// volatile float debug_integral = 0.0f;
// volatile float debug_p_term = 0.0f;
// volatile float debug_i_term = 0.0f;
// volatile float debug_d_term = 0.0f;


// /* Reset integral controller */
// void PID_Reset(void)
// {
//     debug_integral = 0.0f;
//     debug_p_term = 0.0f;
//     debug_i_term = 0.0f;
//     debug_d_term = 0.0f;
// }


// /* PID controller */
// int16_t PID_Update(float error, float gy, uint8_t moving)
// {
//     // Safety protection
//     if (!isfinite(error) || !isfinite(gy))
//     {
//         PID_Reset();
//         return 0;
//     }

//     // Deadband
//     // Deadband only during stationary balancing
// if (!moving &&
//     fabsf(error) < ANGLE_DEADBAND &&
//     fabsf(gy) < RATE_DEADBAND)
// {
//     PID_Reset();
//     return 0;
// }

//     // Proportional and derivative terms
//     debug_p_term = KP * error;
//     debug_d_term = -KD * gy;

//     // Calculate candidate integral
//     float candidate = (KI > 0.0f) ? debug_integral + error * DT : 0.0f;

//     // Integral limiting
//     if (candidate > INTEGRAL_LIMIT)
//         candidate = INTEGRAL_LIMIT;

//     if (candidate < -INTEGRAL_LIMIT)
//         candidate = -INTEGRAL_LIMIT;

//     // Calculate candidate controller output
//     float candidate_control =
//         debug_p_term +
//         KI * candidate +
//         debug_d_term;

//     // Anti-windup protection
//     if ((candidate_control <= MAX_PWM &&
//          candidate_control >= -MAX_PWM) ||
//         (candidate_control > MAX_PWM && error < 0.0f) ||
//         (candidate_control < -MAX_PWM && error > 0.0f))
//     {
//         debug_integral = candidate;
//     }

//     // Friend uses a leaky integral near the setpoint.
//     if (fabsf(error) < 1.0f) debug_integral *= 0.98f;

//     // Integral term
//     debug_i_term = KI * debug_integral;

//     // Complete PID controller
//     float control =
//         debug_p_term +
//         debug_i_term +
//         debug_d_term;

//     // Preserve the known stationary behavior. While driving, use
//     // the friend's additive friction compensation, scaled to our cap.
//     if (moving)
//     {
//         float magnitude = fabsf(control);
//         if (magnitude <= 1.0f) control = 0.0f;
//         else
//         {
//             magnitude = MIN_PWM + magnitude * (MAX_PWM - MIN_PWM) / MAX_PWM;
//             control = copysignf(magnitude, control);
//         }
//     }
//     else if (control > 0 && control < MIN_PWM) control = MIN_PWM;
//     else if (control < 0 && control > -MIN_PWM) control = -MIN_PWM;

//     // Maximum PWM limit
//     if (control > MAX_PWM)
//         control = MAX_PWM;

//     if (control < -MAX_PWM)
//         control = -MAX_PWM;

//     return (int16_t)control;
// }
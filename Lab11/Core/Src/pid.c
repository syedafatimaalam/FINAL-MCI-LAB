#include "pid.h"
#include <math.h>

#define KP 40.0f
#define KD 0.0f

#define MAX_PWM 600
#define MIN_PWM 80

#define ANGLE_DEADBAND 0.2f
#define RATE_DEADBAND 2.0f
//#define SAFETY_ANGLE 180.0f

int16_t PID_Update(float error, float gy)
{
    // Safety protection
    if (!isfinite(error) || !isfinite(gy))
{
    return 0;
}

    // Deadband
    if (fabsf(error) < ANGLE_DEADBAND &&
        fabsf(gy) < RATE_DEADBAND)
    {
        return 0;
    }

    // PD controller
    float control = KP * error - KD * gy;

    // Compensate for motor dead zone
    if (control > 0 && control < MIN_PWM)
        control = MIN_PWM;

    else if (control < 0 && control > -MIN_PWM)
        control = -MIN_PWM;

    // Limit maximum PWM
    if (control > MAX_PWM)
        control = MAX_PWM;

    if (control < -MAX_PWM)
        control = -MAX_PWM;

    return (int16_t)control;
}
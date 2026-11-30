#include "angle_estimation.h"

#define FILTER_ALPHA 0.95f
#define LOOP_PERIOD_MS 10U
#define CALIBRATION_SAMPLES 500

static float filtered_angle = 0.0f;


void Angle_Init(float reference)
{
    filtered_angle = reference;
}


float Angle_Update(float acc, float rate)
{
    const float dt = LOOP_PERIOD_MS * 0.001f;

    filtered_angle =
        FILTER_ALPHA *
        (filtered_angle + rate * dt)
        +
        (1.0f - FILTER_ALPHA) * acc;

    return filtered_angle;
}
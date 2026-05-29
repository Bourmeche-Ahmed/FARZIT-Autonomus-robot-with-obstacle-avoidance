#include "odometry.h"
#include <math.h>

float current_x_mm        = INIT_X_MM;
float current_y_mm        = INIT_Y_MM;
float current_heading_deg = INIT_THETA_DEG;

float ClampFloat(float value, float min_val, float max_val)
{
    if (value < min_val) return min_val;
    if (value > max_val) return max_val;
    return value;
}

float NormalizeAngleDeg(float angle_deg)
{
    while (angle_deg >  180.0f) angle_deg -= 360.0f;
    while (angle_deg <= -180.0f) angle_deg += 360.0f;
    return angle_deg;
}

float SlewLimit(float target, float previous, float max_step)
{
    float delta = target - previous;
    if (delta >  max_step) return previous + max_step;
    if (delta < -max_step) return previous - max_step;
    return target;
}

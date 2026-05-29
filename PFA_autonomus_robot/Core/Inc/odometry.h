#ifndef ODOMETRY_H
#define ODOMETRY_H

#include "main.h"

extern float current_x_mm;
extern float current_y_mm;
extern float current_heading_deg;

float NormalizeAngleDeg(float angle_deg);
float ClampFloat(float value, float min_val, float max_val);
float SlewLimit(float target, float previous, float max_step);

#endif /* ODOMETRY_H */

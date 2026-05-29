#ifndef MOTION_H
#define MOTION_H

#include "main.h"

void Turn_Degrees(float degrees);
void GoTo(float target_x, float target_y, float target_theta_deg);

extern float filtered_speed_A;
extern float filtered_speed_B;
extern float last_pwm_A;
extern float last_pwm_B;
extern volatile float last_turn_exec_deg;

#endif /* MOTION_H */

#ifndef MOTION_H
#define MOTION_H

#include "main.h"

typedef enum {
	MOTION_STATUS_REACHED = 0,
	MOTION_STATUS_ABORTED_OBSTACLE = 1
} MotionStatus_t;

void Turn_Degrees(float degrees);
MotionStatus_t GoTo(float target_x, float target_y, float target_theta_deg, uint8_t skip_align);

extern float filtered_speed_A;
extern float filtered_speed_B;
extern float last_pwm_A;
extern float last_pwm_B;
extern volatile float last_turn_exec_deg;

#endif /* MOTION_H */

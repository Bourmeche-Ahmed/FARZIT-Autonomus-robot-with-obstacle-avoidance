#ifndef PID_H
#define PID_H

#include <stdint.h>

typedef struct {
    float kp, ki, kd;
    float integral;
    float prev_error;
    float out_min, out_max;
} PID_t;

void PID_Init(PID_t *pid, float kp, float ki, float kd,
              float out_min, float out_max);
void PID_Reset(PID_t *pid);
float PID_Update(PID_t *pid, float setpoint, float measured, float dt);

/* shared PID instances (defined in pid.c) */
extern PID_t pid_dist;
extern PID_t pid_speed_A;
extern PID_t pid_speed_B;

#endif /* PID_H */

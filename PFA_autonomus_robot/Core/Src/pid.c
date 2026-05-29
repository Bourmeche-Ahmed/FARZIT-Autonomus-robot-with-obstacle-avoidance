#include "pid.h"
#include <stddef.h>

PID_t pid_dist;
PID_t pid_speed_A;
PID_t pid_speed_B;

void PID_Init(PID_t *pid, float kp, float ki, float kd,
              float out_min, float out_max)
{
    pid->kp         = kp;
    pid->ki         = ki;
    pid->kd         = kd;
    pid->integral   = 0.0f;
    pid->prev_error = 0.0f;
    pid->out_min    = out_min;
    pid->out_max    = out_max;
}

void PID_Reset(PID_t *pid)
{
    pid->integral   = 0.0f;
    pid->prev_error = 0.0f;
}

float PID_Update(PID_t *pid, float setpoint, float measured, float dt)
{
    float error  = setpoint - measured;
    float p_term = pid->kp * error;

    pid->integral += error * dt;
    if (pid->ki > 0.0f) {
        float max_i = pid->out_max / pid->ki;
        float min_i = pid->out_min / pid->ki;
        if (pid->integral >  max_i) pid->integral =  max_i;
        if (pid->integral <  min_i) pid->integral =  min_i;
    }
    float i_term = pid->ki * pid->integral;

    float d_term = 0.0f;
    if (dt > 0.0f)
        d_term = pid->kd * (error - pid->prev_error) / dt;
    pid->prev_error = error;

    float output = p_term + i_term + d_term;
    if (output > pid->out_max) output = pid->out_max;
    if (output < pid->out_min) output = pid->out_min;
    return output;
}

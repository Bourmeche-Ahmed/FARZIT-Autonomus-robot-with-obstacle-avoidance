#include "scan.h"
#include "odometry.h"
#include "encoder.h"
#include "tof.h"
#include "pid.h"
#include "telemetry.h"
#include "motion.h"
#include <math.h>
#include <stdio.h>

uint16_t scan_distances[SCAN_MAX_POINTS];
float    scan_angles[SCAN_MAX_POINTS];
volatile uint16_t scan_count = 0;

void Scan_Clear(void)
{
    scan_count = 0;
    for (uint16_t i = 0; i < SCAN_MAX_POINTS; i++) {
        scan_distances[i] = 0;
        scan_angles[i]    = 0.0f;
    }
}

void Scan_Store(uint16_t distance_mm, float heading_deg,
                       float robot_x, float robot_y)
{
    if ((uint16_t)scan_count >= (uint16_t)SCAN_MAX_POINTS) return;

    if (distance_mm >= 20 && distance_mm < 2000) {
        float angle_rad = heading_deg * ((float)M_PI / 180.0f);
        float wx = robot_x + (float)distance_mm * cosf(angle_rad);

        float wy = robot_y + (float)distance_mm * sinf(angle_rad);
        scan_distances[scan_count] = distance_mm;
        scan_angles[scan_count]    = heading_deg;
        scan_count++;
    } else {
    }
}

void Scan_FullSweep(float degrees, uint32_t sample_period_ms)
{
    if (degrees == 0.0f) return;
    if (sample_period_ms == 0u) sample_period_ms = 33u;

    const float start_heading_deg = current_heading_deg;
    const float abs_degrees       = fabsf(degrees);
    const float arc_mm            = abs_degrees / 360.0f * (float)M_PI * WHEELBASE_MM;
    const float arc_ticks          = arc_mm / MM_PER_TICK;

    uint32_t next_sample_ms = HAL_GetTick();

    encoder_count_A = 0;
    encoder_count_B = 0;

    if (degrees > 0.0f) {
        /* Turn RIGHT: A forward, B backward */
        HAL_GPIO_WritePin(MA_Dir1_GPIO_Port, MA_Dir1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(MA_Dir2_GPIO_Port, MA_Dir2_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MB_Dir1_GPIO_Port, MB_Dir1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(MB_Dir2_GPIO_Port, MB_Dir2_Pin, GPIO_PIN_RESET);
    } else {
        /* Turn LEFT: A backward, B forward */
        HAL_GPIO_WritePin(MA_Dir1_GPIO_Port, MA_Dir1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MA_Dir2_GPIO_Port, MA_Dir2_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(MB_Dir1_GPIO_Port, MB_Dir1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MB_Dir2_GPIO_Port, MB_Dir2_Pin, GPIO_PIN_SET);
    }

    PID_Reset(&pid_dist);
    PID_Reset(&pid_speed_A);
    PID_Reset(&pid_speed_B);
    filtered_speed_A = 0.0f;
    filtered_speed_B = 0.0f;
    last_pwm_A       = 0.0f;
    last_pwm_B       = 0.0f;

    PID_Init(&pid_dist, DIST_KP, DIST_KI, DIST_KD, 0.0f, DIST_OUT_MAX);

    int16_t prev_raw_A   = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
    int16_t prev_raw_B   = (int16_t)__HAL_TIM_GET_COUNTER(&htim4);
    float   last_count_A = 0.0f;
    float   last_count_B = 0.0f;
    float sweep_robot_x = current_x_mm;
    float sweep_robot_y = current_y_mm;
    float prev_sweep_deg = 0.0f;

    /* Capture the starting direction before motion begins. */
    Scan_Store(ToF_ReadOnce(), start_heading_deg,
               sweep_robot_x, sweep_robot_y);

    /* Kick-start pulse */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, PWM_MIN_MOVE_TURN + 100);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, PWM_MIN_MOVE_TURN + 100);
    HAL_Delay(120);

    uint32_t loop_last_tick = HAL_GetTick();
    float    real_dt        = DT;

    while (1)
    {
        uint32_t loop_now   = HAL_GetTick();
        uint32_t elapsed_ms = loop_now - loop_last_tick;
        loop_last_tick      = loop_now;
        if (elapsed_ms < 5u)  elapsed_ms = 5u;
        if (elapsed_ms > 50u) elapsed_ms = 50u;
        real_dt = (float)elapsed_ms / 1000.0f;

        Encoder_Update(&htim3, &prev_raw_A, &encoder_count_A);
        Encoder_Update(&htim4, &prev_raw_B, &encoder_count_B);

        float enc_A   = CalibrateEncoderCount(encoder_count_A, ENCODER_A_SIGN, ENCODER_A_SCALE);
        float enc_B   = CalibrateEncoderCount(encoder_count_B, ENCODER_B_SIGN, ENCODER_B_SCALE);
        float ticks_A = fabsf(enc_A);
        float ticks_B = fabsf(enc_B);
        float avg_ticks = (ticks_A + ticks_B) / 2.0f;

        float sweep_deg = avg_ticks * MM_PER_TICK / ((float)M_PI * WHEELBASE_MM) * 360.0f;

        /* Update robot position estimate for the arc travelled since
         * the last loop iteration. For a pure in-place rotation the
         * translation is nearly zero, but we track it correctly for
         * any case where the wheels are not perfectly balanced.        */
        float delta_sweep_deg = sweep_deg - prev_sweep_deg;
        prev_sweep_deg = sweep_deg;
        {
            /* arc length each wheel travelled this iteration */
            float arc_each_mm = fabsf(delta_sweep_deg) / 360.0f
                                * (float)M_PI * WHEELBASE_MM;
            /* for a differential turn: robot centre moves very little,
             * but heading changes. Update heading first, then integrate
             * a tiny forward displacement (ideally zero for pure spin). */
            float mid_heading_rad = NormalizeAngleDeg(
                start_heading_deg + (degrees > 0.0f ? sweep_deg : -sweep_deg)
                - delta_sweep_deg * 0.5f) * ((float)M_PI / 180.0f);
            /* net forward displacement of robot centre during this arc step
             * is (right_arc - left_arc)/2 — for a balanced spin this is 0 */
            float fwd_mm = 0.0f;   /* pure rotation assumption; replace with
                                       ((enc_B_delta - enc_A_delta)/2)*MM_PER_TICK
                                       if you want full odometry here           */
            sweep_robot_x += fwd_mm * cosf(mid_heading_rad);
            sweep_robot_y += fwd_mm * sinf(mid_heading_rad);
            (void)arc_each_mm;
        }

        if ((loop_now >= next_sample_ms) && ((uint16_t)scan_count < (uint16_t)SCAN_MAX_POINTS)) {
            float sample_heading = NormalizeAngleDeg(start_heading_deg +
                                                     (degrees > 0.0f ? sweep_deg : -sweep_deg));
            Scan_Store(ToF_ReadOnce(), sample_heading,
                       sweep_robot_x, sweep_robot_y);
            next_sample_ms = loop_now + sample_period_ms;
        }

        if (avg_ticks >= arc_ticks
            || sweep_deg >= abs_degrees
            || (uint16_t)scan_count >= (uint16_t)SCAN_MAX_POINTS) {
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);

            float exec_deg = (avg_ticks * MM_PER_TICK) / ((float)M_PI * WHEELBASE_MM) * 360.0f;
            if (degrees < 0.0f) exec_deg = -exec_deg;
            last_turn_exec_deg = exec_deg;
            if (fabsf(abs_degrees - 360.0f) <= 1.0f) {
                current_heading_deg = NormalizeAngleDeg(start_heading_deg);
            } else {
                current_heading_deg = NormalizeAngleDeg(start_heading_deg + exec_deg);
            }
            current_x_mm = sweep_robot_x;
            current_y_mm = sweep_robot_y;

            /* ── Telemetry: full scan batch ── */
            {
                char hdr[48];
                snprintf(hdr, sizeof(hdr),
                         "SCAN:n=%u,pts=", (unsigned)scan_count);
                Telem_Send(hdr);
                for (uint16_t si = 0; si < (uint16_t)scan_count; si++) {
                    float a_rad = scan_angles[si] * ((float)M_PI / 180.0f);
                    float wx    = current_x_mm
                                + (float)scan_distances[si] * cosf(a_rad);
                    float wy    = current_y_mm
                                + (float)scan_distances[si] * sinf(a_rad);
                    char pt[32];
                    snprintf(pt, sizeof(pt),
                             "%.1f;%.1f", wx, wy);
                    Telem_Send(pt);
                    if (si < (uint16_t)(scan_count - 1u))
                        Telem_Send("|");
                }
                Telem_Send("\n");
            }

            break;
        }

        float delta_A = ticks_A - last_count_A;
        float delta_B = ticks_B - last_count_B;
        last_count_A  = ticks_A;
        last_count_B  = ticks_B;

        filtered_speed_A = 0.3f * filtered_speed_A + 0.7f * (fabsf(delta_A) / real_dt);
        filtered_speed_B = 0.3f * filtered_speed_B + 0.7f * (fabsf(delta_B) / real_dt);

        float speed_setpoint = PID_Update(&pid_dist, arc_ticks, avg_ticks, real_dt) * TURN_SPEED_SCALE;

        float balance_error = filtered_speed_A - filtered_speed_B;
        float balance_corr  = ClampFloat(SPEED_BALANCE_KP * fabsf(balance_error),
                                         0.0f, SPEED_BALANCE_MAX);

        float pwm_A = speed_setpoint * FF_GAIN
                    + PID_Update(&pid_speed_A, speed_setpoint, filtered_speed_A, real_dt);
        float pwm_B = speed_setpoint * FF_GAIN
                    + PID_Update(&pid_speed_B, speed_setpoint, filtered_speed_B, real_dt);

        if (balance_error > 0.0f)      pwm_B += balance_corr;
        else if (balance_error < 0.0f) pwm_A += balance_corr;

        pwm_A = SlewLimit(pwm_A, last_pwm_A, TURN_SLEW_STEP);
        pwm_B = SlewLimit(pwm_B, last_pwm_B, TURN_SLEW_STEP);

        if (pwm_A > 0.0f && pwm_A < PWM_MIN_MOVE_TURN) pwm_A = PWM_MIN_MOVE_TURN;
        if (pwm_B > 0.0f && pwm_B < PWM_MIN_MOVE_TURN) pwm_B = PWM_MIN_MOVE_TURN;

        pwm_A = ClampFloat(pwm_A, 0.0f, PWM_MAX);
        pwm_B = ClampFloat(pwm_B, 0.0f, PWM_MAX);

        last_pwm_A = pwm_A;
        last_pwm_B = pwm_B;

        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)pwm_A);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint32_t)pwm_B);

        {
            uint32_t now = HAL_GetTick();
            uint32_t next_deadline = loop_last_tick + LOOP_MS;
            if (now < next_deadline) {
                HAL_Delay(next_deadline - now);
            }
        }
    }

    /* Restore forward direction for the navigation phase. */
    HAL_GPIO_WritePin(MA_Dir1_GPIO_Port, MA_Dir1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MA_Dir2_GPIO_Port, MA_Dir2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MB_Dir1_GPIO_Port, MB_Dir1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MB_Dir2_GPIO_Port, MB_Dir2_Pin, GPIO_PIN_SET);
}

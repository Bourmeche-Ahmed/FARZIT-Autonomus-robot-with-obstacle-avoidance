#include "motion.h"
#include "pid.h"
#include "encoder.h"
#include "odometry.h"
#include "tof.h"
#include "telemetry.h"
#include <math.h>
#include <stdio.h>

float filtered_speed_A = 0.0f;
float filtered_speed_B = 0.0f;
float last_pwm_A       = 0.0f;
float last_pwm_B       = 0.0f;
volatile float last_turn_exec_deg = 0.0f;

static void Emergency_Backoff(void)
{
    int16_t prev_raw_A = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
    int16_t prev_raw_B = (int16_t)__HAL_TIM_GET_COUNTER(&htim4);

    encoder_count_A  = 0;
    encoder_count_B  = 0;
    filtered_speed_A = 0.0f;
    filtered_speed_B = 0.0f;
    last_pwm_A       = 0.0f;
    last_pwm_B       = 0.0f;

    /* Reverse both motors to create a little clearance before rescanning. */
    HAL_GPIO_WritePin(MA_Dir1_GPIO_Port, MA_Dir1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MA_Dir2_GPIO_Port, MA_Dir2_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MB_Dir1_GPIO_Port, MB_Dir1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MB_Dir2_GPIO_Port, MB_Dir2_Pin, GPIO_PIN_RESET);

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, PWM_MIN_MOVE);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, PWM_MIN_MOVE);

    uint32_t start_ms = HAL_GetTick();
    float backoff_mm = 0.0f;

    while (backoff_mm < APPROACH_BACK_MM && (HAL_GetTick() - start_ms) < 500u)
    {
        Encoder_Update(&htim3, &prev_raw_A, &encoder_count_A);
        Encoder_Update(&htim4, &prev_raw_B, &encoder_count_B);

        float enc_A = fabsf(CalibrateEncoderCount(encoder_count_A, ENCODER_A_SIGN, ENCODER_A_SCALE));
        float enc_B = fabsf(CalibrateEncoderCount(encoder_count_B, ENCODER_B_SIGN, ENCODER_B_SCALE));
        backoff_mm = ((enc_A + enc_B) / 2.0f) * MM_PER_TICK;

        HAL_Delay(10);
    }

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);

    float hr = current_heading_deg * ((float)M_PI / 180.0f);
    current_x_mm -= backoff_mm * cosf(hr);
    current_y_mm -= backoff_mm * sinf(hr);

    /* Restore forward direction for the next motion segment. */
    HAL_GPIO_WritePin(MA_Dir1_GPIO_Port, MA_Dir1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MA_Dir2_GPIO_Port, MA_Dir2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MB_Dir1_GPIO_Port, MB_Dir1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MB_Dir2_GPIO_Port, MB_Dir2_Pin, GPIO_PIN_SET);

    /* Small settle delay to allow motors and ToF sensor to stabilise */
    HAL_Delay(100);
}

void Turn_Degrees(float degrees)
{
    if (degrees == 0.0f) return;

    float arc_mm    = fabsf(degrees) / 360.0f * (float)M_PI * WHEELBASE_MM;
    float arc_ticks = arc_mm / MM_PER_TICK;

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
    float   last_count_A = 0.0f, last_count_B = 0.0f;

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

        float enc_A     = CalibrateEncoderCount(encoder_count_A, ENCODER_A_SIGN, ENCODER_A_SCALE);
        float enc_B     = CalibrateEncoderCount(encoder_count_B, ENCODER_B_SIGN, ENCODER_B_SCALE);
        float ticks_A   = fabsf(enc_A);
        float ticks_B   = fabsf(enc_B);
        float avg_ticks = (ticks_A + ticks_B) / 2.0f;

        float ticks_remaining   = arc_ticks - avg_ticks;
        float degrees_remaining = ticks_remaining * MM_PER_TICK
                                  / ((float)M_PI * WHEELBASE_MM) * 360.0f;

        /* Overshoot protection */
        if (avg_ticks > arc_ticks || fabsf(degrees_remaining) <= TURN_TOLERANCE_DEG) {
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
            float exec_deg = (avg_ticks * MM_PER_TICK) / ((float)M_PI * WHEELBASE_MM) * 360.0f;
            if (degrees < 0.0f) exec_deg = -exec_deg;
            last_turn_exec_deg = exec_deg;
            current_heading_deg = NormalizeAngleDeg(current_heading_deg + exec_deg);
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

    /* Restore forward direction */
    HAL_GPIO_WritePin(MA_Dir1_GPIO_Port, MA_Dir1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MA_Dir2_GPIO_Port, MA_Dir2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MB_Dir1_GPIO_Port, MB_Dir1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MB_Dir2_GPIO_Port, MB_Dir2_Pin, GPIO_PIN_SET);
}

MotionStatus_t GoTo(float target_x, float target_y, float target_theta_deg, uint8_t skip_align)
{
    float dx       = target_x - current_x_mm;
    float dy       = target_y - current_y_mm;
    float distance = sqrtf(dx * dx + dy * dy);
    if (distance < 1.0f) {
        current_x_mm = target_x;
        current_y_mm = target_y;
        return MOTION_STATUS_REACHED;
    }

    /* Step 1: align heading toward target */
    float bearing_deg    = atan2f(dy, dx) * (180.0f / (float)M_PI);
    float first_turn_deg = NormalizeAngleDeg(bearing_deg - current_heading_deg);
    if (!skip_align && fabsf(first_turn_deg) >= BEARING_FILTER_DEG) {
        Turn_Degrees(first_turn_deg);
    }
    HAL_Delay(200);

    /* Step 2: reset drive state */
    encoder_count_A  = 0;
    encoder_count_B  = 0;
    filtered_speed_A = 0.0f;
    filtered_speed_B = 0.0f;
    last_pwm_A       = 0.0f;
    last_pwm_B       = 0.0f;

    PID_Init(&pid_dist,    DIST_KP, DIST_KI, DIST_KD, 0.0f, DIST_OUT_MAX);
    PID_Init(&pid_speed_A, SPD_KP,  SPD_KI,  SPD_KD,  0.0f, PWM_MAX);
    PID_Init(&pid_speed_B, SPD_KP,  SPD_KI,  SPD_KD,  0.0f, PWM_MAX);

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, PWM_MIN_MOVE + 100);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, PWM_MIN_MOVE + 100);
    HAL_Delay(120);

    int16_t prev_raw_A   = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
    int16_t prev_raw_B   = (int16_t)__HAL_TIM_GET_COUNTER(&htim4);
    float   last_count_A = 0.0f, last_count_B = 0.0f;

    uint32_t tof_obstacle_since  = 0u;
    uint8_t  tof_obstacle_active = 0u;

    uint32_t loop_last_tick = HAL_GetTick();
    float    real_dt        = DT;

    /* Step 3: drive straight */
    while (1)
    {
        uint32_t loop_now   = HAL_GetTick();
        uint32_t elapsed_ms = loop_now - loop_last_tick;
        loop_last_tick      = loop_now;
        if (elapsed_ms < 5u)  elapsed_ms = 5u;
        if (elapsed_ms > 50u) elapsed_ms = 50u;
        real_dt = (float)elapsed_ms / 1000.0f;

        /* ── Inline ToF emergency stop (3-reading debounce) ── */
        Dev->I2cDevAddr = 0x52;
        VL53L0X_PerformSingleRangingMeasurement(Dev, &RangingData);
        /* publish raw reading for debugger */
        tof_last_status = (uint8_t)RangingData.RangeStatus;
        tof_last_mm     = RangingData.RangeMilliMeter;
        /* If RangeStatus != 0, treat as invalid reading (don't count toward debounce)
         * but print when debugging so we can see sensor health in logs.
         */
        if (RangingData.RangeStatus == 0) {
            tof_distance_mm = RangingData.RangeMilliMeter;
            if (tof_distance_mm > 20 && tof_distance_mm < OBSTACLE_DETECT_MM) {
                if (!tof_obstacle_active) {
                    tof_obstacle_active = 1u;
                    tof_obstacle_since  = HAL_GetTick();
                }
            } else {
                tof_obstacle_active = 0u;
            }
        } else {
            tof_obstacle_active = 0u;
        }

        if (tof_obstacle_active && (HAL_GetTick() - tof_obstacle_since) >= TOF_DEBOUNCE_MS)
        {
            tof_obstacle_active = 0u;
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);

            /* ── Telemetry: obstacle stop event ── */
            {
                char telem[80];
                snprintf(telem, sizeof(telem),
                         "EVENT:type=OBSTACLE_STOP,x=%.1f,y=%.1f,dist=%u\n",
                         current_x_mm, current_y_mm,
                         (unsigned)tof_distance_mm);
                Telem_Send(telem);
            }

            /* Update odometry from actual travel */
            float enc_A_s = CalibrateEncoderCount(encoder_count_A, ENCODER_A_SIGN, ENCODER_A_SCALE);
            float enc_B_s = CalibrateEncoderCount(encoder_count_B, ENCODER_B_SIGN, ENCODER_B_SCALE);
            float dist_s  = ((enc_A_s + enc_B_s) / 2.0f) * MM_PER_TICK;
            float hr_s    = current_heading_deg * ((float)M_PI / 180.0f);
            current_x_mm += dist_s * cosf(hr_s);
            current_y_mm += dist_s * sinf(hr_s);
            Emergency_Backoff();
            return MOTION_STATUS_ABORTED_OBSTACLE; /* early return — let caller rescan */
        }

        Encoder_Update(&htim3, &prev_raw_A, &encoder_count_A);
        Encoder_Update(&htim4, &prev_raw_B, &encoder_count_B);

        float enc_A    = CalibrateEncoderCount(encoder_count_A, ENCODER_A_SIGN, ENCODER_A_SCALE);
        float enc_B    = CalibrateEncoderCount(encoder_count_B, ENCODER_B_SIGN, ENCODER_B_SCALE);
        float avg_t    = (enc_A + enc_B) / 2.0f;
        float dist_mm  = avg_t * MM_PER_TICK;
        float remaining = distance - dist_mm;

        /* ── Telemetry: live pose ── */
        {
            char telem[96];
            float live_x = current_x_mm
                         + dist_mm * cosf(current_heading_deg * ((float)M_PI / 180.0f));
            float live_y = current_y_mm
                         + dist_mm * sinf(current_heading_deg * ((float)M_PI / 180.0f));
            snprintf(telem, sizeof(telem),
                     "POSE:x=%.1f,y=%.1f,h=%.1f,state=GOTO_GOAL\n",
                     live_x, live_y, current_heading_deg);
            Telem_Send(telem);
        }

        /* Overshoot protection */
        if (dist_mm > distance) {
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
            break;
        }

        if (fabsf(remaining) <= STOP_TOLERANCE_MM) {
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
            break;
        }

        float delta_A = enc_A - last_count_A;
        float delta_B = enc_B - last_count_B;
        last_count_A  = enc_A;
        last_count_B  = enc_B;

        filtered_speed_A = 0.3f * filtered_speed_A + 0.7f * (delta_A / real_dt);
        filtered_speed_B = 0.3f * filtered_speed_B + 0.7f * (delta_B / real_dt);

        float speed_sp = PID_Update(&pid_dist, distance, dist_mm, real_dt);

        float balance_error = filtered_speed_A - filtered_speed_B;
        float balance_corr  = ClampFloat(SPEED_BALANCE_KP * fabsf(balance_error),
                                         0.0f, SPEED_BALANCE_MAX);

        float pwm_A = speed_sp * FF_GAIN
                    + PID_Update(&pid_speed_A, speed_sp, filtered_speed_A, real_dt);
        float pwm_B = speed_sp * FF_GAIN
                    + PID_Update(&pid_speed_B, speed_sp, filtered_speed_B, real_dt);

        if (balance_error > 0.0f)      pwm_B += balance_corr;
        else if (balance_error < 0.0f) pwm_A += balance_corr;

        pwm_A = SlewLimit(pwm_A, last_pwm_A, PWM_SLEW_STEP);
        pwm_B = SlewLimit(pwm_B, last_pwm_B, PWM_SLEW_STEP);

        if (pwm_A > 0.0f && speed_sp > 0.0f && pwm_A < PWM_MIN_MOVE) pwm_A = PWM_MIN_MOVE;
        if (pwm_B > 0.0f && speed_sp > 0.0f && pwm_B < PWM_MIN_MOVE) pwm_B = PWM_MIN_MOVE;

        if (remaining > 0.0f && remaining < DECEL_ZONE_MM) {
            pwm_A *= DECEL_PWM_FACTOR;
            pwm_B *= DECEL_PWM_FACTOR;
        }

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

    /* Update odometry from actual encoder travel */
    float enc_A_f  = CalibrateEncoderCount(encoder_count_A, ENCODER_A_SIGN, ENCODER_A_SCALE);
    float enc_B_f  = CalibrateEncoderCount(encoder_count_B, ENCODER_B_SIGN, ENCODER_B_SCALE);
    float act_dist = ((enc_A_f + enc_B_f) / 2.0f) * MM_PER_TICK;
    float h_rad    = current_heading_deg * ((float)M_PI / 180.0f);
    current_x_mm  += act_dist * cosf(h_rad);
    current_y_mm  += act_dist * sinf(h_rad);

    /* Snap to the commanded target on successful completion so pose drift
     * does not accumulate across many obstacle detours. */
    current_x_mm = target_x;
    current_y_mm = target_y;

    return MOTION_STATUS_REACHED;

}

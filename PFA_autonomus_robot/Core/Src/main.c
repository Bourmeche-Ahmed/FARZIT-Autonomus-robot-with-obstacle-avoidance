/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
    * @brief          : Path Corridor Obstacle Avoidance — STM32 HAL
  *
  *  Hardware:
  *    - Single VL53L0X ToF (front-facing, robot must rotate to scan)
  *    - Differential drive: TIM1 CH1/CH2 PWM, TIM3/TIM4 quadrature encoders
  *    - Wheelbase 76 mm, Wheel ⌀ 32 mm, CPR 1345
  *    - I2C2 @ 100 kHz for ToF
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "math.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>


/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "vl53l0x_api.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    float kp, ki, kd;
    float integral;
    float prev_error;
    float out_min, out_max;
} PID_t;

PID_t pid_dist;
PID_t pid_speed_A;
PID_t pid_speed_B;

static float filtered_speed_A = 0.0f;
static float filtered_speed_B = 0.0f;
static float last_pwm_A       = 0.0f;
static float last_pwm_B       = 0.0f;

/* Jack pin debug */
volatile GPIO_PinState jack_pin_state = GPIO_PIN_RESET;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ─────────────────────────────────────────────────────────────
 *  PHYSICAL CALIBRATION
 * ───────────────────────────────────────────────────────────── */
#define WHEEL_DIAMETER_MM    32.0f
#define CPR                  1345.0f
#define MM_PER_TICK          (((float)M_PI * WHEEL_DIAMETER_MM) / (float)CPR)

#define STOP_TOLERANCE_MM    5.0f

#define ENCODER_A_SIGN       (-1.0f)
#define ENCODER_B_SIGN       (-1.0f)
#define ENCODER_A_SCALE      1.00f
#define ENCODER_B_SCALE      1.00f

/* ─────────────────────────────────────────────────────────────
 *  CONTROL LOOP TIMING
 * ───────────────────────────────────────────────────────────── */
#define LOOP_MS              10

#define PWM_SLEW_STEP        5.0f
#define DECEL_ZONE_MM        150.0f
#define DECEL_PWM_FACTOR     0.85f

/* ─────────────────────────────────────────────────────────────
 *  PWM LIMITS
 * ───────────────────────────────────────────────────────────── */
#define PWM_MAX              800.0f
#define PWM_MIN_MOVE         200.0f

/* ─────────────────────────────────────────────────────────────
 *  PID GAINS — OUTER LOOP (Distance)
 * ───────────────────────────────────────────────────────────── */
#define DIST_KP              4.0f
#define DIST_KI              0.10f
#define DIST_KD              0.05f
#define DIST_OUT_MAX         120.0f

/* ─────────────────────────────────────────────────────────────
 *  PID GAINS — INNER LOOP (Speed) + Feedforward
 * ───────────────────────────────────────────────────────────── */
#define FF_GAIN              4.0f
#define SPD_KP               1.8f
#define SPD_KI               0.03f
#define SPD_KD               0.05f

#define SPEED_BALANCE_KP     0.60f
#define SPEED_BALANCE_MAX    80.0f

/* ─────────────────────────────────────────────────────────────
 *  TURNING CALIBRATION
 * ───────────────────────────────────────────────────────────── */
#define WHEELBASE_MM         77.7f
#define TURN_TOLERANCE_DEG   0.1f
#define TURN_SPEED_SCALE     0.40f
#define TURN_SLEW_STEP       (PWM_SLEW_STEP * 0.175f)
#define PWM_MIN_MOVE_TURN    150.0f
#define TOF_DEBOUNCE_MS      25u

/* ─────────────────────────────────────────────────────────────
 *  TIMING DERIVED — do not edit
 * ───────────────────────────────────────────────────────────── */
#define DT                   (LOOP_MS / 1000.0f)


/* ─────────────────────────────────────────────────────────────
 *  TEST MODE
 * ───────────────────────────────────────────────────────────── */
#define RUN_TURN_360_CALIBRATION  0

/* ─────────────────────────────────────────────────────────────
 *  DEBUG TRACE
 * ───────────────────────────────────────────────────────────── */
#define DEBUG_TRACE 1

/* ─────────────────────────────────────────────────────────────
 *  ABSOLUTE MAP INITIAL POSE
 * ───────────────────────────────────────────────────────────── */
#define INIT_X_MM            0.0f
#define INIT_Y_MM            0.0f
#define INIT_THETA_DEG       0.0f

/* ─────────────────────────────────────────────────────────────
 *  SCAN STORAGE
 * ───────────────────────────────────────────────────────────── */
#define SCAN_MAX_POINTS      500

/* ─────────────────────────────────────────────────────────────
 *  PATH CORRIDOR PARAMETERS
 * ───────────────────────────────────────────────────────────── */
#define ROBOT_HALF_WIDTH_MM     50.0f
#define OBSTACLE_HALF_WIDTH_MM  50.0f
#define CORRIDOR_HALF_MM        120.0f
#define SIDE_CLEARANCE_MM       100.0f
#define CLEARANCE_AFTER_MM    40.0f
#define APPROACH_BACK_MM        80.0f
#define PATH_SAFETY_DIST_MM    500.0f
#define PATH_MIN_PROJ_MM      30.0f

/* ─────────────────────────────────────────────────────────────
 *  NAVIGATION PARAMETERS
 * ───────────────────────────────────────────────────────────── */
#define PF_GOAL_TOL_MM          30.0f
#define BEARING_FILTER_DEG      25.0f
#define OBSTACLE_DETECT_MM    200.0f           /* ToF inline emergency stop       */

/* ─────────────────────────────────────────────────────────────
 *  GOAL DEFINITION — edit these to change the target pose
 * ───────────────────────────────────────────────────────────── */
#define TARGET_GOAL_X_MM      600.0f
#define TARGET_GOAL_Y_MM      0.0f
#define TARGET_GOAL_HDG_DEG   0.0f

/* ─────────────────────────────────────────────────────────────
 *  GoTo flags
 * ───────────────────────────────────────────────────────────── */
/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef  hi2c2;
TIM_HandleTypeDef  htim1;
TIM_HandleTypeDef  htim3;
TIM_HandleTypeDef  htim4;
USART_HandleTypeDef husart2;
/* USER CODE BEGIN PV */
VL53L0X_RangingMeasurementData_t RangingData;
VL53L0X_Dev_t  vl53l0x_c;
VL53L0X_DEV    Dev = &vl53l0x_c;

volatile int32_t encoder_count_A     = 0;
volatile int32_t encoder_count_B     = 0;
static float     current_x_mm        = INIT_X_MM;
static float     current_y_mm        = INIT_Y_MM;
static float     current_heading_deg = INIT_THETA_DEG;

/* ── ToF + status flags ── */
volatile uint16_t tof_distance_mm = 0;
volatile uint16_t scan_count      = 0;
/* Last raw ToF values (for debugger / live expressions) */
volatile uint8_t  tof_last_status = 0;
volatile uint16_t tof_last_mm     = 0;

/* ── Scan storage ── */
uint16_t scan_distances[SCAN_MAX_POINTS];
float    scan_angles[SCAN_MAX_POINTS];

volatile float last_turn_exec_deg = 0.0f;

uint8_t rxByte = 0;
uint8_t rxBuffer[128];
uint8_t rxIndex = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART2_Init(void);
static void MX_I2C2_Init(void);

/* USER CODE BEGIN PFP */
void    Turn_Degrees(float degrees);
void    GoTo(float target_x, float target_y,
             float target_theta_deg);
uint8_t Path_ComputeWaypoint(float goal_x, float goal_y,
                             float *wp_x, float *wp_y);
void    NavigatePath(float goal_x, float goal_y,
                     float goal_theta_deg);
static float    ClampFloat(float value, float min_val, float max_val);
static float    NormalizeAngleDeg(float angle_deg);
static float    SlewLimit(float target, float previous, float max_step);
static void     PID_Init(PID_t *pid, float kp, float ki, float kd,
                         float out_min, float out_max);
static void     PID_Reset(PID_t *pid);
static float    PID_Update(PID_t *pid, float setpoint,
                           float measured, float dt);
static void     Encoder_Update(TIM_HandleTypeDef *htim,
                               int16_t *prev_raw,
                               volatile int32_t *total);
static float    CalibrateEncoderCount(int32_t raw, float sign,
                                      float scale);
static uint16_t ToF_ReadOnce(void);
static void     Scan_Clear(void);
static void     Scan_Store(uint16_t distance_mm,
                           float heading_deg,
                           float robot_x, float robot_y);
static void     Scan_FullSweep(float degrees,
                               uint32_t sample_period_ms);
void Telem_Send(const char *msg);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */

/* ══════════════════════════════════════════════════════════════
 *  LIDAR INIT
 * ══════════════════════════════════════════════════════════════ */
void LidarInit(void)
{
    uint32_t refSpadCount;
    uint8_t  isApertureSpads, VhvSettings, PhaseCal;

    VL53L0X_WaitDeviceBooted(Dev);
    VL53L0X_DataInit(Dev);
    VL53L0X_StaticInit(Dev);
    VL53L0X_PerformRefCalibration(Dev, &VhvSettings, &PhaseCal);
    VL53L0X_PerformRefSpadManagement(Dev, &refSpadCount, &isApertureSpads);
    VL53L0X_SetDeviceMode(Dev, VL53L0X_DEVICEMODE_SINGLE_RANGING);

    VL53L0X_SetLimitCheckEnable(Dev, VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE, 1);
    VL53L0X_SetLimitCheckEnable(Dev, VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE, 1);
    VL53L0X_SetLimitCheckValue(Dev, VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE,
                               (FixPoint1616_t)(0.1 * 65536));
    VL53L0X_SetLimitCheckValue(Dev, VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE,
                               (FixPoint1616_t)(60 * 65536));
    VL53L0X_SetMeasurementTimingBudgetMicroSeconds(Dev, 33000);
    VL53L0X_SetVcselPulsePeriod(Dev, VL53L0X_VCSEL_PERIOD_PRE_RANGE,   18);
    VL53L0X_SetVcselPulsePeriod(Dev, VL53L0X_VCSEL_PERIOD_FINAL_RANGE, 14);
}

/* ══════════════════════════════════════════════════════════════
 *  UTILITY HELPERS
 * ══════════════════════════════════════════════════════════════ */

static float ClampFloat(float value, float min_val, float max_val)
{
    if (value < min_val) return min_val;
    if (value > max_val) return max_val;
    return value;
}

static float NormalizeAngleDeg(float angle_deg)
{
    while (angle_deg >  180.0f) angle_deg -= 360.0f;
    while (angle_deg <= -180.0f) angle_deg += 360.0f;
    return angle_deg;
}

static float SlewLimit(float target, float previous, float max_step)
{
    float delta = target - previous;
    if (delta >  max_step) return previous + max_step;
    if (delta < -max_step) return previous - max_step;
    return target;
}

static void PID_Init(PID_t *pid, float kp, float ki, float kd,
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

static void PID_Reset(PID_t *pid)
{
    pid->integral   = 0.0f;
    pid->prev_error = 0.0f;
}

static float PID_Update(PID_t *pid, float setpoint, float measured, float dt)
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

static void Encoder_Update(TIM_HandleTypeDef *htim,
                            int16_t *prev_raw,
                            volatile int32_t *total_count)
{
    int16_t raw   = (int16_t)__HAL_TIM_GET_COUNTER(htim);
    int16_t delta = raw - *prev_raw;
    *total_count += (int32_t)delta;
    *prev_raw     = raw;
}

static float CalibrateEncoderCount(int32_t raw_count, float sign, float scale)
{
    return sign * scale * (float)raw_count;
}

/* ── Take 3 ToF readings and return median ───────────────── */
/*
 * ToF readers returning 0 on error and leaving RangingData available
 * so callers can log RangeStatus when needed. Returning 0 leaves
 * distinction between 'no reading' and 'far object' to higher-level code.
 */
static uint16_t ToF_ReadOnce(void)
{
    Dev->I2cDevAddr = 0x52;
    VL53L0X_PerformSingleRangingMeasurement(Dev, &RangingData);
    tof_last_status = (uint8_t)RangingData.RangeStatus;
    tof_last_mm     = RangingData.RangeMilliMeter;
    return (RangingData.RangeStatus == 0) ? RangingData.RangeMilliMeter : 0;
}

static void Scan_Clear(void)
{
    scan_count = 0;
    for (uint16_t i = 0; i < SCAN_MAX_POINTS; i++) {
        scan_distances[i] = 0;
        scan_angles[i]    = 0.0f;
    }
}

static void Scan_Store(uint16_t distance_mm, float heading_deg,
                       float robot_x, float robot_y)
{
    if ((uint16_t)scan_count >= (uint16_t)SCAN_MAX_POINTS) return;

    if (distance_mm >= 20 && distance_mm < 2000) {
    float angle_rad = heading_deg * ((float)M_PI / 180.0f);
    float wx = robot_x + (float)distance_mm * cosf(angle_rad);

    float wy = robot_y + (float)distance_mm * sinf(angle_rad);
#if DEBUG_TRACE
        printf("[SCAN] #%u angle=%.1f dist=%u rx=%.1f ry=%.1f wx=%.1f wy=%.1f\r\n",
           (unsigned)scan_count, heading_deg, (unsigned)distance_mm,
           robot_x, robot_y, wx, wy);
#endif
        scan_distances[scan_count] = distance_mm;
        scan_angles[scan_count]    = heading_deg;
        scan_count++;
    } else {
#if DEBUG_TRACE
        printf("[SCAN] #%u angle=%.1f deg dist=INVALID(%u)\r\n",
               (unsigned)scan_count, heading_deg, (unsigned)distance_mm);
#endif
    }
}

static void Scan_FullSweep(float degrees, uint32_t sample_period_ms)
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

void Telem_Send(const char *msg)
{
    HAL_USART_Transmit(&husart2,
                       (uint8_t *)msg,
                       (uint16_t)strlen(msg),
                       50);
}

/* ══════════════════════════════════════════════════════════════
 *  Path_ComputeWaypoint
 * ══════════════════════════════════════════════════════════════ */
uint8_t Path_ComputeWaypoint(float goal_x, float goal_y, float *wp_x, float *wp_y)
{
    float dx       = goal_x - current_x_mm;
    float dy       = goal_y - current_y_mm;
    float path_len = sqrtf(dx * dx + dy * dy);

    if (path_len <= 1.0f) {
        *wp_x = goal_x;
        *wp_y = goal_y;
        return 1;
    }

    float ux = dx / path_len;
    float uy = dy / path_len;
    float px = -uy;
    float py =  ux;

    float goal_bearing_deg = atan2f(dy, dx) * (180.0f / (float)M_PI);

    float   closest_proj = path_len;
    float   farthest_proj = 0.0f;
    uint8_t found        = 0;
    uint16_t left_hits   = 0;
    uint16_t right_hits  = 0;

    for (uint16_t i = 0; i < (uint16_t)scan_count; i++) {

        if (scan_distances[i] == 0
            || (float)scan_distances[i] >= PATH_SAFETY_DIST_MM) {
            continue;
        }

        float bearing_diff = NormalizeAngleDeg(scan_angles[i] - goal_bearing_deg);
        if (fabsf(bearing_diff) > BEARING_FILTER_DEG) continue;

        float angle_rad = scan_angles[i] * ((float)M_PI / 180.0f);
        float ox = current_x_mm + (float)scan_distances[i] * cosf(angle_rad);
        float oy = current_y_mm + (float)scan_distances[i] * sinf(angle_rad);

        float rel_x = ox - current_x_mm;
        float rel_y = oy - current_y_mm;

        float proj = rel_x * ux + rel_y * uy;
        float perp = rel_x * px + rel_y * py;

        if (proj < PATH_MIN_PROJ_MM) continue;
        if (fabsf(perp) >= CORRIDOR_HALF_MM) continue;

        if (!found || proj < closest_proj) {
            closest_proj = proj;
        }

        if (!found || proj > farthest_proj) {
            farthest_proj = proj;
        }

        found = 1;

        if (perp >= 0.0f) left_hits++;
        else              right_hits++;
    }

    if (!found) {
        *wp_x = goal_x;
        *wp_y = goal_y;
#if DEBUG_TRACE
        printf("[WP] CLEAR to goal (%.1f mm)\r\n", path_len);
#endif
        return 1;
    }

    float wp_proj = closest_proj * 0.8f;

    float lateral = ROBOT_HALF_WIDTH_MM + OBSTACLE_HALF_WIDTH_MM
                  + SIDE_CLEARANCE_MM + CLEARANCE_AFTER_MM * 0.5f;
    float side_sign = (left_hits <= right_hits) ? 1.0f : -1.0f;

    *wp_x = current_x_mm + wp_proj * ux + side_sign * lateral * px;
    *wp_y = current_y_mm + wp_proj * uy + side_sign * lateral * py;

    if (*wp_x < 0.0f)    *wp_x = 0.0f;
    if (*wp_x > 3000.0f) *wp_x = 3000.0f;
    if (*wp_y < 0.0f)    *wp_y = 0.0f;
    if (*wp_y > 2000.0f) *wp_y = 2000.0f;

#if DEBUG_TRACE
        printf("[WP] BLOCKED closest=%.1f farthest=%.1f wp_proj=%.1f lateral=%.1f side=%s wp=(%.1f,%.1f)\r\n",
            closest_proj, farthest_proj, wp_proj, lateral,
           (side_sign > 0.0f) ? "LEFT" : "RIGHT",
           *wp_x, *wp_y);
#endif

    return 0;
}

/* ══════════════════════════════════════════════════════════════
 *  TURN IN PLACE
 * ══════════════════════════════════════════════════════════════ */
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

/* ══════════════════════════════════════════════════════════════
 *  GoTo — MOVE TO ABSOLUTE MAP POSE
 *
 *  Inline ToF emergency stop with time-based debounce (TOF_DEBOUNCE_MS).
 *  Updates current_x_mm / current_y_mm from encoder odometry.
 * ══════════════════════════════════════════════════════════════ */
void GoTo(float target_x, float target_y, float target_theta_deg)
{
    float dx       = target_x - current_x_mm;
    float dy       = target_y - current_y_mm;
    float distance = sqrtf(dx * dx + dy * dy);
    if (distance < 1.0f) return;

    /* Step 1: align heading toward target */
    float bearing_deg    = atan2f(dy, dx) * (180.0f / (float)M_PI);
    float first_turn_deg = NormalizeAngleDeg(bearing_deg - current_heading_deg);
    Turn_Degrees(first_turn_deg);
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
#if DEBUG_TRACE
            printf("[GOTO] tof mm=%u status=0\r\n", (unsigned)tof_distance_mm);
#endif
        } else {
#if DEBUG_TRACE
            printf("[GOTO] tof INVALID status=%u mm=%u\r\n",
                   (unsigned)RangingData.RangeStatus, (unsigned)RangingData.RangeMilliMeter);
#endif
            tof_obstacle_active = 0u;
        }

        if (tof_obstacle_active && (HAL_GetTick() - tof_obstacle_since) >= TOF_DEBOUNCE_MS)
        {
            tof_obstacle_active = 0u;
#if DEBUG_TRACE
            printf("[GOTO] obstacle stop at %u mm\r\n", (unsigned)tof_distance_mm);
#endif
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
            return;                        /* early return — let caller rescan */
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

    /* Snap to target if within tight tolerance — eliminates residual drift */
    float snap_dx   = target_x - current_x_mm;
    float snap_dy   = target_y - current_y_mm;
    float snap_dist = sqrtf(snap_dx * snap_dx + snap_dy * snap_dy);
    if (snap_dist < 15.0f) {
        current_x_mm = target_x;
        current_y_mm = target_y;
    }

}

/* ══════════════════════════════════════════════════════════════
 *  NavigatePath
 * ══════════════════════════════════════════════════════════════ */
typedef enum {
    NAV_STATE_SCAN,
    NAV_STATE_COMPUTE_WP,
    NAV_STATE_GOTO_WAYPOINT,
    NAV_STATE_GOTO_GOAL,
    NAV_STATE_GOAL_REACHED,
    NAV_STATE_FAILED
} NavState_t;

void NavigatePath(float goal_x, float goal_y, float goal_theta_deg)
{
    (void)goal_theta_deg;

    NavState_t state    = NAV_STATE_SCAN;
    uint8_t    iteration = 0;
    float      wp_x     = goal_x;
    float      wp_y     = goal_y;

    while (state != NAV_STATE_GOAL_REACHED && state != NAV_STATE_FAILED)
    {
        float dx   = goal_x - current_x_mm;
        float dy   = goal_y - current_y_mm;
        float dist = sqrtf(dx * dx + dy * dy);

        switch (state)
        {
            case NAV_STATE_SCAN:
                if (dist <= PF_GOAL_TOL_MM) {
                    state = NAV_STATE_GOAL_REACHED;
                    break;
                }
                if (iteration >= 20) {
                    state = NAV_STATE_FAILED;
                    break;
                }
#if DEBUG_TRACE
                printf("[NAV] SCAN iter=%u pos=(%.1f,%.1f) dist=%.1f\r\n",
                       (unsigned)iteration, current_x_mm, current_y_mm, dist);
#endif
                Scan_Clear();
                Scan_FullSweep(360.0f, 33u);
                HAL_Delay(100);
                {
                    char telem[64];
                    snprintf(telem, sizeof(telem),
                             "POSE:x=%.1f,y=%.1f,h=%.1f,state=SCAN\n",
                             current_x_mm, current_y_mm, current_heading_deg);
                    Telem_Send(telem);
                }
                iteration++;
                state = NAV_STATE_COMPUTE_WP;
                break;

            case NAV_STATE_COMPUTE_WP:
                if (dist <= PF_GOAL_TOL_MM) {
                    state = NAV_STATE_GOAL_REACHED;
                    break;
                }
                wp_x = goal_x;
                wp_y = goal_y;
                {
                    uint8_t clear = Path_ComputeWaypoint(goal_x, goal_y, &wp_x, &wp_y);
#if DEBUG_TRACE
                    printf("[NAV] COMPUTE_WP iter=%u %s\r\n",
                           (unsigned)iteration,
                           clear ? "CLEAR->GOAL" : "BLOCKED->WAYPOINT");
#endif
                    {
                        char telem[96];
                        if (clear) {
                            snprintf(telem, sizeof(telem),
                                     "EVENT:type=PATH_CLEAR,gx=%.1f,gy=%.1f\n",
                                     goal_x, goal_y);
                        } else {
                            snprintf(telem, sizeof(telem),
                                     "EVENT:type=WP_COMPUTED,wx=%.1f,wy=%.1f\n",
                                     wp_x, wp_y);
                        }
                        Telem_Send(telem);
                    }
                    state = clear ? NAV_STATE_GOTO_GOAL : NAV_STATE_GOTO_WAYPOINT;
                }
                break;

            case NAV_STATE_GOTO_WAYPOINT:
#if DEBUG_TRACE
                printf("[NAV] GOTO_WAYPOINT wp=(%.1f,%.1f)\r\n", wp_x, wp_y);
#endif
                GoTo(wp_x, wp_y, 0.0f);
                HAL_Delay(200);
                {
                    char telem[80];
                    snprintf(telem, sizeof(telem),
                             "POSE:x=%.1f,y=%.1f,h=%.1f,state=GOTO_WAYPOINT\n",
                             current_x_mm, current_y_mm, current_heading_deg);
                    Telem_Send(telem);
                }
                {
                    float wp_dx   = wp_x - current_x_mm;
                    float wp_dy   = wp_y - current_y_mm;
                    float wp_dist = sqrtf(wp_dx * wp_dx + wp_dy * wp_dy);
#if DEBUG_TRACE
                    printf("[NAV] After GOTO_WAYPOINT dist_to_wp=%.1f pos=(%.1f,%.1f)\r\n",
                           wp_dist, current_x_mm, current_y_mm);
#endif
                    if (wp_dist <= PF_GOAL_TOL_MM) {
                        current_x_mm = wp_x;
                        current_y_mm = wp_y;
                    }
                }
                state = NAV_STATE_GOTO_GOAL;
                break;

            case NAV_STATE_GOTO_GOAL:
#if DEBUG_TRACE
                printf("[NAV] GOTO_GOAL goal=(%.1f,%.1f) pos=(%.1f,%.1f)\r\n",
                       goal_x, goal_y, current_x_mm, current_y_mm);
#endif
                GoTo(goal_x, goal_y, 0.0f);
                HAL_Delay(200);
                {
                    char telem[80];
                    snprintf(telem, sizeof(telem),
                             "POSE:x=%.1f,y=%.1f,h=%.1f,state=GOTO_GOAL\n",
                             current_x_mm, current_y_mm, current_heading_deg);
                    Telem_Send(telem);
                }
                {
                    float gdx   = goal_x - current_x_mm;
                    float gdy   = goal_y - current_y_mm;
                    float gdist = sqrtf(gdx * gdx + gdy * gdy);
                    if (gdist <= PF_GOAL_TOL_MM) {
                        state = NAV_STATE_GOAL_REACHED;
                    } else {
                        state = NAV_STATE_SCAN;
                    }
                }
                break;

            default:
                state = NAV_STATE_FAILED;
                break;
        }
    }

    if (state == NAV_STATE_GOAL_REACHED) {
#if DEBUG_TRACE
        printf("[NAV] GOAL_REACHED pos=(%.1f,%.1f)\r\n",
               current_x_mm, current_y_mm);
#endif
        {
            char telem[80];
            snprintf(telem, sizeof(telem),
                     "EVENT:type=GOAL_REACHED,x=%.1f,y=%.1f\n",
                     current_x_mm, current_y_mm);
            Telem_Send(telem);
        }
    } else {
#if DEBUG_TRACE
        printf("[NAV] FAILED after %u iterations\r\n", (unsigned)iteration);
#endif
        {
            char telem[80];
            snprintf(telem, sizeof(telem),
                     "EVENT:type=NAV_FAILED,iter=%u\n",
                     (unsigned)iteration);
            Telem_Send(telem);
        }
    }
}

/* USER CODE END 0 */

/* ══════════════════════════════════════════════════════════════
 *  APPLICATION ENTRY POINT
 * ══════════════════════════════════════════════════════════════ */
int main(void)
{
    /* USER CODE BEGIN 1 */
    /* USER CODE END 1 */

    HAL_Init();

    /* USER CODE BEGIN Init */
    /* USER CODE END Init */

    SystemClock_Config();

    /* USER CODE BEGIN SysInit */
    /* USER CODE END SysInit */

    MX_GPIO_Init();
    MX_TIM1_Init();
    MX_TIM3_Init();
    MX_TIM4_Init();
    MX_USART2_Init();
    MX_I2C2_Init();

    /* USER CODE BEGIN 2 */
    Dev->I2cHandle  = &hi2c2;
    Dev->I2cDevAddr = 0x52;
    HAL_Delay(100);
    LidarInit();
    VL53L0X_SetDeviceAddress(Dev, 0x52);

/* #if DEBUG_TRACE
    VL53L0X_PerformSingleRangingMeasurement(Dev, &RangingData);
    tof_last_status = (uint8_t)RangingData.RangeStatus;
    tof_last_mm     = RangingData.RangeMilliMeter;
    if (RangingData.RangeStatus == 0) {
        printf("[LIDAR] init OK start mm=%u\r\n", (unsigned)RangingData.RangeMilliMeter);
    } else {
        printf("[LIDAR] init WARN status=%u start_mm=%u\r\n",
               (unsigned)RangingData.RangeStatus, (unsigned)RangingData.RangeMilliMeter);

#endif */

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);

    /* Forward direction */
    HAL_GPIO_WritePin(MA_Dir1_GPIO_Port, MA_Dir1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MA_Dir2_GPIO_Port, MA_Dir2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MB_Dir1_GPIO_Port, MB_Dir1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MB_Dir2_GPIO_Port, MB_Dir2_Pin, GPIO_PIN_SET);

    HAL_Delay(1000);

#if RUN_TURN_360_CALIBRATION
    printf("Turn calibration start\r\n");
    printf("Commanded turn: 360.0 deg\r\n");
    Turn_Degrees(360.0f);
    printf("Measured turn: %.2f deg\r\n", last_turn_exec_deg);
    printf("Final heading: %.2f deg\r\n", current_heading_deg);
    while (1) {
        HAL_Delay(1000);
    }
#else
    NavigatePath(TARGET_GOAL_X_MM, TARGET_GOAL_Y_MM, TARGET_GOAL_HDG_DEG);
#endif
while(1){}


    /* USER CODE END 2 */

    /* USER CODE END 3 */
}

/* ══════════════════════════════════════════════════════════════
 *  PERIPHERAL INIT — unchanged from original project
 * ══════════════════════════════════════════════════════════════ */

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState            = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue      = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL          = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK  | RCC_CLOCKTYPE_SYSCLK
                                     | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
        Error_Handler();
}

static void MX_I2C2_Init(void)
{
    hi2c2.Instance                = I2C2;
    hi2c2.Init.ClockSpeed         = 100000;
    hi2c2.Init.DutyCycle          = I2C_DUTYCYCLE_2;
    hi2c2.Init.OwnAddress1        = 0;
    hi2c2.Init.AddressingMode     = I2C_ADDRESSINGMODE_7BIT;
    hi2c2.Init.DualAddressMode    = I2C_DUALADDRESS_DISABLE;
    hi2c2.Init.OwnAddress2        = 0;
    hi2c2.Init.GeneralCallMode    = I2C_GENERALCALL_DISABLE;
    hi2c2.Init.NoStretchMode      = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c2) != HAL_OK) Error_Handler();
}

static void MX_TIM1_Init(void)
{
    TIM_ClockConfigTypeDef        sClockSourceConfig  = {0};
    TIM_MasterConfigTypeDef       sMasterConfig       = {0};
    TIM_OC_InitTypeDef            sConfigOC           = {0};
    TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

    htim1.Instance               = TIM1;
    /* HSE 72 MHz / (71 + 1) = 1 MHz timer clock; with Period=999 this gives 1 kHz PWM. */
    htim1.Init.Prescaler         = 71;
    htim1.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim1.Init.Period            = 999;
    htim1.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim1) != HAL_OK) Error_Handler();

    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK) Error_Handler();
    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) Error_Handler();

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK) Error_Handler();

    sConfigOC.OCMode       = TIM_OCMODE_PWM1;
    sConfigOC.Pulse        = 0;
    sConfigOC.OCPolarity   = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
    sConfigOC.OCFastMode   = TIM_OCFAST_DISABLE;
    sConfigOC.OCIdleState  = TIM_OCIDLESTATE_RESET;
    sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK) Error_Handler();

    sBreakDeadTimeConfig.OffStateRunMode  = TIM_OSSR_DISABLE;
    sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
    sBreakDeadTimeConfig.LockLevel        = TIM_LOCKLEVEL_OFF;
    sBreakDeadTimeConfig.DeadTime         = 0;
    sBreakDeadTimeConfig.BreakState       = TIM_BREAK_DISABLE;
    sBreakDeadTimeConfig.BreakPolarity    = TIM_BREAKPOLARITY_HIGH;
    sBreakDeadTimeConfig.AutomaticOutput  = TIM_AUTOMATICOUTPUT_DISABLE;
    if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK) Error_Handler();

    HAL_TIM_MspPostInit(&htim1);
}

static void MX_TIM3_Init(void)
{
    TIM_Encoder_InitTypeDef sConfig       = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};

    htim3.Instance               = TIM3;
    htim3.Init.Prescaler         = 0;
    htim3.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim3.Init.Period            = 65535;
    htim3.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    sConfig.EncoderMode          = TIM_ENCODERMODE_TI12;
    sConfig.IC1Polarity          = TIM_ICPOLARITY_RISING;
    sConfig.IC1Selection         = TIM_ICSELECTION_DIRECTTI;
    sConfig.IC1Prescaler         = TIM_ICPSC_DIV1;
    sConfig.IC1Filter            = 0;
    sConfig.IC2Polarity          = TIM_ICPOLARITY_RISING;
    sConfig.IC2Selection         = TIM_ICSELECTION_DIRECTTI;
    sConfig.IC2Prescaler         = TIM_ICPSC_DIV1;
    sConfig.IC2Filter            = 0;
    if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK) Error_Handler();

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK) Error_Handler();
}

static void MX_TIM4_Init(void)
{
    TIM_Encoder_InitTypeDef sConfig       = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};

    htim4.Instance               = TIM4;
    htim4.Init.Prescaler         = 0;
    htim4.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim4.Init.Period            = 65535;
    htim4.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    sConfig.EncoderMode          = TIM_ENCODERMODE_TI12;
    sConfig.IC1Polarity          = TIM_ICPOLARITY_RISING;
    sConfig.IC1Selection         = TIM_ICSELECTION_DIRECTTI;
    sConfig.IC1Prescaler         = TIM_ICPSC_DIV1;
    sConfig.IC1Filter            = 0;
    sConfig.IC2Polarity          = TIM_ICPOLARITY_RISING;
    sConfig.IC2Selection         = TIM_ICSELECTION_DIRECTTI;
    sConfig.IC2Prescaler         = TIM_ICPSC_DIV1;
    sConfig.IC2Filter            = 0;
    if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK) Error_Handler();

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK) Error_Handler();
}

static void MX_USART2_Init(void)
{
    husart2.Instance        = USART2;
    husart2.Init.BaudRate   = 115200;
    husart2.Init.WordLength = USART_WORDLENGTH_8B;
    husart2.Init.StopBits   = USART_STOPBITS_1;
    husart2.Init.Parity     = USART_PARITY_NONE;
    husart2.Init.Mode       = USART_MODE_TX_RX;
    if (HAL_USART_Init(&husart2) != HAL_OK) Error_Handler();

    /* Force async mode — clear CLKEN, CPOL, CPHA, LBCL bits in CR2
     * HAL_USART_Init on STM32F1 sets sync clock bits internally,
     * this clears them so the peripheral behaves as plain async UART */
    USART2->CR2 &= ~(USART_CR2_CLKEN | USART_CR2_CPOL |
                     USART_CR2_CPHA  | USART_CR2_LBCL);
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* ── USART2 TX = PA2 (AF push-pull), RX = PA3 (input float) ── */
    GPIO_InitStruct.Pin   = GPIO_PIN_2;         // TX
    GPIO_InitStruct.Mode  = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin  = GPIO_PIN_3;          // RX
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* ── rest of your existing GPIO init below ── */
    HAL_GPIO_WritePin(GPIOB, MA_Dir2_Pin | MA_Dir1_Pin | MB_Dir1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MB_Dir2_GPIO_Port, MB_Dir2_Pin, GPIO_PIN_RESET);

    GPIO_InitStruct.Pin   = MA_Dir2_Pin | MA_Dir1_Pin | MB_Dir1_Pin;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_InitStruct.Pin   = MB_Dir2_Pin;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(MB_Dir2_GPIO_Port, &GPIO_InitStruct);

    GPIO_InitStruct.Pin  = JACK_SIG_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(JACK_SIG_GPIO_Port, &GPIO_InitStruct);
}
/* USER CODE BEGIN 4 */
/* USER CODE END 4 */

void Error_Handler(void)
{
    /* USER CODE BEGIN Error_Handler_Debug */
    __disable_irq();
    while (1) {}
    /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    /* USER CODE BEGIN 6 */
    /* USER CODE END 6 */
}
#endif

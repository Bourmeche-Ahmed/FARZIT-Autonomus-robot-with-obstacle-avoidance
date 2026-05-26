/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : VFH+ Obstacle Avoidance — STM32 HAL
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

/* ── VFH+ Valley descriptor ── */
typedef struct {
    uint8_t sector_start;   /* first open sector index (0-based) */
    uint8_t sector_end;     /* last  open sector index (0-based) */
    float   center_deg;     /* world-frame center heading          */
    float   width_deg;      /* angular width of valley             */
} VFH_Valley_t;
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
#define DT                   (LOOP_MS / 1000.0f)

#define PWM_SLEW_STEP        5.0f
#define DECEL_ZONE_MM        150.0f
#define DECEL_PWM_FACTOR     0.75f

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
#define WHEELBASE_MM         79.0f
#define TURN_TOLERANCE_DEG   0.1f
#define TURN_SPEED_SCALE     0.40f
#define TURN_SLEW_STEP       (PWM_SLEW_STEP * 0.175f)
#define PWM_MIN_MOVE_TURN    150.0f

/* ─────────────────────────────────────────────────────────────
 *  TEST MODE
 * ───────────────────────────────────────────────────────────── */
#define RUN_TURN_360_CALIBRATION  0

/* ─────────────────────────────────────────────────────────────
 *  ABSOLUTE MAP INITIAL POSE
 * ───────────────────────────────────────────────────────────── */
#define INIT_X_MM            0.0f
#define INIT_Y_MM            0.0f
#define INIT_THETA_DEG       0.0f

/* ─────────────────────────────────────────────────────────────
 *  SCAN STORAGE
 * ───────────────────────────────────────────────────────────── */
#define SCAN_MAX_POINTS      200

/* ─────────────────────────────────────────────────────────────
 *  VFH+ PARAMETERS
 * ───────────────────────────────────────────────────────────── */
#define VFH_SECTOR_COUNT      72               /* 360° / 5° per sector          */
#define VFH_SECTOR_WIDTH_DEG  5.0f
#define VFH_ROBOT_RADIUS_MM   55.0f            /* 50 mm half-width + 5 mm margin */
#define VFH_SAFETY_DIST_MM    400.0f           /* beyond this → density = 0      */
#define VFH_MIN_VALLEY_DEG    25.0f            /* minimum open arc to be a valley */
#define VFH_SECTOR_THRESHOLD  5.0f             /* binary threshold after smoothing */
#define VFH_GOAL_WEIGHT       0.7f             /* goal-bearing weight in scoring  */
#define VFH_WIDTH_WEIGHT      0.2f             /* valley-width weight             */
#define VFH_DIST_WEIGHT       0.1f             /* obstacle-distance weight        */
#define VFH_SMOOTHING_FACTOR  2                /* ±sectors for moving average     */
#define VFH_MAX_VALLEYS       20

/* ─────────────────────────────────────────────────────────────
 *  NAVIGATION PARAMETERS
 * ───────────────────────────────────────────────────────────── */
#define PF_GOAL_TOL_MM        30.0f
#define PATH_SAFE_MARGIN      130.0f
#define PATH_CORRIDOR_MM      60.0f            /* robot width + buffer            */
#define OBSTACLE_DETECT_MM    180.0f           /* ToF inline emergency stop       */
#define PATH_MIN_PROJ_MM      30.0f

/* ─────────────────────────────────────────────────────────────
 *  GOAL DEFINITION — edit these to change the target pose
 * ───────────────────────────────────────────────────────────── */
#define TARGET_GOAL_X_MM      700.0f
#define TARGET_GOAL_Y_MM      0.0f
#define TARGET_GOAL_HDG_DEG   0.0f

/* ─────────────────────────────────────────────────────────────
 *  GoTo flags
 * ───────────────────────────────────────────────────────────── */
#define GOTO_NO_FINAL_TURN    0
#define GOTO_FINAL_TURN       1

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

/* ── Scan storage ── */
uint16_t scan_distances[SCAN_MAX_POINTS];
float    scan_angles[SCAN_MAX_POINTS];

/* ── VFH+ histogram arrays ── */
float         vfh_raw_hist[VFH_SECTOR_COUNT];      /* raw polar density        */
float         vfh_smooth_hist[VFH_SECTOR_COUNT];   /* smoothed density         */
uint8_t       vfh_binary[VFH_SECTOR_COUNT];        /* 1 = blocked, 0 = open    */
VFH_Valley_t  vfh_valleys[VFH_MAX_VALLEYS];
uint8_t       vfh_valley_count = 0;
float         vfh_prev_heading = -999.0f;           /* hysteresis reference     */
volatile float last_turn_exec_deg = 0.0f;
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
/* Core motion */
void    Turn_Degrees(float degrees);
void    GoTo(float target_x, float target_y, float target_theta_deg, uint8_t do_final_turn);

/* VFH+ pipeline */
void    VFH_ScanSector(float target_heading_deg);
void    VFH_BuildHistogramFromScan(void);
void    VFH_SmoothHistogram(void);
void    VFH_FindValleys(void);
float   VFH_SelectHeading(float goal_bearing);
uint8_t VFH_ScanAndPlan(float goal_x, float goal_y, float *best_heading);
void    NavigateVFH(float goal_x, float goal_y, float goal_theta_deg);

/* Helpers */
static float    ClampFloat(float value, float min_val, float max_val);
static float    NormalizeAngleDeg(float angle_deg);
static float    SlewLimit(float target, float previous, float max_step);
static void     PID_Init(PID_t *pid, float kp, float ki, float kd, float out_min, float out_max);
static void     PID_Reset(PID_t *pid);
static float    PID_Update(PID_t *pid, float setpoint, float measured, float dt);
static void     Encoder_Update(TIM_HandleTypeDef *htim, int16_t *prev_raw, volatile int32_t *total);
static float    CalibrateEncoderCount(int32_t raw, float sign, float scale);
static uint16_t ToF_MedianRead3(void);
static uint16_t VFH_ReadToFOnce(void);
static void     VFH_ClearScanBuffers(void);
static void     VFH_StoreScanPoint(uint16_t distance_mm, float heading_deg);
static void     Turn_Degrees_WithScan(float degrees, uint32_t sample_period_ms);
static void     VFH_ContinuousFullSweep(void);
static float    CheckPathObstacle(float target_x, float target_y);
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
static uint16_t ToF_MedianRead3(void)
{
    uint16_t r[3];
    for (uint8_t i = 0; i < 3; i++) {
        Dev->I2cDevAddr = 0x52;
        VL53L0X_PerformSingleRangingMeasurement(Dev, &RangingData);
        // In ToF_MedianRead3:
        r[i] = (RangingData.RangeStatus == 0) ? RangingData.RangeMilliMeter : 8190;
        HAL_Delay(35);
    }
    uint16_t a = r[0], b = r[1], c = r[2];
    if      ((a <= b && b <= c) || (c <= b && b <= a)) return b;
    else if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
    else                                                return c;
}

static uint16_t VFH_ReadToFOnce(void)
{
    Dev->I2cDevAddr = 0x52;
    VL53L0X_PerformSingleRangingMeasurement(Dev, &RangingData);
    return (RangingData.RangeStatus == 0) ? RangingData.RangeMilliMeter : 8190;
}

static void VFH_ClearScanBuffers(void)
{
    scan_count = 0;
    for (uint16_t i = 0; i < SCAN_MAX_POINTS; i++) {
        scan_distances[i] = 0;
        scan_angles[i]    = 0.0f;
    }
}

static void VFH_StoreScanPoint(uint16_t distance_mm, float heading_deg)
{
    if (distance_mm >= 20 && distance_mm < 2000 && scan_count < SCAN_MAX_POINTS) {
        scan_distances[scan_count] = distance_mm;
        scan_angles[scan_count]    = heading_deg;
        scan_count++;
    }
}

static void Turn_Degrees_WithScan(float degrees, uint32_t sample_period_ms)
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

    /* Capture the starting direction before motion begins. */
    VFH_StoreScanPoint(VFH_ReadToFOnce(), start_heading_deg);

    /* Kick-start pulse */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, PWM_MIN_MOVE_TURN + 100);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, PWM_MIN_MOVE_TURN + 100);
    HAL_Delay(120);

    while (1)
    {
        uint32_t now_ms = HAL_GetTick();

        Encoder_Update(&htim3, &prev_raw_A, &encoder_count_A);
        Encoder_Update(&htim4, &prev_raw_B, &encoder_count_B);

        float enc_A   = CalibrateEncoderCount(encoder_count_A, ENCODER_A_SIGN, ENCODER_A_SCALE);
        float enc_B   = CalibrateEncoderCount(encoder_count_B, ENCODER_B_SIGN, ENCODER_B_SCALE);
        float ticks_A = fabsf(enc_A);
        float ticks_B = fabsf(enc_B);
        float avg_ticks = (ticks_A + ticks_B) / 2.0f;

        float sweep_deg = avg_ticks * MM_PER_TICK / ((float)M_PI * WHEELBASE_MM) * 360.0f;

        if ((now_ms >= next_sample_ms) && (scan_count < SCAN_MAX_POINTS)) {
            float sample_heading = NormalizeAngleDeg(start_heading_deg +
                                                     (degrees > 0.0f ? sweep_deg : -sweep_deg));
            VFH_StoreScanPoint(VFH_ReadToFOnce(), sample_heading);
            next_sample_ms = now_ms + sample_period_ms;
        }

        if (avg_ticks >= arc_ticks || sweep_deg >= abs_degrees || scan_count >= SCAN_MAX_POINTS) {
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);

            float exec_deg = (avg_ticks * MM_PER_TICK) / ((float)M_PI * WHEELBASE_MM) * 360.0f;
            if (degrees < 0.0f) exec_deg = -exec_deg;
            last_turn_exec_deg = exec_deg;
            current_heading_deg = NormalizeAngleDeg(start_heading_deg + exec_deg);
            break;
        }

        float delta_A = ticks_A - last_count_A;
        float delta_B = ticks_B - last_count_B;
        last_count_A  = ticks_A;
        last_count_B  = ticks_B;

        filtered_speed_A = 0.3f * filtered_speed_A + 0.7f * (fabsf(delta_A) / DT);
        filtered_speed_B = 0.3f * filtered_speed_B + 0.7f * (fabsf(delta_B) / DT);

        float speed_setpoint = PID_Update(&pid_dist, arc_ticks, avg_ticks, DT) * TURN_SPEED_SCALE;

        float balance_error = filtered_speed_A - filtered_speed_B;
        float balance_corr  = ClampFloat(SPEED_BALANCE_KP * fabsf(balance_error),
                                         0.0f, SPEED_BALANCE_MAX);

        float pwm_A = speed_setpoint * FF_GAIN
                    + PID_Update(&pid_speed_A, speed_setpoint, filtered_speed_A, DT);
        float pwm_B = speed_setpoint * FF_GAIN
                    + PID_Update(&pid_speed_B, speed_setpoint, filtered_speed_B, DT);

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

        HAL_Delay(LOOP_MS);
    }

    /* Restore forward direction for the navigation phase. */
    HAL_GPIO_WritePin(MA_Dir1_GPIO_Port, MA_Dir1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MA_Dir2_GPIO_Port, MA_Dir2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MB_Dir1_GPIO_Port, MB_Dir1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MB_Dir2_GPIO_Port, MB_Dir2_Pin, GPIO_PIN_SET);
}

static void VFH_ContinuousFullSweep(void)
{
    VFH_ClearScanBuffers();
    Turn_Degrees_WithScan(360.0f, 33u);
}

/* ══════════════════════════════════════════════════════════════
 *  CheckPathObstacle
 *
 *  Checks scan_distances/scan_angles for obstacles in the
 *  corridor between current position and (target_x, target_y).
 *  Returns safe travel distance (full_dist if clear).
 * ══════════════════════════════════════════════════════════════ */
static float CheckPathObstacle(float target_x, float target_y)
{
    float dx        = target_x - current_x_mm;
    float dy        = target_y - current_y_mm;
    float full_dist = sqrtf(dx * dx + dy * dy);
    if (full_dist < 1.0f) return full_dist;

    float ux = dx / full_dist;
    float uy = dy / full_dist;

    float   closest = full_dist;
    uint8_t found   = 0;

    for (uint16_t i = 0; i < scan_count; i++)
    {
        /* Convert polar scan point to absolute cartesian */
        float ang_rad = scan_angles[i] * ((float)M_PI / 180.0f);
        float obs_x   = current_x_mm + (float)scan_distances[i] * cosf(ang_rad);
        float obs_y   = current_y_mm + (float)scan_distances[i] * sinf(ang_rad);

        float ox   = obs_x - current_x_mm;
        float oy   = obs_y - current_y_mm;
        float proj = ox * ux + oy * uy;

        if (proj < PATH_MIN_PROJ_MM || proj > full_dist) continue;

        float perp = fabsf(ox * uy - oy * ux);
        if (perp < PATH_CORRIDOR_MM && proj < closest) {
            closest = proj;
            found   = 1;
        }
    }

    if (found) {
        float safe = closest - PATH_SAFE_MARGIN;
        return (safe < 0.0f) ? 0.0f : safe;
    }
    return full_dist;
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

    while (1)
    {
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

        filtered_speed_A = 0.3f * filtered_speed_A + 0.7f * (fabsf(delta_A) / DT);
        filtered_speed_B = 0.3f * filtered_speed_B + 0.7f * (fabsf(delta_B) / DT);

        float speed_setpoint = PID_Update(&pid_dist, arc_ticks, avg_ticks, DT) * TURN_SPEED_SCALE;

        float balance_error = filtered_speed_A - filtered_speed_B;
        float balance_corr  = ClampFloat(SPEED_BALANCE_KP * fabsf(balance_error),
                                         0.0f, SPEED_BALANCE_MAX);

        float pwm_A = speed_setpoint * FF_GAIN
                    + PID_Update(&pid_speed_A, speed_setpoint, filtered_speed_A, DT);
        float pwm_B = speed_setpoint * FF_GAIN
                    + PID_Update(&pid_speed_B, speed_setpoint, filtered_speed_B, DT);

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

        HAL_Delay(LOOP_MS);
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
 *  Inline ToF emergency stop with 3-reading debounce.
 *  Updates current_x_mm / current_y_mm from encoder odometry.
 * ══════════════════════════════════════════════════════════════ */
void GoTo(float target_x, float target_y, float target_theta_deg, uint8_t do_final_turn)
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

    uint8_t tof_debounce = 0;

    /* Step 3: drive straight */
    while (1)
    {
        /* ── Inline ToF emergency stop (3-reading debounce) ── */
        Dev->I2cDevAddr = 0x52;
        VL53L0X_PerformSingleRangingMeasurement(Dev, &RangingData);
        tof_distance_mm = RangingData.RangeMilliMeter;

        if (tof_distance_mm > 20 && tof_distance_mm < OBSTACLE_DETECT_MM) {
            tof_debounce++;
        } else {
            tof_debounce = 0;
        }

        if (tof_debounce >= 3)
        {
            tof_debounce = 0;
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);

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

        filtered_speed_A = 0.3f * filtered_speed_A + 0.7f * (delta_A / DT);
        filtered_speed_B = 0.3f * filtered_speed_B + 0.7f * (delta_B / DT);

        float speed_sp = PID_Update(&pid_dist, distance, dist_mm, DT);

        float balance_error = filtered_speed_A - filtered_speed_B;
        float balance_corr  = ClampFloat(SPEED_BALANCE_KP * fabsf(balance_error),
                                         0.0f, SPEED_BALANCE_MAX);

        float pwm_A = speed_sp * FF_GAIN
                    + PID_Update(&pid_speed_A, speed_sp, filtered_speed_A, DT);
        float pwm_B = speed_sp * FF_GAIN
                    + PID_Update(&pid_speed_B, speed_sp, filtered_speed_B, DT);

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

        HAL_Delay(LOOP_MS);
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

    /* Final heading alignment */
    float dist_err = sqrtf((target_x - current_x_mm) * (target_x - current_x_mm) +
                           (target_y - current_y_mm) * (target_y - current_y_mm));
    if (do_final_turn && dist_err <= STOP_TOLERANCE_MM * 2.0f) {
        HAL_Delay(200);
        float final_turn = NormalizeAngleDeg(target_theta_deg - current_heading_deg);
        Turn_Degrees(final_turn);
    }
}

/* ══════════════════════════════════════════════════════════════
 *  VFH_ScanSector
 *
 *  Turn to target_heading_deg (absolute world frame), settle,
 *  take 3 median-filtered ToF readings, store valid result.
 * ══════════════════════════════════════════════════════════════ */
void VFH_ScanSector(float target_heading_deg)
{
    float turn = NormalizeAngleDeg(target_heading_deg - current_heading_deg);
    if (fabsf(turn) > 1.5f) {
        Turn_Degrees(turn);
        HAL_Delay(80);          /* settle time after turn */
    }

    uint16_t median = ToF_MedianRead3();

    /* Accept readings in sensor's useful range */
    if (median >= 20 && median < 2000 && scan_count < SCAN_MAX_POINTS) {
        scan_distances[scan_count] = median;
        scan_angles[scan_count]    = current_heading_deg; /* use actual post-turn heading */
        scan_count++;
    }
}

/* ══════════════════════════════════════════════════════════════
 *  VFH_BuildHistogramFromScan
 *
 *  Populates vfh_raw_hist[0..71] from scan_distances/angles.
 *
 *  Sector index k covers world-frame angles [k*5, (k+1)*5) °,
 *  remapped so that sector 0 = –180° and sector 71 = +175°.
 *
 *  Density formula:
 *    if dist < VFH_SAFETY_DIST_MM:
 *        density = ((SAFETY_DIST - dist)² / dist²) × certainty
 *    else density = 0
 *
 *  Each reading contributes to a ±1 sector neighbourhood to
 *  model robot width (angular footprint ≈ robot_radius / dist).
 * ══════════════════════════════════════════════════════════════ */
void VFH_BuildHistogramFromScan(void)
{
    /* Zero histogram */
    for (uint8_t k = 0; k < VFH_SECTOR_COUNT; k++)
        vfh_raw_hist[k] = VFH_SECTOR_THRESHOLD + 1.0f;  // default: blocked

    for (uint16_t i = 0; i < scan_count; i++)
    {
        float dist_mm = (float)scan_distances[i];

        /* Only obstacles within safety distance contribute */
        if (dist_mm >= VFH_SAFETY_DIST_MM) continue;

        /* Basic density: obstacle at dist_mm raises histogram */
        float num    = VFH_SAFETY_DIST_MM - dist_mm;
        float density = (num * num) / (dist_mm * dist_mm + 1.0f); /* +1 avoids /0 */

        /* World-frame angle → sector index
         * Sectors 0..71 span –180° to +175° in 5° steps. */
        float norm_angle = NormalizeAngleDeg(scan_angles[i]);     /* –180 .. +180 */
        float shifted    = norm_angle + 180.0f;                   /*    0 .. 360  */
        int16_t center_k = (int16_t)(shifted / VFH_SECTOR_WIDTH_DEG);
        if (center_k >= VFH_SECTOR_COUNT) center_k = 0;

        /* Angular footprint of robot at this range:
         * beta = atan2(VFH_ROBOT_RADIUS_MM, dist_mm) in sectors */
        float beta_deg     = atan2f(VFH_ROBOT_RADIUS_MM, dist_mm) * (180.0f / (float)M_PI);
        int8_t spread      = (int8_t)(beta_deg / VFH_SECTOR_WIDTH_DEG) + 1;

        /* Spread density across the footprint */
        for (int8_t s = -spread; s <= spread; s++)
        {
            int16_t k = center_k + s;
            /* Wrap sector index circularly */
            if (k < 0)               k += VFH_SECTOR_COUNT;
            if (k >= VFH_SECTOR_COUNT) k -= VFH_SECTOR_COUNT;

            /* Weight by angular distance from centre of footprint */
            float weight = 1.0f - (float)abs(s) / ((float)spread + 1.0f);
            vfh_raw_hist[k] += density * weight;
        }
    }
}

/* ══════════════════════════════════════════════════════════════
 *  VFH_SmoothHistogram
 *
 *  Circular moving average over ±VFH_SMOOTHING_FACTOR sectors,
 *  then threshold to binary blocked/open.
 * ══════════════════════════════════════════════════════════════ */
void VFH_SmoothHistogram(void)
{
    int8_t half = VFH_SMOOTHING_FACTOR;
    int8_t full = 2 * half + 1;

    for (uint8_t k = 0; k < VFH_SECTOR_COUNT; k++)
    {
        float sum = 0.0f;
        for (int8_t s = -half; s <= half; s++)
        {
            int16_t idx = (int16_t)k + s;
            if (idx < 0)                idx += VFH_SECTOR_COUNT;
            if (idx >= VFH_SECTOR_COUNT) idx -= VFH_SECTOR_COUNT;
            sum += vfh_raw_hist[idx];
        }
        vfh_smooth_hist[k] = sum / (float)full;
    }

    /* Binary classification */
    for (uint8_t k = 0; k < VFH_SECTOR_COUNT; k++)
        vfh_binary[k] = (vfh_smooth_hist[k] > VFH_SECTOR_THRESHOLD) ? 1u : 0u;
}

/* ══════════════════════════════════════════════════════════════
 *  VFH_FindValleys
 *
 *  Scans vfh_binary for consecutive open (0) sectors.
 *  Records valleys that are at least VFH_MIN_VALLEY_DEG wide.
 *  Stores world-frame center heading in each VFH_Valley_t.
 *
 *  The scan wraps around (sector 71 → sector 0) to catch
 *  valleys that straddle the ±180° boundary.
 * ══════════════════════════════════════════════════════════════ */
void VFH_FindValleys(void)
{
    vfh_valley_count = 0;

    /* Walk sectors 0..143 (double wrap to detect boundary valleys).
     * Only store the valley if its end is in 0..71. */
    uint8_t  in_valley    = 0;
    uint8_t  val_start    = 0;
    uint16_t val_len      = 0;
    uint8_t first_val_start = 255;

    for (uint16_t k = 0; k < (uint16_t)(VFH_SECTOR_COUNT * 2); k++)
    {
        uint8_t idx   = (uint8_t)(k % VFH_SECTOR_COUNT);
        uint8_t open  = (vfh_binary[idx] == 0) ? 1u : 0u;

        if (open && !in_valley) {
            val_start  = idx;
            if (first_val_start == 255) first_val_start = idx;
               // If we're in the second pass and hit the start again, stop
            if (k >= VFH_SECTOR_COUNT && idx == first_val_start) break;
            val_len    = 1;
            in_valley  = 1;
        } else if (open && in_valley) {
            val_len++;
        } else if (!open && in_valley) {
            /* Valley ended — check width */
            float width_deg = (float)val_len * VFH_SECTOR_WIDTH_DEG;

            if (width_deg >= VFH_MIN_VALLEY_DEG && vfh_valley_count < VFH_MAX_VALLEYS)
            {
                uint8_t val_end = (uint8_t)((k - 1) % VFH_SECTOR_COUNT);

                /* Compute world-frame center heading.
                 * Sector k covers angle: (k * 5) – 180 degrees. */
                float start_deg  = (float)val_start  * VFH_SECTOR_WIDTH_DEG - 180.0f;
                float end_deg    = (float)val_end    * VFH_SECTOR_WIDTH_DEG - 180.0f;
                float center_deg = NormalizeAngleDeg((start_deg + end_deg) / 2.0f);

                vfh_valleys[vfh_valley_count].sector_start = val_start;
                vfh_valleys[vfh_valley_count].sector_end   = val_end;
                vfh_valleys[vfh_valley_count].center_deg   = center_deg;
                vfh_valleys[vfh_valley_count].width_deg    = width_deg;
                vfh_valley_count++;
            }
            in_valley = 0;
            val_len   = 0;
        }

        /* Stop after one full revolution to avoid duplicates */
        if (k == VFH_SECTOR_COUNT && !in_valley) break;
    }
}

/* ══════════════════════════════════════════════════════════════
 *  VFH_SelectHeading
 *
 *  Scores all detected valleys and returns the best world-frame
 *  heading. Scoring weights:
 *    – Goal deviation    : VFH_GOAL_WEIGHT  (0.7)
 *    – Valley width      : VFH_WIDTH_WEIGHT (0.2)  wider = safer
 *    – Obstacle distance : VFH_DIST_WEIGHT  (0.1)  farther = better
 *    – Hysteresis penalty: small cost for deviating from previous
 *
 *  Returns goal_bearing if no valleys exist.
 * ══════════════════════════════════════════════════════════════ */
float VFH_SelectHeading(float goal_bearing)
{
    if (vfh_valley_count == 0) return goal_bearing;

    float best_score   = -1e9f;
    float best_heading = goal_bearing;

    for (uint8_t v = 0; v < vfh_valley_count; v++)
    {
        float candidate;

        /* For wide valleys, steer toward goal inside valley bounds;
         * for narrow valleys, use valley center. */
        if (vfh_valleys[v].width_deg > 40.0f) {
            /* Clamp goal bearing to within valley edges */
        	float v_start = ((float)vfh_valleys[v].sector_start + 0.5f) * VFH_SECTOR_WIDTH_DEG - 180.0f;
        	float v_end   = ((float)vfh_valleys[v].sector_end   + 0.5f) * VFH_SECTOR_WIDTH_DEG - 180.0f;
            float diff_to_start = NormalizeAngleDeg(goal_bearing - v_start);
            float diff_to_end   = NormalizeAngleDeg(v_end - goal_bearing);

            if (diff_to_start >= 0.0f && diff_to_end >= 0.0f) {
                /* Goal is inside valley — drive straight to goal */
                candidate = goal_bearing;
            } else if (diff_to_start < 0.0f) {
                candidate = v_start + VFH_SECTOR_WIDTH_DEG; /* snap to start edge */
            } else {
                candidate = v_end - VFH_SECTOR_WIDTH_DEG;   /* snap to end edge */
            }
        } else {
            candidate = vfh_valleys[v].center_deg;
        }

        /* ── Scoring ── */

        /* Goal deviation score: 1.0 when aligned, 0.0 at 180° off */
        float goal_diff   = fabsf(NormalizeAngleDeg(candidate - goal_bearing));
        float goal_score  = 1.0f - (goal_diff / 180.0f);

        /* Width score: normalised 0..1 (saturates at 180°) */
        float width_score = ClampFloat(vfh_valleys[v].width_deg / 180.0f, 0.0f, 1.0f);

        /* Distance score: find mean smoothed density across valley (lower = farther) */
        float mean_density = 0.0f;
        for (uint8_t s = vfh_valleys[v].sector_start; s != vfh_valleys[v].sector_end;  )
        {
            mean_density += vfh_smooth_hist[s];
            s = (uint8_t)((s + 1) % VFH_SECTOR_COUNT);
        }
        mean_density /= (float)(vfh_valleys[v].width_deg / VFH_SECTOR_WIDTH_DEG + 1.0f);
        float dist_score = 1.0f - ClampFloat(mean_density / 20.0f, 0.0f, 1.0f);

        /* Hysteresis: penalise large changes from previous heading */
        float hysteresis_penalty = 0.0f;
        if (vfh_prev_heading > -998.0f) {
            float jump = fabsf(NormalizeAngleDeg(candidate - vfh_prev_heading));
            hysteresis_penalty = (jump / 180.0f) * 0.15f;
        }

        float score = VFH_GOAL_WEIGHT  * goal_score
                    + VFH_WIDTH_WEIGHT * width_score
                    + VFH_DIST_WEIGHT  * dist_score
                    - hysteresis_penalty;

        if (score > best_score) {
            best_score   = score;
            best_heading = candidate;
        }
    }

    vfh_prev_heading = best_heading;
    return best_heading;
}

/* ══════════════════════════════════════════════════════════════
 *  VFH_ScanAndPlan
 *
 *  Single continuous 360° sweep:
 *    1. Rotate once around the robot
 *    2. Sample the ToF sensor every 5°
 *    3. Build + smooth histogram
 *    4. Find valleys + select best heading
 *    5. Check if path along selected heading is clear
 *
 *  *best_heading : world-frame heading selected by VFH+
 *  Returns 1 if path to GOAL is clear, 0 if re-routing needed.
 * ══════════════════════════════════════════════════════════════ */
uint8_t VFH_ScanAndPlan(float goal_x, float goal_y, float *best_heading)
{
    float dx      = goal_x - current_x_mm;
    float dy      = goal_y - current_y_mm;
    float bearing = atan2f(dy, dx) * (180.0f / (float)M_PI);
    float dist    = sqrtf(dx * dx + dy * dy);

    VFH_ContinuousFullSweep();

    /* Build VFH+ pipeline from the full 360° data set. */
    VFH_BuildHistogramFromScan();
    VFH_SmoothHistogram();
    VFH_FindValleys();

    /* Select best heading */
    float candidate = VFH_SelectHeading(bearing);
    *best_heading = candidate;

    /* Is the path along this heading clear to the goal? */
    float cand_rad = candidate * ((float)M_PI / 180.0f);
    float test_x   = current_x_mm + dist * cosf(cand_rad);
    float test_y   = current_y_mm + dist * sinf(cand_rad);
    float safe     = CheckPathObstacle(test_x, test_y);

    float goal_bearing_dev = fabsf(NormalizeAngleDeg(candidate - bearing));

    if (safe >= dist - 1.0f && goal_bearing_dev <= 10.0f) {
        return 1;
    }

    return 0;
}

/* ══════════════════════════════════════════════════════════════
 *  NavigateVFH — main navigation loop
 *
 *  Iterates up to 15 times:
 *    1. Check goal tolerance
 *    2. VFH_ScanAndPlan → get best_heading + clear flag
 *    3a. If clear path → GoTo goal directly
 *    3b. If blocked   → GoTo waypoint along best_heading
 *    4. Rescan from new position
 * ══════════════════════════════════════════════════════════════ */
void NavigateVFH(float goal_x, float goal_y, float goal_theta_deg)
{
    vfh_prev_heading = -999.0f;   /* reset hysteresis at start of mission */

    for (uint8_t iteration = 0; iteration < 15; iteration++)
    {
        /* ── Goal check ── */
        float dx   = goal_x - current_x_mm;
        float dy   = goal_y - current_y_mm;
        float dist = sqrtf(dx * dx + dy * dy);

        if (dist <= PF_GOAL_TOL_MM) {
            float ft = NormalizeAngleDeg(goal_theta_deg - current_heading_deg);
            if (fabsf(ft) > 2.0f) Turn_Degrees(ft);
            return;
        }

        /* ── VFH+ scan and plan ── */
        float   best_heading = atan2f(dy, dx) * (180.0f / (float)M_PI);
        uint8_t is_clear     = VFH_ScanAndPlan(goal_x, goal_y, &best_heading);
        HAL_Delay(100);

        /* Re-evaluate distance after the scan turn.
         * The scan result decides whether we go straight or step to a waypoint. */
        dx   = goal_x - current_x_mm;
        dy   = goal_y - current_y_mm;
        dist = sqrtf(dx * dx + dy * dy);

        if (dist <= PF_GOAL_TOL_MM) {
            float ft = NormalizeAngleDeg(goal_theta_deg - current_heading_deg);
            if (fabsf(ft) > 2.0f) Turn_Degrees(ft);
            return;
        }

        if (is_clear)
        {
            GoTo(goal_x, goal_y, goal_theta_deg, GOTO_FINAL_TURN);
            HAL_Delay(200);

            dx   = goal_x - current_x_mm;
            dy   = goal_y - current_y_mm;
            dist = sqrtf(dx * dx + dy * dy);

            if (dist <= PF_GOAL_TOL_MM) {
                float ft = NormalizeAngleDeg(goal_theta_deg - current_heading_deg);
                if (fabsf(ft) > 2.0f) Turn_Degrees(ft);
                return;
            }

            /* Path changed while driving; scan again from the new pose. */
            continue;
        }

        /* Blocked: take the farthest safe step along the selected heading, then rescan. */
        float bh_rad  = best_heading * ((float)M_PI / 180.0f);
        float test_x  = current_x_mm + dist * cosf(bh_rad);
        float test_y  = current_y_mm + dist * sinf(bh_rad);
        float wp_dist  = CheckPathObstacle(test_x, test_y);

        if (wp_dist > dist) wp_dist = dist;

        float wp_x    = current_x_mm + wp_dist * cosf(bh_rad);
        float wp_y    = current_y_mm + wp_dist * sinf(bh_rad);

        GoTo(wp_x, wp_y, current_heading_deg, GOTO_NO_FINAL_TURN);
        HAL_Delay(200);

        /* Loop continues: next iteration scans again from the waypoint pose. */
    }

    /* Max iterations reached — best-effort final heading alignment */
    float ft = NormalizeAngleDeg(goal_theta_deg - current_heading_deg);
    if (fabsf(ft) > 2.0f) Turn_Degrees(ft);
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
    /* ── Run VFH+ navigation to goal ── */
    NavigateVFH(TARGET_GOAL_X_MM, TARGET_GOAL_Y_MM, TARGET_GOAL_HDG_DEG);
#endif
    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1)
    {
        /* USER CODE END WHILE */
        /* USER CODE BEGIN 3 */
        jack_pin_state = HAL_GPIO_ReadPin(JACK_SIG_GPIO_Port, JACK_SIG_Pin);
        HAL_Delay(1000);
    }
    /* USER CODE END 3 */
}

/* ══════════════════════════════════════════════════════════════
 *  PERIPHERAL INIT — unchanged from original project
 * ══════════════════════════════════════════════════════════════ */

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState            = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSI_DIV2;
    RCC_OscInitStruct.PLL.PLLMUL          = RCC_PLL_MUL2;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                     | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK) Error_Handler();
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
    /* 8 MHz / (5 + 1) = 1.333 MHz timer clock; with Period=999 this is ~1.33 kHz PWM.
     * Verify the motor driver's recommended/max PWM frequency before running this change. */
    htim1.Init.Prescaler         = 5;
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
    husart2.Instance         = USART2;
    husart2.Init.BaudRate    = 115200;
    husart2.Init.WordLength  = USART_WORDLENGTH_8B;
    husart2.Init.StopBits    = USART_STOPBITS_1;
    husart2.Init.Parity      = USART_PARITY_NONE;
    husart2.Init.Mode        = USART_MODE_TX_RX;
    husart2.Init.CLKPolarity = USART_POLARITY_LOW;
    husart2.Init.CLKPhase    = USART_PHASE_1EDGE;
    husart2.Init.CLKLastBit  = USART_LASTBIT_DISABLE;
    if (HAL_USART_Init(&husart2) != HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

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

    /* USER CODE BEGIN MX_GPIO_Init_2 */
    GPIO_InitStruct.Pin  = JACK_SIG_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(JACK_SIG_GPIO_Port, &GPIO_InitStruct);
    /* USER CODE END MX_GPIO_Init_2 */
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

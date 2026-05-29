/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f1xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define MA_EncA_Pin GPIO_PIN_6
#define MA_EncA_GPIO_Port GPIOA
#define MA_EncB_Pin GPIO_PIN_7
#define MA_EncB_GPIO_Port GPIOA
#define MA_Dir2_Pin GPIO_PIN_13
#define MA_Dir2_GPIO_Port GPIOB
#define MA_Dir1_Pin GPIO_PIN_14
#define MA_Dir1_GPIO_Port GPIOB
#define MB_Dir1_Pin GPIO_PIN_15
#define MB_Dir1_GPIO_Port GPIOB
#define MA_PWM_Pin GPIO_PIN_8
#define MA_PWM_GPIO_Port GPIOA
#define MB_PWM_Pin GPIO_PIN_9
#define MB_PWM_GPIO_Port GPIOA
#define MB_Dir2_Pin GPIO_PIN_12
#define MB_Dir2_GPIO_Port GPIOA
#define MB_EncA_Pin GPIO_PIN_6
#define MB_EncA_GPIO_Port GPIOB
#define MB_EncB_Pin GPIO_PIN_7
#define MB_EncB_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */
#define JACK_SIG_Pin GPIO_PIN_0
#define JACK_SIG_GPIO_Port GPIOB
#
/* ------------------------------------------------------------------
 * Project-wide configuration constants moved from main.c
 * (Do not edit these unless you know what you're doing)
 * ------------------------------------------------------------------*/
/* PHYSICAL CALIBRATION */
#define WHEEL_DIAMETER_MM    32.0f
#define CPR                  1345.0f
#define MM_PER_TICK          (((float)M_PI * WHEEL_DIAMETER_MM) / (float)CPR)

#define STOP_TOLERANCE_MM    5.0f

#define ENCODER_A_SIGN       (-1.0f)
#define ENCODER_B_SIGN       (-1.0f)
#define ENCODER_A_SCALE      1.00f
#define ENCODER_B_SCALE      1.00f

/* CONTROL LOOP TIMING */
#define LOOP_MS              10

#define PWM_SLEW_STEP        5.0f
#define DECEL_ZONE_MM        150.0f
#define DECEL_PWM_FACTOR     0.85f

/* PWM LIMITS */
#define PWM_MAX              800.0f
#define PWM_MIN_MOVE         200.0f

/* PID GAINS — OUTER LOOP (Distance) */
#define DIST_KP              4.0f
#define DIST_KI              0.10f
#define DIST_KD              0.05f
#define DIST_OUT_MAX         120.0f

/* PID GAINS — INNER LOOP (Speed) + Feedforward */
#define FF_GAIN              4.0f
#define SPD_KP               1.8f
#define SPD_KI               0.03f
#define SPD_KD               0.05f

#define SPEED_BALANCE_KP     0.60f
#define SPEED_BALANCE_MAX    80.0f

/* TURNING CALIBRATION */
#define WHEELBASE_MM         77.5f
#define TURN_TOLERANCE_DEG   0.1f
#define TURN_SPEED_SCALE     0.40f
#define TURN_SLEW_STEP       (PWM_SLEW_STEP * 0.175f)
#define PWM_MIN_MOVE_TURN    150.0f
#define TOF_DEBOUNCE_MS      25u

/* TIMING DERIVED */
#define DT                   (LOOP_MS / 1000.0f)

/* TEST MODE */
#define RUN_TURN_360_CALIBRATION  0

/* ABSOLUTE MAP INITIAL POSE */
#define INIT_X_MM            0.0f
#define INIT_Y_MM            0.0f
#define INIT_THETA_DEG       0.0f

/* SCAN STORAGE */
#define SCAN_MAX_POINTS      100

/* PATH CORRIDOR PARAMETERS */
#define ROBOT_HALF_WIDTH_MM     40.0f
#define OBSTACLE_HALF_WIDTH_MM  40.0f
#define CORRIDOR_HALF_MM        80.0f
#define SIDE_CLEARANCE_MM       150.0f
#define CLEARANCE_AFTER_MM       200.0f
#define APPROACH_BACK_MM        100.0f
#define PATH_SAFETY_DIST_MM    500.0f
#define PATH_MIN_PROJ_MM      30.0f

/* NAVIGATION PARAMETERS */
#define PF_GOAL_TOL_MM          30.0f
#define BEARING_FILTER_DEG      25.0f
#define OBSTACLE_DETECT_MM    200.0f

/* GOAL DEFINITION */
#define TARGET_GOAL_X_MM      1500.0f
#define TARGET_GOAL_Y_MM      0.0f
#define TARGET_GOAL_HDG_DEG   0.0f

/* ------------------------------------------------------------------ */

/* Externs for HAL handles so modules can reference peripherals */
extern I2C_HandleTypeDef  hi2c2;
extern TIM_HandleTypeDef  htim1;
extern TIM_HandleTypeDef  htim3;
extern TIM_HandleTypeDef  htim4;
extern USART_HandleTypeDef husart2;
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */

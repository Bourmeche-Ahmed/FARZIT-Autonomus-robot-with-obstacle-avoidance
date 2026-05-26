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

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */

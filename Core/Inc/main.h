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
#include "stm32h7xx_hal.h"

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

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define LEDPWR_EN_Pin GPIO_PIN_0
#define LEDPWR_EN_GPIO_Port GPIOC
#define DRV3_BI_Pin GPIO_PIN_0
#define DRV3_BI_GPIO_Port GPIOA
#define DRV3_FI_Pin GPIO_PIN_1
#define DRV3_FI_GPIO_Port GPIOA
#define DRV2_BI_Pin GPIO_PIN_2
#define DRV2_BI_GPIO_Port GPIOA
#define DRV2_FI_Pin GPIO_PIN_3
#define DRV2_FI_GPIO_Port GPIOA
#define MT6701_LEFT_CSN_Pin GPIO_PIN_4
#define MT6701_LEFT_CSN_GPIO_Port GPIOA
#define DRV1_BI_Pin GPIO_PIN_6
#define DRV1_BI_GPIO_Port GPIOA
#define DRV1_FI_Pin GPIO_PIN_7
#define DRV1_FI_GPIO_Port GPIOA
#define DRV1_A_Pin GPIO_PIN_12
#define DRV1_A_GPIO_Port GPIOD
#define DRV1_B_Pin GPIO_PIN_13
#define DRV1_B_GPIO_Port GPIOD
#define TOF1_XSHUT_Pin GPIO_PIN_10
#define TOF1_XSHUT_GPIO_Port GPIOD
#define TOF5_XSHUT_Pin GPIO_PIN_15
#define TOF5_XSHUT_GPIO_Port GPIOD
#define TOF4_XSHUT_Pin GPIO_PIN_14
#define TOF4_XSHUT_GPIO_Port GPIOD
#define TOF3_XSHUT_Pin GPIO_PIN_2
#define TOF3_XSHUT_GPIO_Port GPIOG
#define TOF2_XSHUT_Pin GPIO_PIN_4
#define TOF2_XSHUT_GPIO_Port GPIOG
#define CHARGE_MOS_EN_Pin GPIO_PIN_6
#define CHARGE_MOS_EN_GPIO_Port GPIOG
#define DRV2_A_Pin GPIO_PIN_6
#define DRV2_A_GPIO_Port GPIOC
#define DRV2_B_Pin GPIO_PIN_7
#define DRV2_B_GPIO_Port GPIOC
#define MT6701_RIGHT_CSN_Pin GPIO_PIN_11
#define MT6701_RIGHT_CSN_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */

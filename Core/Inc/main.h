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
#define TOF_L0_LEFT_XSHUT_Pin GPIO_PIN_0
#define TOF_L0_LEFT_XSHUT_GPIO_Port GPIOC
#define TOF_L0_RIGHT_XSHUT_Pin GPIO_PIN_1
#define TOF_L0_RIGHT_XSHUT_GPIO_Port GPIOC
#define TOF_L1_FRONT_XSHUT_Pin GPIO_PIN_2
#define TOF_L1_FRONT_XSHUT_GPIO_Port GPIOC
#define MT6701_RIGHT_CSN_Pin GPIO_PIN_4
#define MT6701_RIGHT_CSN_GPIO_Port GPIOE
#define MT6701_LEFT_CSN_Pin GPIO_PIN_5
#define MT6701_LEFT_CSN_GPIO_Port GPIOF
#define DRV2_BI_Pin GPIO_PIN_2
#define DRV2_BI_GPIO_Port GPIOA
#define DRV2_FI_Pin GPIO_PIN_3
#define DRV2_FI_GPIO_Port GPIOA
#define DRV2_B_Pin GPIO_PIN_4
#define DRV2_B_GPIO_Port GPIOA
#define DRV2_A_Pin GPIO_PIN_5
#define DRV2_A_GPIO_Port GPIOA
#define DRV1_B_Pin GPIO_PIN_4
#define DRV1_B_GPIO_Port GPIOC
#define DRV1_A_Pin GPIO_PIN_5
#define DRV1_A_GPIO_Port GPIOC
#define DRV1_BI_Pin GPIO_PIN_6
#define DRV1_BI_GPIO_Port GPIOA
#define DRV1_FI_Pin GPIO_PIN_7
#define DRV1_FI_GPIO_Port GPIOA
#define IMU_UART_TX_Pin GPIO_PIN_5
#define IMU_UART_TX_GPIO_Port GPIOD
#define IMU_UART_RX_Pin GPIO_PIN_6
#define IMU_UART_RX_GPIO_Port GPIOD

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "stm32g4xx_hal.h"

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
#define CURRENT_A_Pin GPIO_PIN_0
#define CURRENT_A_GPIO_Port GPIOA
#define CURRENT_B_Pin GPIO_PIN_1
#define CURRENT_B_GPIO_Port GPIOA
#define ADC1_CURRENT_BUS_Pin GPIO_PIN_2
#define ADC1_CURRENT_BUS_GPIO_Port GPIOA
#define ADC1_NTC_MOTOR_Pin GPIO_PIN_3
#define ADC1_NTC_MOTOR_GPIO_Port GPIOA
#define SPI1_CS_Pin GPIO_PIN_4
#define SPI1_CS_GPIO_Port GPIOA
#define ADC1_5V_Pin GPIO_PIN_0
#define ADC1_5V_GPIO_Port GPIOB
#define ADC1_POWER_Pin GPIO_PIN_1
#define ADC1_POWER_GPIO_Port GPIOB
#define CURRENT_C_Pin GPIO_PIN_2
#define CURRENT_C_GPIO_Port GPIOB
#define BUZZER_Pin GPIO_PIN_10
#define BUZZER_GPIO_Port GPIOB
#define KEY_Pin GPIO_PIN_13
#define KEY_GPIO_Port GPIOB
#define ADC1_NTC_MOS_Pin GPIO_PIN_14
#define ADC1_NTC_MOS_GPIO_Port GPIOB
#define MOTOR_ENABLE_Pin GPIO_PIN_6
#define MOTOR_ENABLE_GPIO_Port GPIOC
#define SPI3_NSS_Pin GPIO_PIN_15
#define SPI3_NSS_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */

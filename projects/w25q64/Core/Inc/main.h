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
#define LED_OUT_Pin GPIO_PIN_13
#define LED_OUT_GPIO_Port GPIOC
#define IA_Pin GPIO_PIN_0
#define IA_GPIO_Port GPIOA
#define IB_Pin GPIO_PIN_1
#define IB_GPIO_Port GPIOA
#define IC_Pin GPIO_PIN_2
#define IC_GPIO_Port GPIOA
#define VBUS_Pin GPIO_PIN_3
#define VBUS_GPIO_Port GPIOA
#define VBUS_ADC2_Pin GPIO_PIN_4
#define VBUS_ADC2_GPIO_Port GPIOC
#define VREF_Pin GPIO_PIN_0
#define VREF_GPIO_Port GPIOB
#define NTC_Pin GPIO_PIN_1
#define NTC_GPIO_Port GPIOB
#define VREF_1_Pin GPIO_PIN_2
#define VREF_1_GPIO_Port GPIOB
#define SPI1_CS_Pin GPIO_PIN_12
#define SPI1_CS_GPIO_Port GPIOB
#define LSA_Pin GPIO_PIN_13
#define LSA_GPIO_Port GPIOB
#define LSB_Pin GPIO_PIN_14
#define LSB_GPIO_Port GPIOB
#define LSC_Pin GPIO_PIN_15
#define LSC_GPIO_Port GPIOB
#define HSA_Pin GPIO_PIN_8
#define HSA_GPIO_Port GPIOA
#define HSB_Pin GPIO_PIN_9
#define HSB_GPIO_Port GPIOA
#define HSC_Pin GPIO_PIN_10
#define HSC_GPIO_Port GPIOA
#define SLEEP_Pin GPIO_PIN_15
#define SLEEP_GPIO_Port GPIOA
#define KEY_Pin GPIO_PIN_10
#define KEY_GPIO_Port GPIOC
#define nFAULT_Pin GPIO_PIN_11
#define nFAULT_GPIO_Port GPIOC
#define RGB_Pin GPIO_PIN_6
#define RGB_GPIO_Port GPIOB
#define SPI3_CS_Pin GPIO_PIN_7
#define SPI3_CS_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */

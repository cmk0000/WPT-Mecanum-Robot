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

#include "stm32g4xx_nucleo.h"
#include <stdio.h>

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
#define B1_Pin GPIO_PIN_13
#define B1_GPIO_Port GPIOC
#define B1_EXTI_IRQn EXTI15_10_IRQn
#define RCC_OSC32_IN_Pin GPIO_PIN_14
#define RCC_OSC32_IN_GPIO_Port GPIOC
#define RCC_OSC32_OUT_Pin GPIO_PIN_15
#define RCC_OSC32_OUT_GPIO_Port GPIOC
#define RCC_OSC_IN_Pin GPIO_PIN_0
#define RCC_OSC_IN_GPIO_Port GPIOF
#define RCC_OSC_OUT_Pin GPIO_PIN_1
#define RCC_OSC_OUT_GPIO_Port GPIOF
#define LF_ENCODER_A_Pin GPIO_PIN_0
#define LF_ENCODER_A_GPIO_Port GPIOA
#define LF_ENCODER_B_Pin GPIO_PIN_1
#define LF_ENCODER_B_GPIO_Port GPIOA
#define NRF_IRQ_Pin GPIO_PIN_10
#define NRF_IRQ_GPIO_Port GPIOB
#define NRF_IRQ_EXTI_IRQn EXTI15_10_IRQn
#define NRF_CE_Pin GPIO_PIN_11
#define NRF_CE_GPIO_Port GPIOB
#define NRF_CSN_Pin GPIO_PIN_12
#define NRF_CSN_GPIO_Port GPIOB
#define RF_PWM_A_Pin GPIO_PIN_6
#define RF_PWM_A_GPIO_Port GPIOC
#define RF_PWM_B_Pin GPIO_PIN_7
#define RF_PWM_B_GPIO_Port GPIOC
#define RR_PWM_A_Pin GPIO_PIN_8
#define RR_PWM_A_GPIO_Port GPIOC
#define RR_PWM_B_Pin GPIO_PIN_9
#define RR_PWM_B_GPIO_Port GPIOC
#define LF_PWM_A_Pin GPIO_PIN_8
#define LF_PWM_A_GPIO_Port GPIOA
#define LF_PWM_B_Pin GPIO_PIN_9
#define LF_PWM_B_GPIO_Port GPIOA
#define LR_PWM_A_Pin GPIO_PIN_10
#define LR_PWM_A_GPIO_Port GPIOA
#define LR_PWM_B_Pin GPIO_PIN_11
#define LR_PWM_B_GPIO_Port GPIOA
#define T_SWDIO_Pin GPIO_PIN_13
#define T_SWDIO_GPIO_Port GPIOA
#define T_SWCLK_Pin GPIO_PIN_14
#define T_SWCLK_GPIO_Port GPIOA
#define RR_ENCODER_A_Pin GPIO_PIN_15
#define RR_ENCODER_A_GPIO_Port GPIOA
#define BQ_CE_N_Pin GPIO_PIN_10
#define BQ_CE_N_GPIO_Port GPIOC
#define BQ_STAT_Pin GPIO_PIN_11
#define BQ_STAT_GPIO_Port GPIOC
#define CHARGE_RELAY_EN_Pin GPIO_PIN_12
#define CHARGE_RELAY_EN_GPIO_Port GPIOC
#define RR_ENCODER_B_Pin GPIO_PIN_3
#define RR_ENCODER_B_GPIO_Port GPIOB
#define LR_ENCODER_A_Pin GPIO_PIN_4
#define LR_ENCODER_A_GPIO_Port GPIOB
#define LR_ENCODER_B_Pin GPIO_PIN_5
#define LR_ENCODER_B_GPIO_Port GPIOB
#define RF_ENCODER_A_Pin GPIO_PIN_6
#define RF_ENCODER_A_GPIO_Port GPIOB
#define RF_ENCODER_B_Pin GPIO_PIN_7
#define RF_ENCODER_B_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */

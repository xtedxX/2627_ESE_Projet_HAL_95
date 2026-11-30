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
#define STATUS_Pin GPIO_PIN_14
#define STATUS_GPIO_Port GPIOC
#define PWM_AIN1_Pin GPIO_PIN_0
#define PWM_AIN1_GPIO_Port GPIOC
#define PWM_AIN2_Pin GPIO_PIN_1
#define PWM_AIN2_GPIO_Port GPIOC
#define PWM_BIN1_Pin GPIO_PIN_2
#define PWM_BIN1_GPIO_Port GPIOC
#define PWM_BIN2_Pin GPIO_PIN_3
#define PWM_BIN2_GPIO_Port GPIOC
#define ENCODER_1_A_Pin GPIO_PIN_0
#define ENCODER_1_A_GPIO_Port GPIOA
#define ENCODER_1_B_Pin GPIO_PIN_1
#define ENCODER_1_B_GPIO_Port GPIOA
#define DRV_nSLEEP_Pin GPIO_PIN_2
#define DRV_nSLEEP_GPIO_Port GPIOA
#define DRV_nFAULT_Pin GPIO_PIN_3
#define DRV_nFAULT_GPIO_Port GPIOA
#define DRV_nFAULT_EXTI_IRQn EXTI3_IRQn
#define ENCODER_2_B_Pin GPIO_PIN_4
#define ENCODER_2_B_GPIO_Port GPIOA
#define ENCODER_2_A_Pin GPIO_PIN_6
#define ENCODER_2_A_GPIO_Port GPIOA
#define TOF_3_XSHUT_Pin GPIO_PIN_7
#define TOF_3_XSHUT_GPIO_Port GPIOA
#define ESP32_C3_TX_Pin GPIO_PIN_4
#define ESP32_C3_TX_GPIO_Port GPIOC
#define ESP32_C3_RX_Pin GPIO_PIN_5
#define ESP32_C3_RX_GPIO_Port GPIOC
#define ESP32_C3_STATE_Pin GPIO_PIN_0
#define ESP32_C3_STATE_GPIO_Port GPIOB
#define ESP32_C3_STATE_EXTI_IRQn EXTI0_IRQn
#define FG_GPOUT_Pin GPIO_PIN_1
#define FG_GPOUT_GPIO_Port GPIOB
#define FG_GPOUT_EXTI_IRQn EXTI1_IRQn
#define CHARGER_INT_Pin GPIO_PIN_11
#define CHARGER_INT_GPIO_Port GPIOB
#define CHARGER_INT_EXTI_IRQn EXTI15_10_IRQn
#define nQON_Pin GPIO_PIN_14
#define nQON_GPIO_Port GPIOB
#define BUZZER_Pin GPIO_PIN_15
#define BUZZER_GPIO_Port GPIOB
#define PWM_Servo_Pin GPIO_PIN_6
#define PWM_Servo_GPIO_Port GPIOC
#define I2C3_SCL_FG_BQ_Pin GPIO_PIN_8
#define I2C3_SCL_FG_BQ_GPIO_Port GPIOC
#define I2C3_SDA_FG_BQ_Pin GPIO_PIN_9
#define I2C3_SDA_FG_BQ_GPIO_Port GPIOC
#define USER_BTN_Pin GPIO_PIN_10
#define USER_BTN_GPIO_Port GPIOA
#define ST_LINK_TX_Pin GPIO_PIN_10
#define ST_LINK_TX_GPIO_Port GPIOC
#define ST_LINK_RX_Pin GPIO_PIN_11
#define ST_LINK_RX_GPIO_Port GPIOC
#define TOF_1_XSHUT_Pin GPIO_PIN_12
#define TOF_1_XSHUT_GPIO_Port GPIOC
#define TOF_1_GPIO1_Pin GPIO_PIN_2
#define TOF_1_GPIO1_GPIO_Port GPIOD
#define TOF_2_XSHUT_Pin GPIO_PIN_3
#define TOF_2_XSHUT_GPIO_Port GPIOB
#define TOF_2_GPIO1_Pin GPIO_PIN_4
#define TOF_2_GPIO1_GPIO_Port GPIOB
#define COLOR_INT_Pin GPIO_PIN_5
#define COLOR_INT_GPIO_Port GPIOB
#define PWM_NEOPIXELS_Pin GPIO_PIN_6
#define PWM_NEOPIXELS_GPIO_Port GPIOB
#define I2C1_SCL_TOF_COLOR_Pin GPIO_PIN_8
#define I2C1_SCL_TOF_COLOR_GPIO_Port GPIOB
#define I2C1_SDA_TOF_COLOR_Pin GPIO_PIN_9
#define I2C1_SDA_TOF_COLOR_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */

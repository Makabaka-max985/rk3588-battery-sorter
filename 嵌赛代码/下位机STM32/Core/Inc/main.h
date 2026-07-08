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
#include "stm32f4xx_hal.h"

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
#define CONV_DIR_Pin GPIO_PIN_12
#define CONV_DIR_GPIO_Port GPIOB
#define CONV_EN_Pin GPIO_PIN_13
#define CONV_EN_GPIO_Port GPIOB
#define LED_PWM_Pin GPIO_PIN_8
#define LED_PWM_GPIO_Port GPIOA
#define BIN_FULL_2_Pin GPIO_PIN_0
#define BIN_FULL_2_GPIO_Port GPIOB
#define BIN_FULL_1_Pin GPIO_PIN_1
#define BIN_FULL_1_GPIO_Port GPIOB
#define ROTATE_PWM_Pin GPIO_PIN_5
#define ROTATE_PWM_GPIO_Port GPIOE
#define LIM_X_MIN_Pin GPIO_PIN_0
#define LIM_X_MIN_GPIO_Port GPIOC
#define CONV_STEP_Pin GPIO_PIN_7
#define CONV_STEP_GPIO_Port GPIOF
#define LIM_Y_MIN_Pin GPIO_PIN_3
#define LIM_Y_MIN_GPIO_Port GPIOE
#define LID_SW_Pin GPIO_PIN_0
#define LID_SW_GPIO_Port GPIOC
#define ESTOP_STATE_Pin GPIO_PIN_1
#define ESTOP_STATE_GPIO_Port GPIOC
#define BIN_FULL_4_Pin GPIO_PIN_2
#define BIN_FULL_4_GPIO_Port GPIOC
#define BIN_FULL_5_Pin GPIO_PIN_3
#define BIN_FULL_5_GPIO_Port GPIOC
#define SPARE_PA1_Pin GPIO_PIN_1
#define SPARE_PA1_GPIO_Port GPIOA
#define DEBUG_TX_Pin GPIO_PIN_2
#define DEBUG_TX_GPIO_Port GPIOA
#define DEBUG_RX_Pin GPIO_PIN_3
#define DEBUG_RX_GPIO_Port GPIOA
#define BIN_FULL_3_Pin GPIO_PIN_4
#define BIN_FULL_3_GPIO_Port GPIOA
#define ADC_5V_Pin GPIO_PIN_5
#define ADC_5V_GPIO_Port GPIOA
#define Y_STEP_Pin GPIO_PIN_7
#define Y_STEP_GPIO_Port GPIOA
#define LIM_Z_MIN_Pin GPIO_PIN_13
#define LIM_Z_MIN_GPIO_Port GPIOG
#define LIM_Z_MAX_Pin GPIO_PIN_14
#define LIM_Z_MAX_GPIO_Port GPIOG
#define RK3588_TX_Pin GPIO_PIN_10
#define RK3588_TX_GPIO_Port GPIOB
#define RK3588_RX_Pin GPIO_PIN_11
#define RK3588_RX_GPIO_Port GPIOB
#define Z_STEP_Pin GPIO_PIN_6
#define Z_STEP_GPIO_Port GPIOF
#define LIM_X_MAX_Pin GPIO_PIN_8
#define LIM_X_MAX_GPIO_Port GPIOG
#define X_DIR_Pin GPIO_PIN_6
#define X_DIR_GPIO_Port GPIOG
#define X_EN_Pin GPIO_PIN_7
#define X_EN_GPIO_Port GPIOG
#define Y_EN_Pin GPIO_PIN_5
#define Y_EN_GPIO_Port GPIOC
#define X_STEP_Pin GPIO_PIN_6
#define X_STEP_GPIO_Port GPIOC
#define INLET_DET_Pin GPIO_PIN_7
#define INLET_DET_GPIO_Port GPIOC
#define GRIPPER_PWM_Pin GPIO_PIN_6
#define GRIPPER_PWM_GPIO_Port GPIOE
#define LIM_Y_MAX_Pin GPIO_PIN_2
#define LIM_Y_MAX_GPIO_Port GPIOE
#define BUZZER_Pin GPIO_PIN_3
#define BUZZER_GPIO_Port GPIOD
#define TEMP_DQ_Pin GPIO_PIN_6
#define TEMP_DQ_GPIO_Port GPIOD
#define ALARM_LED_Pin GPIO_PIN_9
#define ALARM_LED_GPIO_Port GPIOG
#define Y_DIR_Pin GPIO_PIN_4
#define Y_DIR_GPIO_Port GPIOC
#define Z_EN_Pin GPIO_PIN_8
#define Z_EN_GPIO_Port GPIOF
#define Z_DIR_Pin GPIO_PIN_11
#define Z_DIR_GPIO_Port GPIOF
#define OLED_SCL_Pin GPIO_PIN_6
#define OLED_SCL_GPIO_Port GPIOB
#define OLED_SDA_Pin GPIO_PIN_7
#define OLED_SDA_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */

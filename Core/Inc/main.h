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
#define B1_Pin GPIO_PIN_13
#define B1_GPIO_Port GPIOC
#define LD1_Pin GPIO_PIN_0
#define LD1_GPIO_Port GPIOB
#define LD3_Pin GPIO_PIN_14
#define LD3_GPIO_Port GPIOB
#define STLINK_RX_Pin GPIO_PIN_8
#define STLINK_RX_GPIO_Port GPIOD
#define STLINK_TX_Pin GPIO_PIN_9
#define STLINK_TX_GPIO_Port GPIOD
#define CS_Pin GPIO_PIN_6
#define CS_GPIO_Port GPIOB
#define LD2_Pin GPIO_PIN_7
#define LD2_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* ==================== MODOS DE OPERAÇÃO ==================== */
typedef enum {
    MODE_RGB = 0,   // Modo 1: Controle PWM RGB ativo, DAC desativado
    MODE_DAC = 1,   // Modo 2: DAC seno ativo, PWM desativado
    MODE_BOTH = 2   // Modo 3: Ambos ativos (PWM + DAC)
} app_mode_t;

/* ==================== CONSTANTES DO PROJETO ==================== */
#define SINE_LUT_SIZE       256     // Tamanho da LUT seno (256 pontos)
#define PCF8591_DAC_MAX     255     // DAC 8-bit do PCF8591 (0-255)
#define DAC_OFFSET          128     // Offset para centro do seno (metade do range 8-bit)
#define AMP_MAX             127     // Amplitude máxima do seno (8-bit)

#define PCF8591_I2C_ADDR    (0x48 << 1)  // Endereço I2C do PCF8591

/* PWM Configuration - TIM1 usado para RGB (Canais 1, 2, 3) */
#define PWM_PERIOD          999     // Período do PWM (0-999 = 1000 steps = 0-100%)

/* Pinos PWM RGB:
 * TIM1_CH1 (PE9)  - Vermelho (R)
 * TIM1_CH2 (PE11) - Verde (G)
 * TIM1_CH3 (PE13) - Azul (B)
 */

/* ==================== VARIÁVEIS GLOBAIS EXTERNAS ==================== */
extern volatile app_mode_t g_mode;
extern volatile uint8_t g_mode_changed;
extern volatile uint8_t pcf_pot_raw;
extern volatile uint8_t pcf_ldr_raw;

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */

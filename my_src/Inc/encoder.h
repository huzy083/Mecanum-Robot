/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : encoder.h
 * @brief          : Header for encoder.c file.
 *                   This file contains the common defines of the encoder module.
 ******************************************************************************
 * @attention
 *
 * Encoder reading module for Mecanum robot
 * 4 encoders connected to TIM2, TIM3, TIM4, TIM5
 *
 ******************************************************************************
 */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __ENCODER_H
#define __ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include <stdint.h>

/* Exported types ------------------------------------------------------------*/
typedef struct {
    int32_t motor_a;  // TIM2 - PA15, PB3
    int32_t motor_b;  // TIM3 - PB4, PB5
    int32_t motor_c;  // TIM4 - PB6, PB7
    int32_t motor_d;  // TIM5 - PA0, PA1
} EncoderData_t;

typedef struct {
    int32_t motor_a;
    int32_t motor_b;
    int32_t motor_c;
    int32_t motor_d;
} EncoderSpeed_t;

/* Exported constants --------------------------------------------------------*/

/* Exported macro ------------------------------------------------------------*/

/* Exported functions prototypes ---------------------------------------------*/
void Encoder_Init(void);
int32_t Encoder_Read(TIM_HandleTypeDef *htim);
void Encoder_Reset(void);

#ifdef __cplusplus
}
#endif

#endif /* __ENCODER_H */

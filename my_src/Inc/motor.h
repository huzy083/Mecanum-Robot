/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : motor.h
 * @brief          : Header for motor.c file.
 *                   Motor PWM control module for Mecanum robot
 ******************************************************************************
 */
/* USER CODE END Header */

#ifndef __MOTOR_H
#define __MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include <stdint.h>

/* Exported types ------------------------------------------------------------*/

/* Exported constants --------------------------------------------------------*/
#define MOTOR_PWM_MAX  16799  // Maximum PWM value (0-16799)

/* Exported macro ------------------------------------------------------------*/

/* Exported functions prototypes ---------------------------------------------*/
void Motor_Init(void);
void Motor_SetPWM(int16_t motorA, int16_t motorB, int16_t motorC, int16_t motorD);
int16_t Motor_LimitPWM(int16_t pwm);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H */

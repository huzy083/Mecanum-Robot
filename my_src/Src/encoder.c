/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : encoder.c
 * @brief          : Encoder reading module for Mecanum robot
 ******************************************************************************
 * @attention
 *
 * This module provides functions to read encoder values from 4 motors
 * Motor A: TIM2 (PA15, PB3)
 * Motor B: TIM3 (PB4, PB5)
 * Motor C: TIM4 (PB6, PB7)
 * Motor D: TIM5 (PA0, PA1)
 *
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "encoder.h"

/* Private typedef -----------------------------------------------------------*/

/* Private define ------------------------------------------------------------*/

/* Private macro -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function prototypes -----------------------------------------------*/

/* Functions -----------------------------------------------------------------*/

/**
 * @brief  Initialize all encoder timers
 * @retval None
 */
void Encoder_Init(void)
{
    // Start encoder mode for all 4 motors
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);  // Motor A
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);  // Motor B
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);  // Motor C
    HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL);  // Motor D

    // Delta mode: counters start from 0 and are cleared after each read
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    __HAL_TIM_SET_COUNTER(&htim3, 0);
    __HAL_TIM_SET_COUNTER(&htim4, 0);
    __HAL_TIM_SET_COUNTER(&htim5, 0);
}

/**
 * @brief  Read encoder values from all motors
 * @param  data: Pointer to EncoderData_t structure to store values
 * @retval None
 * @note   Returns absolute position since initialization
 *         - TIM2 and TIM5 are 32-bit (range: ±2.1 billion)
 *         - TIM3 and TIM4 are 16-bit (range: ±32767)
 */
// void Encoder_Read(EncoderData_t *data)
// {
//     // Read counter values (relative to initial center position)
//     // TIM2 and TIM5 are 32-bit timers
//     data->motor_a = (int32_t)__HAL_TIM_GET_COUNTER(&htim2) - 0x7FFFFFFF;
//     data->motor_d = (int32_t)__HAL_TIM_GET_COUNTER(&htim5) - 0x7FFFFFFF;

//     // TIM3 and TIM4 are 16-bit timers (will overflow at ±32767)
//     data->motor_b = (int16_t)(__HAL_TIM_GET_COUNTER(&htim3) - 0x7FFF);
//     data->motor_c = (int16_t)(__HAL_TIM_GET_COUNTER(&htim4) - 0x7FFF);
// }

int32_t Encoder_Read(TIM_HandleTypeDef *htim)
{
    uint32_t raw = __HAL_TIM_GET_COUNTER(htim);
    int32_t encoder_cnt = (int32_t)raw;
    if (htim->Instance == TIM3 || htim->Instance == TIM4) {
        encoder_cnt = (int32_t)((int16_t)raw);
    }
    __HAL_TIM_SET_COUNTER(htim, 0);                             // 清零
    return encoder_cnt;
}
/**
 * @brief  Reset all encoder counters to zero
 * @retval None
 */
void Encoder_Reset(void)
{
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    __HAL_TIM_SET_COUNTER(&htim3, 0);
    __HAL_TIM_SET_COUNTER(&htim4, 0);
    __HAL_TIM_SET_COUNTER(&htim5, 0);
}



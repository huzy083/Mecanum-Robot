/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : motor.c
 * @brief          : Motor PWM control module
 ******************************************************************************
 * Motor PWM mapping:
 * Motor A: TIM10_CH1 (PB8)  + TIM11_CH1 (PB9)
 * Motor B: TIM9_CH1  (PE5)  + TIM9_CH2  (PE6)
 * Motor C: TIM1_CH1  (PE9)  + TIM1_CH2  (PE11)
 * Motor D: TIM1_CH3  (PE13) + TIM1_CH4  (PE14)
 ******************************************************************************
 */
/* USER CODE END Header */

#include "motor.h"

/* Private variables ---------------------------------------------------------*/

/**
 * @brief  Initialize motor PWM timers
 * @retval None
 */
void Motor_Init(void)
{
    // Start PWM for all motor channels
    // Motor A: TIM10_CH1, TIM11_CH1
    HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim11, TIM_CHANNEL_1);

    // Motor B: TIM9_CH1, TIM9_CH2
    HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_2);

    // Motor C and D: TIM1_CH1-4
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    // Set all motors to stop
    Motor_SetPWM(0, 0, 0, 0);
}

/**
 * @brief  Limit PWM value to valid range
 * @param  pwm: Input PWM value
 * @retval Limited PWM value
 */
int16_t Motor_LimitPWM(int16_t pwm)
{
    if (pwm > MOTOR_PWM_MAX)
        return MOTOR_PWM_MAX;
    else if (pwm < -MOTOR_PWM_MAX)
        return -MOTOR_PWM_MAX;
    else
        return pwm;
}

/**
 * @brief  Set motor PWM values
 * @param  motorA: Motor A PWM (-16799 to 16799, negative = reverse)
 * @param  motorB: Motor B PWM
 * @param  motorC: Motor C PWM
 * @param  motorD: Motor D PWM
 * @retval None
 * @note   Positive value = forward, Negative value = reverse, 0 = stop
 */
void Motor_SetPWM(int16_t motorA, int16_t motorB, int16_t motorC, int16_t motorD)
{
    // Limit PWM values
    motorA = Motor_LimitPWM(motorA);
    motorB = Motor_LimitPWM(motorB);
    motorC = Motor_LimitPWM(motorC);
    motorD = Motor_LimitPWM(motorD);

    // Motor A: TIM10_CH1 (PB8) + TIM11_CH1 (PB9)
    if (motorA >= 0) {
        __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, motorA);
        __HAL_TIM_SET_COMPARE(&htim11, TIM_CHANNEL_1, 0);
    } else {
        __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim11, TIM_CHANNEL_1, -motorA);
    }

    // Motor B: TIM9_CH1 (PE5) + TIM9_CH2 (PE6)
    if (motorB >= 0) {
        __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_1, motorB);
        __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_2, 0);
    } else {
        __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_2, -motorB);
    }

    // Motor C: TIM1_CH1 (PE9) + TIM1_CH2 (PE11)
    if (motorC >= 0) {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, motorC);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    } else {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, -motorC);
    }

    // Motor D: TIM1_CH3 (PE13) + TIM1_CH4 (PE14)
    if (motorD >= 0) {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, motorD);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0);
    } else {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, -motorD);
    }
}

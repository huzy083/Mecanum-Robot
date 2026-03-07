/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : button.h
 * @brief          : Header for button.c file
 *                   Button scanning module with single/double/long click detection
 ******************************************************************************
 */
/* USER CODE END Header */

#ifndef __BUTTON_H
#define __BUTTON_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdint.h>

/* Exported types ------------------------------------------------------------*/
typedef enum {
    BUTTON_NONE = 0,
    BUTTON_SINGLE_CLICK,
    BUTTON_DOUBLE_CLICK,
    BUTTON_LONG_PRESS
} ButtonEvent_t;

/* Exported constants --------------------------------------------------------*/
#define BUTTON_DEBOUNCE_TIME    5    // 5 * 5ms = 25ms debounce
#define BUTTON_LONG_PRESS_TIME  200  // 200 * 5ms = 1000ms long press
#define BUTTON_DOUBLE_CLICK_TIME 40  // 40 * 5ms = 200ms double click window

/* Exported functions prototypes ---------------------------------------------*/
void Button_Init(void);
ButtonEvent_t Button_Scan(void);

#ifdef __cplusplus
}
#endif

#endif /* __BUTTON_H */

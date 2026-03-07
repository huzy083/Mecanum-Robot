/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : button.c
 * @brief          : Button scanning module with single/double/long click detection
 ******************************************************************************
 * Button connection: PE0 (KEY pin)
 * Active low (pressed = 0, released = 1)
 ******************************************************************************
 */
/* USER CODE END Header */

#include "button.h"

/* Private variables ---------------------------------------------------------*/
static uint8_t button_pressed = 0;
static uint8_t button_long_reported = 0;
static uint16_t button_press_count = 0;
static uint8_t button_click_count = 0;
static uint16_t button_release_count = 0;

/**
 * @brief  Initialize button module
 * @retval None
 */
void Button_Init(void)
{
    button_pressed = 0;
    button_long_reported = 0;
    button_press_count = 0;
    button_click_count = 0;
    button_release_count = 0;
}

/**
 * @brief  Scan button and detect events (call every 5ms)
 * @retval ButtonEvent_t - detected button event
 */
ButtonEvent_t Button_Scan(void)
{
    ButtonEvent_t event = BUTTON_NONE;
    uint8_t button_pin = HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin);

    if (button_pin == GPIO_PIN_RESET) {  // Button pressed (active low)
        if (button_pressed == 0) {
            button_pressed = 1;
            button_press_count = 0;
        }

        button_press_count++;
        button_release_count = 0;

        // Check for long press
        if ((button_press_count > BUTTON_LONG_PRESS_TIME) && (button_long_reported == 0)) {
            button_long_reported = 1;
            button_click_count = 0;
            event = BUTTON_LONG_PRESS;
        }
    } else {  // Button released
        if (button_pressed == 1) {
            // Count click only if it was a short valid press (not long-press release)
            if ((button_press_count > BUTTON_DEBOUNCE_TIME) && (button_long_reported == 0)) {
                button_click_count++;
                button_release_count = 0;
            }
            button_pressed = 0;
            button_press_count = 0;
            button_long_reported = 0;
        }

        // Check for click timeout
        if (button_click_count > 0) {
            button_release_count++;
            if (button_release_count > BUTTON_DOUBLE_CLICK_TIME) {
                // Double click window expired
                if (button_click_count == 1) {
                    event = BUTTON_SINGLE_CLICK;
                } else if (button_click_count >= 2) {
                    event = BUTTON_DOUBLE_CLICK;
                }
                button_click_count = 0;
                button_release_count = 0;
            }
        }
    }

    return event;
}

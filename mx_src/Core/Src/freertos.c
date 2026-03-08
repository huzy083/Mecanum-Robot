/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usart.h"
#include "motor.h"
#include "encoder.h"
#include "button.h"
#include "tim.h"
#include "ctrl.h"
#include "app_task.h"
#include "gray_sensor.h"
#include "line_follow.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define UART_RX_FIFO_SIZE 64
/* 0 = ship mode: button + OLED only, keep UART debug code compiled out. */
#define APP_UART_CONSOLE_EN 0U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
extern volatile float g_battery_voltage;
static uint8_t s_cmd_inited = 0;
#if APP_UART_CONSOLE_EN
static volatile uint8_t s_rx_it_byte = 0;
static volatile uint8_t s_rx_fifo[UART_RX_FIFO_SIZE];
static volatile uint16_t s_rx_head = 0;
static volatile uint16_t s_rx_tail = 0;
static volatile uint8_t s_uart2_recover_flag = 0;
static volatile uint32_t s_uart2_last_error = 0;
static volatile uint8_t s_uart2_recover_fail_flag = 0;
static volatile uint32_t s_uart2_recover_fail_ret = 0;
static volatile uint8_t s_uart2_retry_pending = 0;
#endif
static uint8_t s_motor_en_sw_last = 2U;
static uint32_t s_cmd_guard_until = 0U;
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
#if APP_UART_CONSOLE_EN
static void HandleUartCommand(uint8_t ch);
static uint8_t PollUartCommand(uint8_t *out);
#endif
static uint8_t IsMotorEnableSwitchOn(void);
static void SetLineTrackEnabled(uint8_t en);
static void EmergencyStop(void);
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  AppTask_Init();
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  if (s_cmd_inited == 0) {
    s_cmd_inited = 1;
    Ctrl_Init();
    LineFollow_Init();
    Button_Init();
    HAL_TIM_Base_Start_IT(&htim6);
#if APP_UART_CONSOLE_EN
    DEBUG_LOG(&huart2, "w/s/a/d/x t +/- p l h j </> [/] {/}");
    DEBUG_LOG(&huart2, "PI ctrl module active (params in ctrl.c)");
    DEBUG_LOG(&huart2, "YAW_STAT_HOLD: OFF KH=%ld DZONE=2deg", (long)Ctrl_GetYawHoldKp());
    HAL_UART_Receive_IT(&huart2, (uint8_t *)&s_rx_it_byte, 1);
#endif
    s_cmd_guard_until = HAL_GetTick() + 1500U;
    s_motor_en_sw_last = IsMotorEnableSwitchOn();
#if APP_UART_CONSOLE_EN
    DEBUG_LOG(&huart2, "MOTOR_EN_SW: %s", (s_motor_en_sw_last != 0U) ? "ON" : "OFF");
    DEBUG_LOG(&huart2, "CMD guard: 1500ms");
#endif
  }

  /* Infinite loop */
  for(;;)
  {
    /* Wait for TIM6 200Hz tick to avoid osDelay jitter. */
    (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    uint8_t motor_en_sw = IsMotorEnableSwitchOn();
    if (motor_en_sw != s_motor_en_sw_last) {
      s_motor_en_sw_last = motor_en_sw;
#if APP_UART_CONSOLE_EN
      DEBUG_LOG(&huart2, "MOTOR_EN_SW: %s", (motor_en_sw != 0U) ? "ON" : "OFF");
#endif
    }
    if ((motor_en_sw == 0U) &&
        ((Ctrl_GetMotionMode() != 0U) || (Ctrl_GetExternalDiffTargetEnable() != 0U))) {
      EmergencyStop();
#if APP_UART_CONSOLE_EN
      DEBUG_LOG(&huart2, "MOTOR_EN_SW OFF: force stop");
#endif
    }

#if APP_UART_CONSOLE_EN
    static uint32_t s_uart2_retry_tick = 0;
    if (s_uart2_retry_pending != 0U) {
      uint32_t now = HAL_GetTick();
      if ((now - s_uart2_retry_tick) >= 500U) {
        uint8_t rearmed = 0U;
        HAL_StatusTypeDef st = HAL_UART_Receive_IT(&huart2, (uint8_t *)&s_rx_it_byte, 1);
        s_uart2_retry_tick = now;
        if (st == HAL_OK) {
          taskENTER_CRITICAL();
          if (s_uart2_recover_fail_flag == 0U) {
            s_uart2_retry_pending = 0U;
            rearmed = 1U;
          }
          taskEXIT_CRITICAL();
          if (rearmed != 0U) {
            DEBUG_LOG(&huart2, "UART2 retry re-armed");
          }
        }
      }
    }

    if (s_uart2_recover_flag != 0U) {
      s_uart2_recover_flag = 0U;
      DEBUG_LOG(&huart2, "UART2 error recovered: 0x%08lx", (unsigned long)s_uart2_last_error);
    }
    if (s_uart2_recover_fail_flag != 0U) {
      s_uart2_recover_fail_flag = 0U;
      DEBUG_LOG(&huart2, "UART2 recover failed err=0x%08lx ret=%lu",
                (unsigned long)s_uart2_last_error,
                (unsigned long)s_uart2_recover_fail_ret);
    }
#endif

    ButtonEvent_t btn_evt = Button_Scan();
    if (btn_evt == BUTTON_SINGLE_CLICK) {
      if ((HAL_GetTick() >= s_cmd_guard_until) && (IsMotorEnableSwitchOn() != 0U)) {
        SetLineTrackEnabled((LineFollow_GetEnable() == 0U) ? 1U : 0U);
      }
    } else if (btn_evt == BUTTON_DOUBLE_CLICK) {
#if APP_UART_CONSOLE_EN
      DEBUG_LOG(&huart2, "BTN:DOUBLE");
#endif
    } else if (btn_evt == BUTTON_LONG_PRESS) {
      EmergencyStop();
#if APP_UART_CONSOLE_EN
      DEBUG_LOG(&huart2, "BTN:LONG");
#endif
    }

#if APP_UART_CONSOLE_EN
    uint8_t ch = 0;
    while (PollUartCommand(&ch) != 0U) {
      HandleUartCommand(ch);
    }
#endif

    if (LineFollow_GetEnable() != 0U) {
      LineFollowOutput_t lf;
      if (GraySensor_IsReady() != 0U) {
        LineFollow_Update(GraySensor_GetRaw(), &lf);
        if (lf.valid != 0U) {
          Ctrl_SetExternalDiffTargetMmps(lf.left_mmps, lf.right_mmps);
        }
      } else {
        Ctrl_SetExternalDiffTargetMmps(0, 0);
      }
    }

    Ctrl_Update();
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
#if APP_UART_CONSOLE_EN
static void HandleUartCommand(uint8_t ch)
{
  if ((ch == '\r') || (ch == '\n')) {
    return;
  }

  switch (ch) {
    case 'w':
    case 'W':
      if (LineFollow_GetEnable() != 0U) {
        LineFollow_SetEnable(0U);
        Ctrl_SetExternalDiffTargetEnable(0U);
      }
      if (HAL_GetTick() < s_cmd_guard_until) {
        DEBUG_LOG(&huart2, "CMD:w ignored (guard)");
        break;
      }
      if (IsMotorEnableSwitchOn() == 0U) {
        DEBUG_LOG(&huart2, "CMD:w ignored (MOTOR_EN_SW OFF)");
        break;
      }
      Ctrl_SetMotionMode(1U);
      Ctrl_PrintSnapshot(&huart2, "CMD:w", (int32_t)(g_battery_voltage * 1000.0f));
      break;
    case 's':
    case 'S':
      if (LineFollow_GetEnable() != 0U) {
        LineFollow_SetEnable(0U);
        Ctrl_SetExternalDiffTargetEnable(0U);
      }
      if (HAL_GetTick() < s_cmd_guard_until) {
        DEBUG_LOG(&huart2, "CMD:s ignored (guard)");
        break;
      }
      if (IsMotorEnableSwitchOn() == 0U) {
        DEBUG_LOG(&huart2, "CMD:s ignored (MOTOR_EN_SW OFF)");
        break;
      }
      Ctrl_SetMotionMode(2U);
      Ctrl_PrintSnapshot(&huart2, "CMD:s", (int32_t)(g_battery_voltage * 1000.0f));
      break;
    case 'a':
    case 'A':
      if (LineFollow_GetEnable() != 0U) {
        LineFollow_SetEnable(0U);
        Ctrl_SetExternalDiffTargetEnable(0U);
      }
      if (HAL_GetTick() < s_cmd_guard_until) {
        DEBUG_LOG(&huart2, "CMD:a ignored (guard)");
        break;
      }
      if (IsMotorEnableSwitchOn() == 0U) {
        DEBUG_LOG(&huart2, "CMD:a ignored (MOTOR_EN_SW OFF)");
        break;
      }
      Ctrl_SetMotionMode(3U);
      Ctrl_PrintSnapshot(&huart2, "CMD:a", (int32_t)(g_battery_voltage * 1000.0f));
      break;
    case 'd':
    case 'D':
      if (LineFollow_GetEnable() != 0U) {
        LineFollow_SetEnable(0U);
        Ctrl_SetExternalDiffTargetEnable(0U);
      }
      if (HAL_GetTick() < s_cmd_guard_until) {
        DEBUG_LOG(&huart2, "CMD:d ignored (guard)");
        break;
      }
      if (IsMotorEnableSwitchOn() == 0U) {
        DEBUG_LOG(&huart2, "CMD:d ignored (MOTOR_EN_SW OFF)");
        break;
      }
      Ctrl_SetMotionMode(4U);
      Ctrl_PrintSnapshot(&huart2, "CMD:d", (int32_t)(g_battery_voltage * 1000.0f));
      break;
    case 'x':
    case 'X':
      LineFollow_SetEnable(0U);
      Ctrl_SetExternalDiffTargetEnable(0U);
      Ctrl_StopNow();
      Ctrl_PrintSnapshot(&huart2, "CMD:x", (int32_t)(g_battery_voltage * 1000.0f));
      break;
    case 't':
    case 'T':
      {
        uint8_t en = (LineFollow_GetEnable() == 0U) ? 1U : 0U;
        LineFollow_SetEnable(en);
        Ctrl_SetExternalDiffTargetEnable(en);
        if (en != 0U) {
          Ctrl_SetYawHoldEnabled(0U);
          Ctrl_SetMotionMode(0U);
          Ctrl_SetExternalDiffTargetMmps(0, 0);
          DEBUG_LOG(&huart2, "LINE_TRACK:ON");
        } else {
          Ctrl_SetExternalDiffTargetEnable(0U);
          Ctrl_StopNow();
          DEBUG_LOG(&huart2, "LINE_TRACK:OFF");
        }
      }
      break;
    case '+':
      {
        int16_t ref = Ctrl_GetRefMmps();
        if (ref < 500) {
          ref += 10;
        }
        Ctrl_SetRefMmps(ref);
      }
      Ctrl_PrintSnapshot(&huart2, "CMD:+", (int32_t)(g_battery_voltage * 1000.0f));
      break;
    case '-':
      {
        int16_t ref = Ctrl_GetRefMmps();
        if (ref > 20) {
          ref -= 10;
        }
        Ctrl_SetRefMmps(ref);
      }
      Ctrl_PrintSnapshot(&huart2, "CMD:-", (int32_t)(g_battery_voltage * 1000.0f));
      break;
    case 'p':
    case 'P':
      Ctrl_PrintSnapshot(&huart2, "CMD:p", (int32_t)(g_battery_voltage * 1000.0f));
      break;
    case 'l':
    case 'L':
      {
        uint8_t new_mode = (Ctrl_GetLogMode() == 0U) ? 1U : 0U;
        Ctrl_SetLogMode(new_mode, &huart2);
        DEBUG_LOG(&huart2, "LOG:%s kp=%ld ki=%ld",
                  (new_mode != 0U) ? "ON" : "OFF",
                  (long)Ctrl_GetKp(), (long)Ctrl_GetKi());
      }
      break;
    case 'h':
    case 'H':
      {
        uint8_t new_mode = (Ctrl_GetYawHoldEnabled() == 0U) ? 1U : 0U;
        Ctrl_SetYawHoldEnabled(new_mode);
        DEBUG_LOG(&huart2, "YAW_HOLD:%s KH=%ld",
                  (new_mode != 0U) ? "ON" : "OFF",
                  (long)Ctrl_GetYawHoldKp());
      }
      break;
    case 'j':
    case 'J':
      {
        uint8_t en = (Ctrl_GetStationaryHold() == 0U) ? 1U : 0U;
        Ctrl_SetStationaryHold(en);
        DEBUG_LOG(&huart2, "STAT_HOLD:%s", (en != 0U) ? "ON" : "OFF");
      }
      break;
    case '<':
      {
        float kh = Ctrl_GetYawHoldKp();
        if (kh > 1.0f) {
          kh -= 1.0f;
        }
        Ctrl_SetYawHoldKp(kh);
        DEBUG_LOG(&huart2, "YAW KH=%ld EN=%lu",
                  (long)Ctrl_GetYawHoldKp(),
                  (unsigned long)Ctrl_GetYawHoldEnabled());
      }
      break;
    case '>':
      {
        float kh = Ctrl_GetYawHoldKp();
        if (kh < 100.0f) {
          kh += 1.0f;
        }
        Ctrl_SetYawHoldKp(kh);
        DEBUG_LOG(&huart2, "YAW KH=%ld EN=%lu",
                  (long)Ctrl_GetYawHoldKp(),
                  (unsigned long)Ctrl_GetYawHoldEnabled());
      }
      break;
    case '[':   /* KI *= 0.8 */
      Ctrl_SetKi(Ctrl_GetKi() * 0.8f);
      DEBUG_LOG(&huart2, "KI=%ld KP=%ld", (long)Ctrl_GetKi(), (long)Ctrl_GetKp());
      break;
    case ']':   /* KI *= 1.25 */
      Ctrl_SetKi(Ctrl_GetKi() * 1.25f);
      DEBUG_LOG(&huart2, "KI=%ld KP=%ld", (long)Ctrl_GetKi(), (long)Ctrl_GetKp());
      break;
    case '{':   /* KP *= 0.8 */
      Ctrl_SetKp(Ctrl_GetKp() * 0.8f);
      DEBUG_LOG(&huart2, "KI=%ld KP=%ld", (long)Ctrl_GetKi(), (long)Ctrl_GetKp());
      break;
    case '}':   /* KP *= 1.25 */
      Ctrl_SetKp(Ctrl_GetKp() * 1.25f);
      DEBUG_LOG(&huart2, "KI=%ld KP=%ld", (long)Ctrl_GetKi(), (long)Ctrl_GetKp());
      break;
    default:
      DEBUG_LOG(&huart2, "CMD:? %c", ch);
      break;
  }
}

static uint8_t PollUartCommand(uint8_t *out)
{
  uint8_t has_data = 0U;
  if (s_rx_head == s_rx_tail) {
    return 0U;
  }
  taskENTER_CRITICAL();
  if (s_rx_head != s_rx_tail) {
    *out = s_rx_fifo[s_rx_tail];
    s_rx_tail = (uint16_t)((s_rx_tail + 1U) % UART_RX_FIFO_SIZE);
    has_data = 1U;
  }
  taskEXIT_CRITICAL();
  return has_data;
}
#endif

static uint8_t IsMotorEnableSwitchOn(void)
{
  GPIO_PinState st = HAL_GPIO_ReadPin(MOTOR_EN_SW_GPIO_Port, MOTOR_EN_SW_Pin);
  return (st == GPIO_PIN_SET) ? 1U : 0U;
}

static void SetLineTrackEnabled(uint8_t en)
{
  LineFollow_SetEnable(en);
  Ctrl_SetExternalDiffTargetEnable(en);
  if (en != 0U) {
    Ctrl_SetYawHoldEnabled(0U);
    Ctrl_SetMotionMode(0U);
    Ctrl_SetExternalDiffTargetMmps(0, 0);
  } else {
    Ctrl_SetExternalDiffTargetEnable(0U);
    Ctrl_StopNow();
  }
}

static void EmergencyStop(void)
{
  SetLineTrackEnabled(0U);
  Ctrl_StopNow();
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
#if APP_UART_CONSOLE_EN
  if (huart->Instance == USART2) {
    uint16_t next = (uint16_t)((s_rx_head + 1U) % UART_RX_FIFO_SIZE);
    if (next != s_rx_tail) {
      s_rx_fifo[s_rx_head] = s_rx_it_byte;
      s_rx_head = next;
    }
    HAL_UART_Receive_IT(&huart2, (uint8_t *)&s_rx_it_byte, 1);
  }
#else
  (void)huart;
#endif
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
#if APP_UART_CONSOLE_EN
  if (huart->Instance == USART2) {
    HAL_StatusTypeDef st;
    s_uart2_last_error = huart->ErrorCode;
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);
    st = HAL_UART_Receive_IT(&huart2, (uint8_t *)&s_rx_it_byte, 1);
    if (st == HAL_OK) {
      s_uart2_retry_pending = 0U;
      s_uart2_recover_flag = 1U;
    } else {
      s_uart2_recover_fail_ret = (uint32_t)st;
      s_uart2_retry_pending = 1U;
      s_uart2_recover_fail_flag = 1U;
    }
  }
#else
  (void)huart;
#endif
}

/* USER CODE END Application */


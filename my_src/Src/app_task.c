#include "app_task.h"

#include <stdio.h>
#include <string.h>
#include "cmsis_os.h"
#include "main.h"
#include "adc.h"
#include "i2c.h"
#include "ctrl.h"
#include "imu.h"
#include "gray_sensor.h"
#include "line_follow.h"
#include "oled.h"

extern volatile float g_battery_voltage;

static uint8_t AppTask_IsMotorEnableSwitchOn(void)
{
  GPIO_PinState st = HAL_GPIO_ReadPin(MOTOR_EN_SW_GPIO_Port, MOTOR_EN_SW_Pin);
  return (st == GPIO_PIN_SET) ? 1U : 0U;
}

static void SampleBatteryVoltageTask(void)
{
  static ADC_ChannelConfTypeDef sConfig = {0};
  static uint8_t adc_init_done = 0U;
  uint32_t adc_sum = 0U;
  uint32_t adc_avg = 0U;
  uint8_t i = 0U;

  if (adc_init_done == 0U) {
    sConfig.Channel = ADC_CHANNEL_8;  // PB0 (L150Pro battery ADC channel)
    sConfig.Rank = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;
    adc_init_done = 1U;
  }

  if (adc_init_done == 1U) {
    if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
      return;
    }
    adc_init_done = 2U;
  }

  for (i = 0U; i < 10U; i++) {
    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 1U) == HAL_OK) {
      adc_sum += HAL_ADC_GetValue(&hadc1);
    }
    HAL_ADC_Stop(&hadc1);
  }

  adc_avg = adc_sum / 10U;
  g_battery_voltage = (float)adc_avg * 3.3f * 11.0f * 0.99f / 4096.0f;
}

static void OledUiTask(uint8_t motor_en_sw)
{
  char line[24];
  uint8_t mode = Ctrl_GetMotionMode();
  const char *mode_name = "STOP";

  if (LineFollow_GetEnable() != 0U) {
    mode_name = "TRACK";
  } else if (mode == 1U) {
    mode_name = "FWD";
  } else if (mode == 2U) {
    mode_name = "BACK";
  } else if (mode == 3U) {
    mode_name = "LEFT";
  } else if (mode == 4U) {
    mode_name = "RIGHT";
  }

  memset(OLED_GRAM, 0, sizeof(OLED_GRAM));
  OLED_ShowString(0, 0, (const uint8_t *)"Diff Car");

  (void)snprintf(line, sizeof(line), "SW:%s MODE:%s",
                 (motor_en_sw != 0U) ? "ON" : "OFF",
                 mode_name);
  OLED_ShowString(0, 12, (const uint8_t *)line);

  (void)snprintf(line, sizeof(line), "REF:%d mm/s", (int)Ctrl_GetRefMmps());
  OLED_ShowString(0, 24, (const uint8_t *)line);

  {
    int32_t bat_centi = (int32_t)(g_battery_voltage * 100.0f + 0.5f);
    (void)snprintf(line, sizeof(line), "BAT:%ld.%02ld V",
                   (long)(bat_centi / 100),
                   (long)(bat_centi % 100));
  }
  OLED_ShowString(0, 36, (const uint8_t *)line);

  if (GraySensor_IsReady() != 0U) {
    (void)snprintf(line, sizeof(line), "GRAY:OK 0x%03lX",
                   (unsigned long)GraySensor_GetRaw());
  } else {
    (void)snprintf(line, sizeof(line), "GRAY:ERR");
  }
  OLED_ShowString(0, 48, (const uint8_t *)line);
  OLED_Refresh_Gram();
}

static void StartUiTask(void *argument)
{
  (void)argument;
  uint32_t imu_retry_tick = 0U;

  OLED_Init();
  OLED_ShowString(0, 0, (const uint8_t *)"L150Pro OLED READY");
  OLED_Refresh_Gram();
  osDelay(500U);

  if (IMU_Init(&hi2c2) != HAL_OK) {
    OLED_ShowString(0, 12, (const uint8_t *)"IMU INIT FAIL");
    OLED_Refresh_Gram();
  }
  (void)GraySensor_Init(&hi2c3);

  uint8_t ui_div = 0U;
  for (;;) {
    osDelay(10U);
    if (IMU_IsReady() != 0U) {
      (void)IMU_Update();
    } else if ((HAL_GetTick() - imu_retry_tick) >= 1000U) {
      imu_retry_tick = HAL_GetTick();
      (void)IMU_Init(&hi2c2);
    }
    (void)GraySensor_Update();
    ui_div++;
    if (ui_div >= 10U) {
      ui_div = 0U;
      SampleBatteryVoltageTask();
      OledUiTask(AppTask_IsMotorEnableSwitchOn());
    }
  }
}

void AppTask_Init(void)
{
  static const osThreadAttr_t uiTask_attr = {
    .name = "uiTask",
    .stack_size = 384 * 4,
    .priority = (osPriority_t)osPriorityBelowNormal,
  };
  (void)osThreadNew(StartUiTask, NULL, &uiTask_attr);
}

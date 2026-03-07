#include "gray_sensor.h"

#include "FreeRTOS.h"
#include "task.h"

#define GRAY_SENSOR_ADDR       (0x20U << 1)  /* PCA9555 7-bit 0x20 */
#define GRAY_INPUT_REG0        0x00U

static I2C_HandleTypeDef *s_hi2c = NULL;
static volatile uint16_t s_gray_raw = 0U;
static volatile uint8_t s_gray_ready = 0U;

static HAL_StatusTypeDef GraySensor_ReadRawInternal(I2C_HandleTypeDef *hi2c, uint16_t *raw)
{
  uint8_t buf[2];
  HAL_StatusTypeDef st;

  st = HAL_I2C_Mem_Read(hi2c, GRAY_SENSOR_ADDR, GRAY_INPUT_REG0,
                        I2C_MEMADD_SIZE_8BIT, buf, 2U, 20U);
  if (st != HAL_OK) {
    return st;
  }

  *raw = (uint16_t)((((uint16_t)buf[1]) << 8) | buf[0]) & 0x0FFFU;
  return HAL_OK;
}

HAL_StatusTypeDef GraySensor_Init(I2C_HandleTypeDef *hi2c)
{
  uint16_t raw = 0U;

  s_hi2c = NULL;
  s_gray_ready = 0U;
  s_gray_raw = 0U;

  if ((hi2c == NULL) || (GraySensor_ReadRawInternal(hi2c, &raw) != HAL_OK)) {
    return HAL_ERROR;
  }
  s_hi2c = hi2c;

  taskENTER_CRITICAL();
  s_gray_raw = raw;
  s_gray_ready = 1U;
  taskEXIT_CRITICAL();
  return HAL_OK;
}

HAL_StatusTypeDef GraySensor_Update(void)
{
  HAL_StatusTypeDef st;
  uint16_t raw = 0U;

  if (s_hi2c == NULL) {
    return HAL_ERROR;
  }

  st = GraySensor_ReadRawInternal(s_hi2c, &raw);
  if (st != HAL_OK) {
    taskENTER_CRITICAL();
    s_gray_ready = 0U;
    taskEXIT_CRITICAL();
    return st;
  }

  taskENTER_CRITICAL();
  s_gray_raw = raw;
  s_gray_ready = 1U;
  taskEXIT_CRITICAL();
  return HAL_OK;
}

uint8_t GraySensor_IsReady(void)
{
  return s_gray_ready;
}

uint16_t GraySensor_GetRaw(void)
{
  uint16_t raw;
  taskENTER_CRITICAL();
  raw = s_gray_raw;
  taskEXIT_CRITICAL();
  return raw;
}

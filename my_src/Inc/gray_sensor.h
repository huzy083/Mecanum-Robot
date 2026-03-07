#ifndef __GRAY_SENSOR_H__
#define __GRAY_SENSOR_H__

#include <stdint.h>
#include "i2c.h"

#ifdef __cplusplus
extern "C" {
#endif

HAL_StatusTypeDef GraySensor_Init(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef GraySensor_Update(void);
uint8_t GraySensor_IsReady(void);
uint16_t GraySensor_GetRaw(void);

#ifdef __cplusplus
}
#endif

#endif

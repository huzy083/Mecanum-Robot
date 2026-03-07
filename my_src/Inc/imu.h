#ifndef __IMU_H__
#define __IMU_H__

#include <stdint.h>
#include "i2c.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  float gx_dps;
  float gy_dps;
  float gz_dps;
  float ax_g;
  float ay_g;
  float az_g;
} ImuBodyData_t;

HAL_StatusTypeDef IMU_Init(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef IMU_Update(void);
uint8_t IMU_IsReady(void);
uint8_t IMU_GetWhoAmI(void);
void IMU_GetBodyData(ImuBodyData_t *out);

#ifdef __cplusplus
}
#endif

#endif

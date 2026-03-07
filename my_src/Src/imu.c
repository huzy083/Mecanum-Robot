#include "imu.h"

#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"

#define ICM20948_ADDR0       (0x68U << 1)
#define ICM20948_ADDR1       (0x69U << 1)
#define ICM20948_WHO_AM_I    0x00U
#define ICM20948_REG_BANK_SEL 0x7FU

#define ICM20948_PWR_MGMT_1  0x06U
#define ICM20948_PWR_MGMT_2  0x07U
#define ICM20948_ACCEL_XOUT_H 0x2DU
#define ICM20948_GYRO_XOUT_H 0x33U

#define ICM20948_GYRO_CONFIG_1 0x01U
#define ICM20948_ACCEL_CONFIG  0x14U

#define ICM20948_EXPECT_WHOAMI 0xEAU

#define GYRO_LSB_PER_DPS 16.4f
#define ACC_LSB_PER_G    8192.0f

static I2C_HandleTypeDef *s_hi2c = NULL;
static uint16_t s_addr = ICM20948_ADDR0;
static uint8_t s_ready = 0U;
static uint8_t s_whoami = 0U;

static float s_gx_bias = 0.0f;
static float s_gy_bias = 0.0f;
static float s_gz_bias = 0.0f;

static ImuBodyData_t s_body_data;

static HAL_StatusTypeDef Imu_WriteReg(uint8_t reg, uint8_t val)
{
  return HAL_I2C_Mem_Write(s_hi2c, s_addr, reg, I2C_MEMADD_SIZE_8BIT, &val, 1U, 20U);
}

static HAL_StatusTypeDef Imu_ReadReg(uint8_t reg, uint8_t *val)
{
  return HAL_I2C_Mem_Read(s_hi2c, s_addr, reg, I2C_MEMADD_SIZE_8BIT, val, 1U, 20U);
}

static HAL_StatusTypeDef Imu_ReadBurst(uint8_t reg, uint8_t *buf, uint16_t len)
{
  return HAL_I2C_Mem_Read(s_hi2c, s_addr, reg, I2C_MEMADD_SIZE_8BIT, buf, len, 20U);
}

static HAL_StatusTypeDef Imu_SelectBank(uint8_t bank)
{
  return Imu_WriteReg(ICM20948_REG_BANK_SEL, (uint8_t)(bank << 4));
}

static int16_t Imu_Be16(const uint8_t *p)
{
  return (int16_t)((((uint16_t)p[0]) << 8) | p[1]);
}

static void Imu_MapToBody(float gx, float gy, float gz, float ax, float ay, float az)
{
  /* User-defined installation:
   * car forward = IMU -Y
   * car left    = IMU +X
   */
  taskENTER_CRITICAL();
  s_body_data.gx_dps = gx;
  s_body_data.gy_dps = -gy;
  s_body_data.gz_dps = gz;
  s_body_data.ax_g = ax;
  s_body_data.ay_g = -ay;
  s_body_data.az_g = az;
  taskEXIT_CRITICAL();
}

static HAL_StatusTypeDef Imu_DetectAddress(void)
{
  uint8_t who = 0U;
  HAL_StatusTypeDef st;
  uint8_t retry;

  s_whoami = 0U;
  for (retry = 0U; retry < 10U; retry++) {
    s_addr = ICM20948_ADDR0;
    (void)Imu_WriteReg(ICM20948_REG_BANK_SEL, 0x00U);
    st = Imu_ReadReg(ICM20948_WHO_AM_I, &who);
    if ((st == HAL_OK) && (who == ICM20948_EXPECT_WHOAMI)) {
      s_whoami = who;
      return HAL_OK;
    }

    s_addr = ICM20948_ADDR1;
    (void)Imu_WriteReg(ICM20948_REG_BANK_SEL, 0x00U);
    st = Imu_ReadReg(ICM20948_WHO_AM_I, &who);
    if ((st == HAL_OK) && (who == ICM20948_EXPECT_WHOAMI)) {
      s_whoami = who;
      return HAL_OK;
    }

    s_whoami = who;
    osDelay(5U);
  }
  return HAL_ERROR;
}

static HAL_StatusTypeDef Imu_Config(void)
{
  if (Imu_SelectBank(0U) != HAL_OK) return HAL_ERROR;
  if (Imu_WriteReg(ICM20948_PWR_MGMT_1, 0x80U) != HAL_OK) return HAL_ERROR;
  osDelay(50U);
  if (Imu_WriteReg(ICM20948_PWR_MGMT_1, 0x01U) != HAL_OK) return HAL_ERROR;
  if (Imu_WriteReg(ICM20948_PWR_MGMT_2, 0x00U) != HAL_OK) return HAL_ERROR;

  if (Imu_SelectBank(2U) != HAL_OK) return HAL_ERROR;
  /* Gyro: +-2000dps, DLPF on (FS_SEL=3, FCHOICE=1, DLPFCFG=3) */
  if (Imu_WriteReg(ICM20948_GYRO_CONFIG_1, 0x1FU) != HAL_OK) return HAL_ERROR;
  /* Accel: +-4g, DLPF on */
  if (Imu_WriteReg(ICM20948_ACCEL_CONFIG, 0x09U) != HAL_OK) return HAL_ERROR;

  if (Imu_SelectBank(0U) != HAL_OK) return HAL_ERROR;
  return HAL_OK;
}

static HAL_StatusTypeDef Imu_CalibGyroBias(uint16_t samples)
{
  uint8_t buf[6];
  uint16_t i;
  float sx = 0.0f;
  float sy = 0.0f;
  float sz = 0.0f;

  if (samples == 0U) {
    return HAL_ERROR;
  }

  if (Imu_SelectBank(0U) != HAL_OK) return HAL_ERROR;
  for (i = 0U; i < samples; i++) {
    if (Imu_ReadBurst(ICM20948_GYRO_XOUT_H, buf, sizeof(buf)) != HAL_OK) return HAL_ERROR;
    sx += ((float)Imu_Be16(&buf[0])) / GYRO_LSB_PER_DPS;
    sy += ((float)Imu_Be16(&buf[2])) / GYRO_LSB_PER_DPS;
    sz += ((float)Imu_Be16(&buf[4])) / GYRO_LSB_PER_DPS;
    osDelay(2U);
  }

  s_gx_bias = sx / (float)samples;
  s_gy_bias = sy / (float)samples;
  s_gz_bias = sz / (float)samples;
  return HAL_OK;
}

HAL_StatusTypeDef IMU_Init(I2C_HandleTypeDef *hi2c)
{
  memset(&s_body_data, 0, sizeof(s_body_data));
  s_hi2c = hi2c;
  s_ready = 0U;
  s_whoami = 0U;
  s_gx_bias = 0.0f;
  s_gy_bias = 0.0f;
  s_gz_bias = 0.0f;

  if (s_hi2c == NULL) {
    return HAL_ERROR;
  }

  (void)HAL_I2C_DeInit(s_hi2c);
  (void)HAL_I2C_Init(s_hi2c);
  osDelay(30U);

  if (Imu_DetectAddress() != HAL_OK) {
    return HAL_ERROR;
  }
  if (Imu_Config() != HAL_OK) {
    return HAL_ERROR;
  }
  if (Imu_CalibGyroBias(200U) != HAL_OK) {
    return HAL_ERROR;
  }

  s_ready = 1U;
  return HAL_OK;
}

HAL_StatusTypeDef IMU_Update(void)
{
  uint8_t buf[12];
  float ax;
  float ay;
  float az;
  float gx;
  float gy;
  float gz;

  if ((s_ready == 0U) || (s_hi2c == NULL)) {
    return HAL_ERROR;
  }

  if (Imu_SelectBank(0U) != HAL_OK) {
    s_ready = 0U;
    return HAL_ERROR;
  }
  if (Imu_ReadBurst(ICM20948_ACCEL_XOUT_H, buf, sizeof(buf)) != HAL_OK) {
    s_ready = 0U;
    return HAL_ERROR;
  }

  ax = ((float)Imu_Be16(&buf[0])) / ACC_LSB_PER_G;
  ay = ((float)Imu_Be16(&buf[2])) / ACC_LSB_PER_G;
  az = ((float)Imu_Be16(&buf[4])) / ACC_LSB_PER_G;
  gx = ((float)Imu_Be16(&buf[6])) / GYRO_LSB_PER_DPS - s_gx_bias;
  gy = ((float)Imu_Be16(&buf[8])) / GYRO_LSB_PER_DPS - s_gy_bias;
  gz = ((float)Imu_Be16(&buf[10])) / GYRO_LSB_PER_DPS - s_gz_bias;

  Imu_MapToBody(gx, gy, gz, ax, ay, az);
  return HAL_OK;
}

uint8_t IMU_IsReady(void)
{
  return s_ready;
}

uint8_t IMU_GetWhoAmI(void)
{
  return s_whoami;
}

void IMU_GetBodyData(ImuBodyData_t *out)
{
  if (out == NULL) {
    return;
  }
  taskENTER_CRITICAL();
  *out = s_body_data;
  taskEXIT_CRITICAL();
}

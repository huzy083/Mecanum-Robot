#include "ctrl.h"

#include <stdio.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "motor.h"
#include "encoder.h"
#include "imu.h"

/* Encoder feedback polarity for closed-loop.
 * 1 means invert measured speed sign, 0 means keep raw sign.
 */
#define ENC_INV_LEFT   1
#define ENC_INV_RIGHT  0

#define CTRL_SAMPLE_HZ          200.0f
#define CTRL_ENCODER_MULTIPLES    4.0f
#define CTRL_ENCODER_LINES      500.0f
#define CTRL_GEAR_RATIO          30.0f
#define CTRL_WHEEL_DIAMETER_M     0.065f
#define CTRL_PI                  3.1415926f
#define CTRL_ENCODER_PRECISION (CTRL_ENCODER_MULTIPLES * CTRL_ENCODER_LINES * CTRL_GEAR_RATIO)
#define CTRL_WHEEL_PERIMETER_M (CTRL_WHEEL_DIAMETER_M * CTRL_PI)
#define CTRL_MPS_PER_COUNT     (CTRL_SAMPLE_HZ * CTRL_WHEEL_PERIMETER_M / CTRL_ENCODER_PRECISION)
/* Keep a small margin below MOTOR_PWM_MAX(16799) to reduce sustained saturation stress. */
#define CTRL_OUT_LIMIT       10800.0f
#define CTRL_TARGET_SLEW_MPS_PER_TICK 0.006f
#define CTRL_SPEED_LPF_ALPHA          0.35f
#define CTRL_DEFAULT_KP            13672.0f
#define CTRL_DEFAULT_KI             7000.0f
#define CTRL_DEFAULT_YAW_KH            5.0f
#define CTRL_PRECHARGE_PWM_PER_MPS 97500.0f
#define CTRL_START_BOOST_PWM  3000.0f
#define CTRL_START_SPD_THR_MPS   0.02f
#define CTRL_START_TGT_THR_MPS   0.006f
#define CTRL_START_BOOST_MAX_TICK 20U
#define CTRL_DT_S                 0.005f
#define CTRL_YAW_DELTA_MAX_MMPS   80.0f
#define CTRL_YAW_ERR_DEADZONE_DEG 0.0f
#define CTRL_YAW_GZ_DAMP_MMPS_PER_DPS 1.5f
#define CTRL_GZ_LPF_ALPHA         0.1f
#define CTRL_STATIONARY_DEADZONE_DEG     2.0f
#define CTRL_STATIONARY_SPIN_MAX_MMPS  100.0f
#define CTRL_STATIONARY_BOOST_PWM     2500.0f

extern int16_t g_motor_pwm[4];
extern volatile EncoderSpeed_t g_encoder_speed;

static float s_kp = CTRL_DEFAULT_KP;
static float s_ki = CTRL_DEFAULT_KI;
static float s_yaw_kh = CTRL_DEFAULT_YAW_KH;  /* mm/s per deg */
static uint8_t s_yaw_hold_en = 0U;
static uint8_t s_stationary_hold_en = 0U;

/* 0:stop, 1:w, 2:s, 3:a, 4:d */
static uint8_t s_motion_mode = 0U;
/* UART speed reference in mm/s (human-readable unit). */
static int16_t s_cmd_mmps = 150;
static int16_t s_target_left = 0;
static int16_t s_target_right = 0;
static float s_pi_l_out = 0.0f;
static float s_pi_r_out = 0.0f;
static float s_pi_l_last_err = 0.0f;
static float s_pi_r_last_err = 0.0f;
static float s_target_l_mps_f = 0.0f;
static float s_target_r_mps_f = 0.0f;
static float s_speed_l_mps_f = 0.0f;
static float s_speed_r_mps_f = 0.0f;
static uint8_t s_start_boost_l_ticks = 0U;
static uint8_t s_start_boost_r_ticks = 0U;
static float s_yaw_deg = 0.0f;
static float s_yaw_ref = 0.0f;
static float s_gz_lpf = 0.0f;
static float s_stat_pi_out = 0.0f;
static float s_stat_pi_last_err = 0.0f;
static uint8_t s_yaw_ref_inited = 0U;
static uint8_t s_ext_target_en = 0U;
static int16_t s_ext_left_mmps = 0;
static int16_t s_ext_right_mmps = 0;
static uint8_t              s_log_mode = 0U;
static UART_HandleTypeDef  *s_log_uart = NULL;
static char s_wave_buf[48];

static float WrapDeg180(float deg)
{
  while (deg > 180.0f) deg -= 360.0f;
  while (deg < -180.0f) deg += 360.0f;
  return deg;
}

static void ApplyDiffMotor(int16_t left_pwm, int16_t right_pwm)
{
  g_motor_pwm[0] = left_pwm;
  g_motor_pwm[1] = right_pwm;
  g_motor_pwm[2] = 0;
  g_motor_pwm[3] = 0;
  Motor_SetPWM(g_motor_pwm[0], g_motor_pwm[1], 0, 0);
}

static int16_t MmpsToCount(int16_t mmps)
{
  float counts = ((float)mmps / 1000.0f) / CTRL_MPS_PER_COUNT;
  if (counts > 32767.0f) counts = 32767.0f;
  if (counts < -32768.0f) counts = -32768.0f;
  return (int16_t)((counts >= 0.0f) ? (counts + 0.5f) : (counts - 0.5f));
}

static void RefreshTargetsByMode(void)
{
  if (s_ext_target_en != 0U) {
    s_target_left = MmpsToCount(s_ext_left_mmps);
    s_target_right = MmpsToCount(s_ext_right_mmps);
    return;
  }
  int16_t base = MmpsToCount(s_cmd_mmps);
  switch (s_motion_mode) {
    case 1: /* w */
      s_target_left = -base;
      s_target_right = -base;
      break;
    case 2: /* s */
      s_target_left = base;
      s_target_right = base;
      break;
    case 3: /* a */
      s_target_left = base;
      s_target_right = -base;
      break;
    case 4: /* d */
      s_target_left = -base;
      s_target_right = base;
      break;
    default:
      s_target_left = 0;
      s_target_right = 0;
      break;
  }
}

static void ReadEncoderSpeedSnapshot(float *speed_l, float *speed_r)
{
  int32_t raw_l = 0;
  int32_t raw_r = 0;
  taskENTER_CRITICAL();
  raw_l = g_encoder_speed.motor_a;
  raw_r = g_encoder_speed.motor_b;
  taskEXIT_CRITICAL();
  *speed_l = (float)raw_l;
  *speed_r = (float)raw_r;
}

void Ctrl_Init(void)
{
  Ctrl_StopNow();
}

void Ctrl_StopNow(void)
{
  s_motion_mode = 0U;
  s_ext_target_en = 0U;
  s_ext_left_mmps = 0;
  s_ext_right_mmps = 0;
  RefreshTargetsByMode();
  s_target_l_mps_f = 0.0f;
  s_target_r_mps_f = 0.0f;
  s_speed_l_mps_f = 0.0f;
  s_speed_r_mps_f = 0.0f;
  s_pi_l_out = 0.0f;
  s_pi_r_out = 0.0f;
  s_pi_l_last_err = 0.0f;
  s_pi_r_last_err = 0.0f;
  s_start_boost_l_ticks = 0U;
  s_start_boost_r_ticks = 0U;
  s_stat_pi_out = 0.0f;
  s_stat_pi_last_err = 0.0f;
  s_yaw_ref = s_yaw_deg;
  ApplyDiffMotor(0, 0);
}

void Ctrl_SetMotionMode(uint8_t mode)
{
  uint8_t was_stopped = (s_motion_mode == 0U) ? 1U : 0U;

  s_ext_target_en = 0U;
  s_motion_mode = mode;
  RefreshTargetsByMode();

  if (was_stopped != 0U && mode != 0U) {
    /* Precharge PI output on start to avoid integral wind-up during target slew ramp. */
    float tgt_l_mps = (float)s_target_left * CTRL_MPS_PER_COUNT;
    float tgt_r_mps = (float)s_target_right * CTRL_MPS_PER_COUNT;

    s_pi_l_out = tgt_l_mps * CTRL_PRECHARGE_PWM_PER_MPS;
    s_pi_r_out = tgt_r_mps * CTRL_PRECHARGE_PWM_PER_MPS;

    if (s_pi_l_out > CTRL_OUT_LIMIT) s_pi_l_out = CTRL_OUT_LIMIT;
    if (s_pi_l_out < -CTRL_OUT_LIMIT) s_pi_l_out = -CTRL_OUT_LIMIT;
    if (s_pi_r_out > CTRL_OUT_LIMIT) s_pi_r_out = CTRL_OUT_LIMIT;
    if (s_pi_r_out < -CTRL_OUT_LIMIT) s_pi_r_out = -CTRL_OUT_LIMIT;

    s_pi_l_last_err = 0.0f;
    s_pi_r_last_err = 0.0f;
    s_start_boost_l_ticks = 0U;
    s_start_boost_r_ticks = 0U;
  }

  if (((mode == 1U) || (mode == 2U)) && (s_yaw_hold_en != 0U)) {
    s_yaw_ref = s_yaw_deg;
  }
}

uint8_t Ctrl_GetMotionMode(void)
{
  return s_motion_mode;
}

void Ctrl_SetRefMmps(int16_t mmps)
{
  s_cmd_mmps = mmps;
  RefreshTargetsByMode();
}

int16_t Ctrl_GetRefMmps(void)
{
  return s_cmd_mmps;
}

void Ctrl_Update(void)
{
  ImuBodyData_t imu_data;
  float yaw_err_deg = 0.0f;
  float yaw_delta_mps = 0.0f;
  float speed_l = 0.0f;
  float speed_r = 0.0f;
  if (IMU_IsReady() != 0U) {
    IMU_GetBodyData(&imu_data);
    s_gz_lpf += CTRL_GZ_LPF_ALPHA * (imu_data.gz_dps - s_gz_lpf);
    s_yaw_deg += imu_data.gz_dps * CTRL_DT_S;
    s_yaw_deg = WrapDeg180(s_yaw_deg);
  }
  if ((s_yaw_ref_inited == 0U) && (IMU_IsReady() != 0U)) {
    s_yaw_ref = s_yaw_deg;
    s_yaw_ref_inited = 1U;
  }

  ReadEncoderSpeedSnapshot(&speed_l, &speed_r);
#if ENC_INV_LEFT
  speed_l = -speed_l;
#endif
#if ENC_INV_RIGHT
  speed_r = -speed_r;
#endif
  /* encoder delta -> m/s */
  float speed_l_mps = speed_l * CTRL_MPS_PER_COUNT;
  float speed_r_mps = speed_r * CTRL_MPS_PER_COUNT;

  if ((s_motion_mode == 0U) && (s_ext_target_en == 0U)) {
    /* Stop mode: clear running PI state first. */
    s_target_l_mps_f = 0.0f;
    s_target_r_mps_f = 0.0f;
    s_speed_l_mps_f = speed_l_mps;
    s_speed_r_mps_f = speed_r_mps;
    s_pi_l_out = 0.0f;
    s_pi_r_out = 0.0f;
    s_pi_l_last_err = 0.0f;
    s_pi_r_last_err = 0.0f;
    s_start_boost_l_ticks = 0U;
    s_start_boost_r_ticks = 0U;
    if ((s_stationary_hold_en != 0U) && (s_yaw_hold_en != 0U) && (IMU_IsReady() != 0U)) {
      float yaw_err = WrapDeg180(s_yaw_ref - s_yaw_deg);
      if ((yaw_err > CTRL_STATIONARY_DEADZONE_DEG) || (yaw_err < -CTRL_STATIONARY_DEADZONE_DEG)) {
        float spin_mmps = s_yaw_kh * yaw_err;
        float target_spin;
        float actual_spin;
        float spin_err;
        float out;
        if (spin_mmps > CTRL_STATIONARY_SPIN_MAX_MMPS) spin_mmps = CTRL_STATIONARY_SPIN_MAX_MMPS;
        if (spin_mmps < -CTRL_STATIONARY_SPIN_MAX_MMPS) spin_mmps = -CTRL_STATIONARY_SPIN_MAX_MMPS;
        target_spin = spin_mmps / 1000.0f;
        actual_spin = (speed_l_mps - speed_r_mps) * 0.5f;
        spin_err = target_spin - actual_spin;

        s_stat_pi_out += s_kp * (spin_err - s_stat_pi_last_err) + s_ki * spin_err;
        s_stat_pi_last_err = spin_err;
        if (s_stat_pi_out > CTRL_OUT_LIMIT) s_stat_pi_out = CTRL_OUT_LIMIT;
        if (s_stat_pi_out < -CTRL_OUT_LIMIT) s_stat_pi_out = -CTRL_OUT_LIMIT;

        out = s_stat_pi_out;
        if ((out > 0.0f) && (out < CTRL_STATIONARY_BOOST_PWM)) out = CTRL_STATIONARY_BOOST_PWM;
        if ((out < 0.0f) && (out > -CTRL_STATIONARY_BOOST_PWM)) out = -CTRL_STATIONARY_BOOST_PWM;

        ApplyDiffMotor((int16_t)out, (int16_t)-out);
      } else {
        s_stat_pi_out = 0.0f;
        s_stat_pi_last_err = 0.0f;
        ApplyDiffMotor(0, 0);
      }
    } else {
      s_stat_pi_out = 0.0f;
      s_stat_pi_last_err = 0.0f;
      ApplyDiffMotor(0, 0);
    }
    return;
  }

  float target_l_mps_raw = (float)s_target_left * CTRL_MPS_PER_COUNT;
  float target_r_mps_raw = (float)s_target_right * CTRL_MPS_PER_COUNT;
  if ((s_yaw_hold_en != 0U) && ((s_motion_mode == 1U) || (s_motion_mode == 2U))) {
    yaw_err_deg = WrapDeg180(s_yaw_ref - s_yaw_deg);
    if ((yaw_err_deg < CTRL_YAW_ERR_DEADZONE_DEG) && (yaw_err_deg > -CTRL_YAW_ERR_DEADZONE_DEG)) {
      yaw_err_deg = 0.0f;
    }
    yaw_delta_mps = (s_yaw_kh * yaw_err_deg - CTRL_YAW_GZ_DAMP_MMPS_PER_DPS * s_gz_lpf) / 1000.0f;
    if (yaw_delta_mps > (CTRL_YAW_DELTA_MAX_MMPS / 1000.0f)) {
      yaw_delta_mps = CTRL_YAW_DELTA_MAX_MMPS / 1000.0f;
    }
    if (yaw_delta_mps < -(CTRL_YAW_DELTA_MAX_MMPS / 1000.0f)) {
      yaw_delta_mps = -(CTRL_YAW_DELTA_MAX_MMPS / 1000.0f);
    }
    target_l_mps_raw += yaw_delta_mps;
    target_r_mps_raw -= yaw_delta_mps;
  }
  float step_l = target_l_mps_raw - s_target_l_mps_f;
  float step_r = target_r_mps_raw - s_target_r_mps_f;
  if (step_l > CTRL_TARGET_SLEW_MPS_PER_TICK) step_l = CTRL_TARGET_SLEW_MPS_PER_TICK;
  if (step_l < -CTRL_TARGET_SLEW_MPS_PER_TICK) step_l = -CTRL_TARGET_SLEW_MPS_PER_TICK;
  if (step_r > CTRL_TARGET_SLEW_MPS_PER_TICK) step_r = CTRL_TARGET_SLEW_MPS_PER_TICK;
  if (step_r < -CTRL_TARGET_SLEW_MPS_PER_TICK) step_r = -CTRL_TARGET_SLEW_MPS_PER_TICK;
  s_target_l_mps_f += step_l;
  s_target_r_mps_f += step_r;

  s_speed_l_mps_f += CTRL_SPEED_LPF_ALPHA * (speed_l_mps - s_speed_l_mps_f);
  s_speed_r_mps_f += CTRL_SPEED_LPF_ALPHA * (speed_r_mps - s_speed_r_mps_f);

  float err_l = s_target_l_mps_f - s_speed_l_mps_f;
  float err_r = s_target_r_mps_f - s_speed_r_mps_f;

  /* L150Pro-style incremental PI:
   * pwm += kp*(e[k]-e[k-1]) + ki*e[k]
   */
  s_pi_l_out += s_kp * (err_l - s_pi_l_last_err) + s_ki * err_l;
  s_pi_r_out += s_kp * (err_r - s_pi_r_last_err) + s_ki * err_r;
  s_pi_l_last_err = err_l;
  s_pi_r_last_err = err_r;

  /* Startup boost: improve "command sent but motor hesitates" at low speed. */
  if (s_target_l_mps_f < CTRL_START_TGT_THR_MPS && s_target_l_mps_f > -CTRL_START_TGT_THR_MPS) {
    s_start_boost_l_ticks = 0;
  } else if (s_speed_l_mps_f > CTRL_START_SPD_THR_MPS || s_speed_l_mps_f < -CTRL_START_SPD_THR_MPS) {
    s_start_boost_l_ticks = 0;
  } else if (s_start_boost_l_ticks < CTRL_START_BOOST_MAX_TICK) {
    if (s_pi_l_out < CTRL_START_BOOST_PWM && s_pi_l_out > -CTRL_START_BOOST_PWM) {
      s_pi_l_out = (s_target_l_mps_f > 0.0f) ? CTRL_START_BOOST_PWM : -CTRL_START_BOOST_PWM;
    }
    s_start_boost_l_ticks++;
  }

  if (s_target_r_mps_f < CTRL_START_TGT_THR_MPS && s_target_r_mps_f > -CTRL_START_TGT_THR_MPS) {
    s_start_boost_r_ticks = 0;
  } else if (s_speed_r_mps_f > CTRL_START_SPD_THR_MPS || s_speed_r_mps_f < -CTRL_START_SPD_THR_MPS) {
    s_start_boost_r_ticks = 0;
  } else if (s_start_boost_r_ticks < CTRL_START_BOOST_MAX_TICK) {
    if (s_pi_r_out < CTRL_START_BOOST_PWM && s_pi_r_out > -CTRL_START_BOOST_PWM) {
      s_pi_r_out = (s_target_r_mps_f > 0.0f) ? CTRL_START_BOOST_PWM : -CTRL_START_BOOST_PWM;
    }
    s_start_boost_r_ticks++;
  }

  if (s_pi_l_out > CTRL_OUT_LIMIT) s_pi_l_out = CTRL_OUT_LIMIT;
  if (s_pi_l_out < -CTRL_OUT_LIMIT) s_pi_l_out = -CTRL_OUT_LIMIT;
  if (s_pi_r_out > CTRL_OUT_LIMIT) s_pi_r_out = CTRL_OUT_LIMIT;
  if (s_pi_r_out < -CTRL_OUT_LIMIT) s_pi_r_out = -CTRL_OUT_LIMIT;

  ApplyDiffMotor((int16_t)s_pi_l_out, (int16_t)s_pi_r_out);

  /* Waveform log output: 50Hz = 1 frame for every 4 control ticks. */
  if (s_log_mode != 0U && s_log_uart != NULL) {
    static uint8_t s_log_div = 0U;
    s_log_div++;
    if (s_log_div >= 4U) {
      s_log_div = 0U;
      int32_t tgt_mmps = (int32_t)(s_target_l_mps_f * 1000.0f);
      int32_t spd_mmps = (int32_t)(s_speed_l_mps_f  * 1000.0f);
      int32_t pwm_out  = (int32_t)s_pi_l_out;
      if (s_log_uart->gState == HAL_UART_STATE_READY) {
        int len = snprintf(s_wave_buf, sizeof(s_wave_buf), "tgt=%ld,spd=%ld,pwm=%ld\r\n",
                           (long)tgt_mmps, (long)spd_mmps, (long)pwm_out);
        if (len > 0 && len < (int)sizeof(s_wave_buf)) {
          (void)HAL_UART_Transmit_IT(s_log_uart, (uint8_t *)s_wave_buf, (uint16_t)len);
        }
      }
    }
  }
}

void Ctrl_PrintSnapshot(UART_HandleTypeDef *huart, const char *tag, int32_t battery_mV)
{
  int32_t tgt_l = s_target_left;
  int32_t tgt_r = s_target_right;
  /* Print filtered speed used by PI, unit: mm/s */
  int32_t speed_l_mmps = (int32_t)(s_speed_l_mps_f * 1000.0f);
  int32_t speed_r_mmps = (int32_t)(s_speed_r_mps_f * 1000.0f);
  int32_t tgt_l_mmps = (int32_t)(tgt_l * CTRL_MPS_PER_COUNT * 1000.0f);
  int32_t tgt_r_mmps = (int32_t)(tgt_r * CTRL_MPS_PER_COUNT * 1000.0f);
  DEBUG_LOG(huart,
            "%s ref=%d tgtL=%ld tgtR=%ld spdL=%ld spdR=%ld outL=%d outR=%d bat_mV=%ld",
            tag,
            s_cmd_mmps,
            (long)tgt_l_mmps,
            (long)tgt_r_mmps,
            (long)speed_l_mmps,
            (long)speed_r_mmps,
            (int16_t)s_pi_l_out,
            (int16_t)s_pi_r_out,
            (long)battery_mV);
}

void Ctrl_SetKp(float kp)          { s_kp = kp; }
float Ctrl_GetKp(void)             { return s_kp; }
void Ctrl_SetKi(float ki)          { s_ki = ki; }
float Ctrl_GetKi(void)             { return s_ki; }
void Ctrl_SetYawHoldKp(float kh)   { s_yaw_kh = kh; }
float Ctrl_GetYawHoldKp(void)      { return s_yaw_kh; }
void Ctrl_SetYawHoldEnabled(uint8_t en)
{
  s_yaw_hold_en = (en != 0U) ? 1U : 0U;
  if ((s_yaw_hold_en != 0U) && ((s_motion_mode == 1U) || (s_motion_mode == 2U))) {
    s_yaw_ref = s_yaw_deg;
  }
}
uint8_t Ctrl_GetYawHoldEnabled(void)    { return s_yaw_hold_en; }
float Ctrl_GetYawDeg(void)         { return s_yaw_deg; }
void Ctrl_SetStationaryHold(uint8_t en) { s_stationary_hold_en = (en != 0U) ? 1U : 0U; }
uint8_t Ctrl_GetStationaryHold(void)    { return s_stationary_hold_en; }
void Ctrl_SetExternalDiffTargetMmps(int16_t left_mmps, int16_t right_mmps)
{
  s_ext_left_mmps = left_mmps;
  s_ext_right_mmps = right_mmps;
  s_ext_target_en = 1U;
  RefreshTargetsByMode();
}
void Ctrl_SetExternalDiffTargetEnable(uint8_t en)
{
  s_ext_target_en = (en != 0U) ? 1U : 0U;
  if (s_ext_target_en == 0U) {
    s_ext_left_mmps = 0;
    s_ext_right_mmps = 0;
  }
  RefreshTargetsByMode();
}
uint8_t Ctrl_GetExternalDiffTargetEnable(void) { return s_ext_target_en; }

void Ctrl_SetLogMode(uint8_t en, UART_HandleTypeDef *h)
{
  s_log_mode = en;
  s_log_uart = h;
}

uint8_t Ctrl_GetLogMode(void) { return s_log_mode; }

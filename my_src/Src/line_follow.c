#include "line_follow.h"
#include <stddef.h>

#define LF_BASE_SPEED_MMPS      (-120)
#define LF_TURN_SPEED_MMPS      (-103)
#define LF_MIN_SPEED_MMPS       (-260)
#define LF_MAX_SPEED_MMPS       (-40)
#define LF_KP_MMPS_PER_ERR      14.0f
#define LF_KD_MMPS_PER_ERR      9.0f
#define LF_DELTA_LIMIT_MMPS     90.0f
#define LF_ERR_LPF_ALPHA        0.35f
#define LF_ERR_POLARITY         (-1.0f)
#define LF_TURN_ENTER_ERR_TH    4.0f
#define LF_TURN_EXIT_CENTER_CNT 2U
#define LF_TURN_BIAS_MMPS       65
#define LF_LOST_BIAS_MMPS       70

typedef enum {
  LF_TRACK = 0,
  LF_TURN_LEFT,
  LF_TURN_RIGHT,
  LF_LOST
} LineFollowState_t;

static uint8_t s_enable = 0U;
static LineFollowState_t s_state = LF_TRACK;
static float s_err_f = 0.0f;
static float s_err_last = 0.0f;
static int8_t s_last_dir = 0;
static uint8_t s_reacquire_cnt = 0U;

static int16_t clamp_i16(int16_t x, int16_t lo, int16_t hi)
{
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

static uint8_t bit_ch(uint16_t raw, uint8_t ch)
{
  return ((raw & (1U << (ch - 1U))) != 0U) ? 1U : 0U;
}

void LineFollow_Init(void)
{
  s_enable = 0U;
  s_state = LF_TRACK;
  s_err_f = 0.0f;
  s_err_last = 0.0f;
  s_last_dir = 0;
  s_reacquire_cnt = 0U;
}

void LineFollow_SetEnable(uint8_t en)
{
  s_enable = (en != 0U) ? 1U : 0U;
  s_state = LF_TRACK;
  s_err_f = 0.0f;
  s_err_last = 0.0f;
  s_reacquire_cnt = 0U;
}

uint8_t LineFollow_GetEnable(void)
{
  return s_enable;
}

void LineFollow_Update(uint16_t gray_raw, LineFollowOutput_t *out)
{
  uint8_t i;
  uint8_t cnt = 0U;
  float sum = 0.0f;
  float err_now = 0.0f;
  float derr;
  float delta;
  int16_t left;
  int16_t right;
  uint8_t center_lock;
  float err_pol;

  if (out == NULL) {
    return;
  }
  out->left_mmps = 0;
  out->right_mmps = 0;
  out->err_x10 = 0;
  out->valid = 0U;

  if (s_enable == 0U) {
    return;
  }

  for (i = 1U; i <= 12U; i++) {
    if (bit_ch(gray_raw, i) != 0U) {
      /* Sensor numbering from original board:
       * P1 ... P12 is right -> left.
       * Positive error means line is on the right side.
       */
      sum += (6.5f - (float)i);
      cnt++;
    }
  }

  center_lock = (uint8_t)((bit_ch(gray_raw, 6U) != 0U) && (bit_ch(gray_raw, 7U) != 0U));
  err_now = (cnt > 0U) ? (sum / (float)cnt) : 0.0f;
  err_pol = LF_ERR_POLARITY * err_now;

  if (cnt == 0U) {
    s_state = LF_LOST;
    s_reacquire_cnt = 0U;
  } else if (s_state == LF_TRACK) {
    if ((center_lock == 0U) && ((err_pol > LF_TURN_ENTER_ERR_TH) || (err_pol < -LF_TURN_ENTER_ERR_TH))) {
      s_state = (err_pol > 0.0f) ? LF_TURN_LEFT : LF_TURN_RIGHT;
      s_reacquire_cnt = 0U;
    }
  } else if (s_state == LF_LOST) {
    if ((center_lock == 0U) && ((err_pol > LF_TURN_ENTER_ERR_TH) || (err_pol < -LF_TURN_ENTER_ERR_TH))) {
      s_state = (err_pol > 0.0f) ? LF_TURN_LEFT : LF_TURN_RIGHT;
    } else {
      s_state = LF_TRACK;
    }
    s_reacquire_cnt = 0U;
  } else {
    if (center_lock != 0U) {
      if (++s_reacquire_cnt >= LF_TURN_EXIT_CENTER_CNT) {
        s_state = LF_TRACK;
        s_reacquire_cnt = 0U;
        /* Re-enter track mode with current line error to avoid a stale turn-state kick. */
        s_err_f = err_pol;
        s_err_last = err_pol;
      }
    } else {
      s_reacquire_cnt = 0U;
    }
  }

  if (s_state == LF_LOST) {
    int16_t bias = (s_last_dir >= 0) ? LF_LOST_BIAS_MMPS : -LF_LOST_BIAS_MMPS;
    out->left_mmps = clamp_i16((int16_t)(LF_TURN_SPEED_MMPS + bias), LF_MIN_SPEED_MMPS, LF_MAX_SPEED_MMPS);
    out->right_mmps = clamp_i16((int16_t)(LF_TURN_SPEED_MMPS - bias), LF_MIN_SPEED_MMPS, LF_MAX_SPEED_MMPS);
    out->valid = 1U;
    return;
  }

  if (s_state == LF_TURN_LEFT) {
    out->left_mmps = clamp_i16((int16_t)(LF_TURN_SPEED_MMPS + LF_TURN_BIAS_MMPS), LF_MIN_SPEED_MMPS, LF_MAX_SPEED_MMPS);
    out->right_mmps = clamp_i16((int16_t)(LF_TURN_SPEED_MMPS - LF_TURN_BIAS_MMPS), LF_MIN_SPEED_MMPS, LF_MAX_SPEED_MMPS);
    s_last_dir = -1;
    out->valid = 1U;
    return;
  }
  if (s_state == LF_TURN_RIGHT) {
    out->left_mmps = clamp_i16((int16_t)(LF_TURN_SPEED_MMPS - LF_TURN_BIAS_MMPS), LF_MIN_SPEED_MMPS, LF_MAX_SPEED_MMPS);
    out->right_mmps = clamp_i16((int16_t)(LF_TURN_SPEED_MMPS + LF_TURN_BIAS_MMPS), LF_MIN_SPEED_MMPS, LF_MAX_SPEED_MMPS);
    s_last_dir = 1;
    out->valid = 1U;
    return;
  }

  s_err_f += LF_ERR_LPF_ALPHA * (err_pol - s_err_f);
  derr = s_err_f - s_err_last;
  s_err_last = s_err_f;
  if (s_err_f > 0.05f) s_last_dir = 1;
  else if (s_err_f < -0.05f) s_last_dir = -1;

  delta = (LF_KP_MMPS_PER_ERR * s_err_f + LF_KD_MMPS_PER_ERR * derr);
  if (delta > LF_DELTA_LIMIT_MMPS) delta = LF_DELTA_LIMIT_MMPS;
  if (delta < -LF_DELTA_LIMIT_MMPS) delta = -LF_DELTA_LIMIT_MMPS;

  left = (int16_t)((float)LF_BASE_SPEED_MMPS + delta);
  right = (int16_t)((float)LF_BASE_SPEED_MMPS - delta);
  out->left_mmps = clamp_i16(left, LF_MIN_SPEED_MMPS, LF_MAX_SPEED_MMPS);
  out->right_mmps = clamp_i16(right, LF_MIN_SPEED_MMPS, LF_MAX_SPEED_MMPS);
  out->err_x10 = (int16_t)(s_err_f * 10.0f);
  out->valid = 1U;
}

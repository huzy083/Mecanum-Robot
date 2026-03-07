#ifndef __LINE_FOLLOW_H__
#define __LINE_FOLLOW_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  int16_t left_mmps;
  int16_t right_mmps;
  int16_t err_x10;
  uint8_t valid;
} LineFollowOutput_t;

void LineFollow_Init(void);
void LineFollow_SetEnable(uint8_t en);
uint8_t LineFollow_GetEnable(void);
void LineFollow_Update(uint16_t gray_raw, LineFollowOutput_t *out);

#ifdef __cplusplus
}
#endif

#endif

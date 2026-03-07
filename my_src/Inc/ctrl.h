#ifndef __CTRL_H__
#define __CTRL_H__

#include <stdint.h>
#include "usart.h"

#ifdef __cplusplus
extern "C" {
#endif

void Ctrl_Init(void);
void Ctrl_Update(void);
void Ctrl_StopNow(void);
void Ctrl_SetMotionMode(uint8_t mode);
uint8_t Ctrl_GetMotionMode(void);
void Ctrl_SetRefMmps(int16_t mmps);
int16_t Ctrl_GetRefMmps(void);
void Ctrl_PrintSnapshot(UART_HandleTypeDef *huart, const char *tag, int32_t battery_mV);

/* Runtime-tunable PI gains */
void  Ctrl_SetKp(float kp);
float Ctrl_GetKp(void);
void  Ctrl_SetKi(float ki);
float Ctrl_GetKi(void);
void  Ctrl_SetYawHoldKp(float kh);
float Ctrl_GetYawHoldKp(void);
void  Ctrl_SetYawHoldEnabled(uint8_t en);
uint8_t Ctrl_GetYawHoldEnabled(void);
float Ctrl_GetYawDeg(void);
void    Ctrl_SetStationaryHold(uint8_t en);
uint8_t Ctrl_GetStationaryHold(void);
void Ctrl_SetExternalDiffTargetMmps(int16_t left_mmps, int16_t right_mmps);
void Ctrl_SetExternalDiffTargetEnable(uint8_t en);
uint8_t Ctrl_GetExternalDiffTargetEnable(void);

/* Waveform log mode (串口调试助手格式) */
void    Ctrl_SetLogMode(uint8_t en, UART_HandleTypeDef *h);
uint8_t Ctrl_GetLogMode(void);

#ifdef __cplusplus
}
#endif

#endif /* __CTRL_H__ */

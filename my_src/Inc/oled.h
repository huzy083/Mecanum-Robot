#ifndef __OLED_H
#define __OLED_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OLED_CMD  0U
#define OLED_DATA 1U

#define OLED_HEIGHT 64U
#define OLED_WIDTH  128U

extern uint8_t OLED_GRAM[OLED_WIDTH][8];

void OLED_Init(void);
void OLED_Clear(void);
void OLED_Refresh_Gram(void);
void OLED_Refresh_Line(void);
void OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t t);
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t size, uint8_t mode);
void OLED_ShowNumber(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t size);
void OLED_ShowString(uint8_t x, uint8_t y, const uint8_t *p);
void OLED_ShowString16(uint8_t x, uint8_t y, const uint8_t *p);

#ifdef __cplusplus
}
#endif

#endif

#include "oled.h"

#include "main.h"
#include "stm32f4xx_hal.h"
#include "oledfont.h"

uint8_t OLED_GRAM[OLED_WIDTH][8];

static void OLED_DC_Write(GPIO_PinState st)
{
  HAL_GPIO_WritePin(OLED_DC_GPIO_Port, OLED_DC_Pin, st);
}

static void OLED_RST_Write(GPIO_PinState st)
{
  HAL_GPIO_WritePin(OLED_RST_GPIO_Port, OLED_RST_Pin, st);
}

static void OLED_SCL_Write(GPIO_PinState st)
{
  HAL_GPIO_WritePin(OLED_SCL_GPIO_Port, OLED_SCL_Pin, st);
}

static void OLED_SDA_Write(GPIO_PinState st)
{
  HAL_GPIO_WritePin(OLED_SDA_GPIO_Port, OLED_SDA_Pin, st);
}

static void OLED_WR_Byte(uint8_t dat, uint8_t cmd)
{
  uint8_t i;

  OLED_DC_Write((cmd != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  for (i = 0U; i < 8U; i++) {
    OLED_SCL_Write(GPIO_PIN_RESET);
    OLED_SDA_Write((dat & 0x80U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    OLED_SCL_Write(GPIO_PIN_SET);
    dat <<= 1;
  }
  OLED_DC_Write(GPIO_PIN_SET);
}

void OLED_Refresh_Gram(void)
{
  uint8_t page, col;
  for (page = 0U; page < 8U; page++) {
    OLED_WR_Byte((uint8_t)(0xB0U + page), OLED_CMD);
    OLED_WR_Byte(0x00U, OLED_CMD);
    OLED_WR_Byte(0x10U, OLED_CMD);
    for (col = 0U; col < OLED_WIDTH; col++) {
      OLED_WR_Byte(OLED_GRAM[col][page], OLED_DATA);
    }
  }
}

void OLED_Refresh_Line(void)
{
  uint8_t page, col;
  for (page = 0U; page < 2U; page++) {
    OLED_WR_Byte((uint8_t)(0xB0U + page), OLED_CMD);
    OLED_WR_Byte(0x00U, OLED_CMD);
    OLED_WR_Byte(0x10U, OLED_CMD);
    for (col = 0U; col < OLED_WIDTH; col++) {
      OLED_WR_Byte(OLED_GRAM[col][page], OLED_DATA);
    }
  }
}

void OLED_Clear(void)
{
  uint8_t page, col;
  for (page = 0U; page < 8U; page++) {
    for (col = 0U; col < OLED_WIDTH; col++) {
      OLED_GRAM[col][page] = 0x00U;
    }
  }
  OLED_Refresh_Gram();
}

void OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t t)
{
  uint8_t page, bit, mask;
  if ((x >= OLED_WIDTH) || (y >= OLED_HEIGHT)) {
    return;
  }
  page = (uint8_t)(7U - (y / 8U));
  bit = (uint8_t)(y % 8U);
  mask = (uint8_t)(1U << (7U - bit));
  if (t != 0U) {
    OLED_GRAM[x][page] |= mask;
  } else {
    OLED_GRAM[x][page] &= (uint8_t)(~mask);
  }
}

void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t size, uint8_t mode)
{
  uint8_t t, t1, y0, temp;

  y0 = y;
  if (chr < ' ' || chr > '~') {
    chr = '?';
  }
  chr = (uint8_t)(chr - ' ');

  for (t = 0U; t < size; t++) {
    if (size == 12U) {
      temp = oled_asc2_1206[chr][t];
    } else {
      temp = oled_asc2_1608[chr][t];
    }
    for (t1 = 0U; t1 < 8U; t1++) {
      if (temp & 0x80U) {
        OLED_DrawPoint(x, y, mode);
      } else {
        OLED_DrawPoint(x, y, (uint8_t)!mode);
      }
      temp <<= 1;
      y++;
      if ((uint8_t)(y - y0) == size) {
        y = y0;
        x++;
        break;
      }
    }
  }
}

static uint32_t oled_pow(uint8_t m, uint8_t n)
{
  uint32_t result = 1U;
  while (n--) {
    result *= m;
  }
  return result;
}

void OLED_ShowNumber(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t size)
{
  uint8_t t, temp;
  uint8_t enshow = 0U;
  for (t = 0U; t < len; t++) {
    temp = (uint8_t)((num / oled_pow(10U, (uint8_t)(len - t - 1U))) % 10U);
    if ((enshow == 0U) && (t < (uint8_t)(len - 1U))) {
      if (temp == 0U) {
        OLED_ShowChar((uint8_t)(x + (size / 2U) * t), y, ' ', size, 1U);
        continue;
      }
      enshow = 1U;
    }
    OLED_ShowChar((uint8_t)(x + (size / 2U) * t), y, (uint8_t)(temp + '0'), size, 1U);
  }
}

void OLED_ShowString(uint8_t x, uint8_t y, const uint8_t *p)
{
  while (*p != '\0') {
    if (x > 122U) {
      x = 0U;
      y = (uint8_t)(y + 16U);
    }
    if (y > 58U) {
      y = 0U;
      x = 0U;
      OLED_Clear();
    }
    OLED_ShowChar(x, y, *p, 12U, 1U);
    x = (uint8_t)(x + 8U);
    p++;
  }
}

void OLED_ShowString16(uint8_t x, uint8_t y, const uint8_t *p)
{
  while (*p != '\0') {
    if (x > 122U) {
      x = 0U;
      y = (uint8_t)(y + 16U);
    }
    if (y > 58U) {
      y = 0U;
      x = 0U;
      OLED_Clear();
    }
    OLED_ShowChar(x, y, *p, 16U, 1U);
    x = (uint8_t)(x + 8U);
    p++;
  }
}

void OLED_Init(void)
{
  OLED_RST_Write(GPIO_PIN_RESET);
  HAL_Delay(100U);
  OLED_RST_Write(GPIO_PIN_SET);

  OLED_WR_Byte(0xAEU, OLED_CMD);
  OLED_WR_Byte(0xD5U, OLED_CMD);
  OLED_WR_Byte(0x80U, OLED_CMD);
  OLED_WR_Byte(0xA8U, OLED_CMD);
  OLED_WR_Byte(0x3FU, OLED_CMD);
  OLED_WR_Byte(0xD3U, OLED_CMD);
  OLED_WR_Byte(0x00U, OLED_CMD);
  OLED_WR_Byte(0x40U, OLED_CMD);
  OLED_WR_Byte(0x8DU, OLED_CMD);
  OLED_WR_Byte(0x14U, OLED_CMD);
  OLED_WR_Byte(0x20U, OLED_CMD);
  OLED_WR_Byte(0x02U, OLED_CMD);
  OLED_WR_Byte(0xA1U, OLED_CMD);
  OLED_WR_Byte(0xC0U, OLED_CMD);
  OLED_WR_Byte(0xDAU, OLED_CMD);
  OLED_WR_Byte(0x12U, OLED_CMD);
  OLED_WR_Byte(0x81U, OLED_CMD);
  OLED_WR_Byte(0xEFU, OLED_CMD);
  OLED_WR_Byte(0xD9U, OLED_CMD);
  OLED_WR_Byte(0xF1U, OLED_CMD);
  OLED_WR_Byte(0xDBU, OLED_CMD);
  OLED_WR_Byte(0x30U, OLED_CMD);
  OLED_WR_Byte(0xA4U, OLED_CMD);
  OLED_WR_Byte(0xA6U, OLED_CMD);
  OLED_WR_Byte(0xAFU, OLED_CMD);

  OLED_Clear();
}

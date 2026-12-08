/**
  ******************************************************************************
  * @file    bsp/bsp_oled_font.h
  * @brief   OLED 8x16 ASCII 字模表声明（数据在 bsp_oled_font.c）
  ******************************************************************************
  */

#ifndef __BSP_OLED_FONT_H
#define __BSP_OLED_FONT_H

#include <stdint.h>

#define OLED_FONT_WIDTH         8U      /* 字符宽(像素)  */
#define OLED_FONT_HEIGHT        16U     /* 字符高(像素)  */
#define OLED_FONT_FIRST_CHAR    0x20U   /* 第一个字符: 空格 */
#define OLED_FONT_LAST_CHAR     0x7EU   /* 最后一个字符: '~' */
#define OLED_FONT_COUNT         95U     /* 0x20~0x7E 共 95 个 */

/* OLED_F8x16[字符 - 0x20][16]: 前 8 字节上半部分，后 8 字节下半部分 */
extern const uint8_t OLED_F8x16[OLED_FONT_COUNT][16];

#endif /* __BSP_OLED_FONT_H */

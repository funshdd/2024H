/**
  ******************************************************************************
  * @file    User/oled.h
  * @brief   SSD1306 OLED（128x64，软件 I2C）—— 电压检测器用
  *
  *          默认接 PB6 = SCL、PB7 = SDA（模块自带 4.7k/10k 上拉即可）；
  *          改线只改下面四个宏。
  *
  *          字模复用主工程 source/bsp/bsp_oled_font.c（8x16 ASCII），
  *          文字区每行 16 个字符、共 4 行（页 0~7）；
  *          另有 oled_bar() 可以在任意页画一根实心横条（本工程拿来画电压条）。
  ******************************************************************************
  */

#ifndef __OLED_H
#define __OLED_H

#include "stm32f10x.h"

/*--------------------------- 接线 ---------------------------*/
#define OLED_SCL_PORT       GPIOB
#define OLED_SCL_PIN        GPIO_Pin_6

#define OLED_SDA_PORT       GPIOB
#define OLED_SDA_PIN        GPIO_Pin_7

/*--------------------------- 参数 ---------------------------*/
/** @brief I2C 从机地址（0x3C 左移一位；模块背面标 0x3C 或 0x78 都是这个） */
#define OLED_I2C_ADDR       0x78U

/** @brief 每行字符数（8x16 字体，128/8 = 16） */
#define OLED_COLS           16U

/** @brief 文字总行数（占页 0~7） */
#define OLED_ROWS           4U

/** @brief 显存页数 */
#define OLED_PAGES          8U

/** @brief 初始化（含清屏） */
void oled_init(void);

/** @brief 清屏 */
void oled_clear(void);

/**
  * @brief  在第 Line 行显示一串 ASCII（不足 16 字符用空格补满，不留残影）
  * @param  Line 0~3
  */
void oled_show(uint8_t Line, const char *Str);

/**
  * @brief  画一根实心横条（占 2 个 page = 16 像素高）
  * @param  PageTop 起始页 0~6（本工程用 6，占页 6 和 7）
  * @param  Percent 0~100，按屏幕宽度比例填充
  */
void oled_bar(uint8_t PageTop, uint8_t Percent);

#endif /* __OLED_H */

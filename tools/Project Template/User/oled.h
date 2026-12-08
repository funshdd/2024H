/**
  ******************************************************************************
  * @file    User/oled.h
  * @brief   SSD1306 OLED（128x64，软件 I2C）—— BMI088 测试工程用
  *
  *          默认接 PB6 = SCL、PB7 = SDA（模块自带 4.7k/10k 上拉即可）；
  *          改线只改下面四个宏。
  *
  *          字模复用主工程 source/bsp/bsp_oled_font.c（8x16 ASCII），
  *          一行 16 个字符，共 4 行。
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

/** @brief 总行数（64/16 = 4） */
#define OLED_ROWS           4U

/**
  * @brief  初始化（含清屏）
  */
void oled_init(void);

/** @brief 清屏 */
void oled_clear(void);

/**
  * @brief  在第 Line 行显示一串 ASCII（不足 16 字符用空格补满，不会留残影）
  * @param  Line 0~3
  */
void oled_show(uint8_t Line, const char *Str);

#endif /* __OLED_H */

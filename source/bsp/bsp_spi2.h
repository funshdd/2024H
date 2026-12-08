/**
  ******************************************************************************
  * @file    bsp/bsp_spi2.h
  * @brief   SPI2 共用底层（BMI088 与 NRF24L01 挂同一条总线，各自独立 CS）
  *
  *          引脚（docs/pinout.txt）：
  *              PC2  SPI2_MISO
  *              PC3  SPI2_MOSI
  *              PB10 SPI2_SCK
  *
  *          ★ 两个器件现在都用模式 0（CPOL=0, CPHA=0，SCK 空闲低）：
  *              NRF24L01 : 模式 0（本来就只能是 0）
  *              BMI088   : 模式 0（本板实测；模式 3 两颗芯片都不应答，ID 读回 FE/FE）
  *            也就是说总线上不再需要切模式。SPI2_SetMode() 仍保留（缓存 + 零开销），
  *            以后接第三个器件时能用上。
  *
  *          SPI2 挂在 APB1（42MHz）：
  *              Prescaler_2  -> 21    MHz   （超 BMI088 的 10MHz，别用）
  *              Prescaler_4  -> 10.5  MHz   （也超了，别用）
  *              Prescaler_8  -> 5.25  MHz   ← 默认（实测稳定）
  *              Prescaler_16 -> 2.625 MHz
  *              Prescaler_32 -> 1.3   MHz
  *              Prescaler_64 -> 656   kHz   （想更保守就用这个）
  *              Prescaler_128-> 328   kHz
  *              Prescaler_256-> 164   kHz
  ******************************************************************************
  */

#ifndef __BSP_SPI2_H
#define __BSP_SPI2_H

#include "stm32f4xx.h"

/* SPI 模式（只支持这两个，够用了） */
#define BSP_SPI2_MODE_0         0U      /* CPOL=0 CPHA=0  NRF24L01 + BMI088 */
#define BSP_SPI2_MODE_3         3U      /* CPOL=1 CPHA=1  （本板 BMI088 不能用） */

/**
  * @brief  硬件 SPI2 的波特率分频（只影响 NRF24L01）
  * @note   ★ BMI088 现在走**软件 SPI（bit-bang，约 500kHz）**，不再用这个分频 ——
  *         这颗模块的陀螺 SDO 在硬件 SPI 的字节间隙里余量不够，突发读会错位，
  *         和官方驱动一致改成软件 SPI 后就稳了（见 bsp_bmi088.c 顶部的说明）。
  *
  *         NRF24L01 本身能跑到 10MHz，5.25MHz 完全没问题，所以保持 _8。
  */
#define BSP_SPI2_DEFAULT_PRESCALER  SPI_BaudRatePrescaler_8

/**
  * @brief  初始化 SPI2（主机、8 位、MSB 先出、软件 NSS）
  * @param  Prescaler SPI_BaudRatePrescaler_x
  * @note   只初始化 SCK/MOSI/MISO 三个引脚，CS 由各器件驱动自己管
  */
void    SPI2_Init(uint16_t Prescaler);

/**
  * @brief  把总线三根线挂到 SPI2 复用（1）或切成普通 GPIO（0）
  * @note   BMI088 走软件 bit-bang（用 GPIO），NRF24L01 走硬件 SPI2（用复用）。
  *         两者共用 PC2/PC3/PB10，所以用之前先挂上自己需要的模式；
  *         硬件 SPI 的底层函数（SwapByte / SetMode / ForceMode）会自动切回复用。
  */
void    SPI2_AttachBus(uint8_t ToSpi);

/** @brief 当前是否挂在 SPI2 复用上（1 = 硬件 SPI 可用） */
uint8_t SPI2_BusOnSpi(void);

/**
  * @brief  切换 SPI 模式（0 或 3），必要时重写 CR1
  * @note   同一个模式重复调用是零开销的
  */
void    SPI2_SetMode(uint8_t Mode);

/**
  * @brief  强制按指定模式重配（绕过缓存，排障用）
  */
void    SPI2_ForceMode(uint8_t Mode);

/**
  * @brief  等最后一个 bit 移完（BSY=0），拉 CS 之前必须调用
  */
void    SPI2_WaitIdle(void);


/**
  * @brief  全双工交换一个字节（阻塞）
  */
uint8_t SPI2_SwapByte(uint8_t TxByte);

/**
  * @brief  连续写（忽略读回的数据）
  */
void    SPI2_WriteBytes(const uint8_t *Buf, uint16_t Len);

/**
  * @brief  连续读（发送 Dummy）
  * @param  Dummy 读的时候发的填充字节（NRF24L01 用 0x00，BMI088 也用 0x00）
  */
void    SPI2_ReadBytes(uint8_t *Buf, uint16_t Len, uint8_t Dummy);

#endif /* __BSP_SPI2_H */

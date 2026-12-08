/**
  ******************************************************************************
  * @file    bsp/bsp_bm16.h
  * @brief   BM16 无线/蓝牙串口模块驱动（USART2 + 电源控制 + 状态输入）
  *
  *          硬件（docs/pinout.txt）：
  *              PD2   PWRC   模块电源开关（输出）
  *              PC12  STAT   模块状态（输入）
  *              PA2   TX     -> 模块 RX
  *              PA3   RX     <- 模块 TX
  *
  *          协议：行文本（每行以 \r\n 结尾）。发一条命令 / 收一条回复都是"一行"，
  *                所以底层直接复用 bsp_uart2 的 UART2_ReadLine()。
  *
  *          ★ 电平约定做成了宏，模块极性不一样时只改这两行：
  *                BM16_PWRC_ON_LEVEL      PWRC 输出什么电平算"上电"
  *                BM16_STAT_READY_LEVEL   STAT 读到什么电平算"就绪"
  *            不确定的话先用万用表量一下插了模块时 STAT 的静态电平。
  ******************************************************************************
  */

#ifndef __BSP_BM16_H
#define __BSP_BM16_H

#include "stm32f4xx.h"

/** @brief PWRC 输出高 = 上电（多数模块是高有效；若是低有效改成 0） */
#define BM16_PWRC_ON_LEVEL      1U

/** @brief STAT 读到高 = 就绪（模块没插时靠下拉读 0） */
#define BM16_STAT_READY_LEVEL   1U

/** @brief 默认波特率（这类模块常见 9600） */
#define BM16_DEFAULT_BAUD       9600U

/** @brief 上电后等待就绪的默认超时(ms) */
#define BM16_READY_TIMEOUT_MS   300U

/** @brief 一行最大长度 */
#define BM16_LINE_MAX           80U

/* 返回值 */
#define BM16_OK                 0U
#define BM16_ERR_NOT_READY      1U      /* 上电后 STAT 一直没到就绪电平 */

/**
  * @brief  初始化：配置 PWRC/STAT 引脚、给模块上电、初始化 USART2
  * @param  BaudRate 填 0 用 BM16_DEFAULT_BAUD
  * @retval BM16_OK / BM16_ERR_NOT_READY
  * @note   没插模块也能过（只是返回 NOT_READY），不会卡住
  */
uint8_t BM16_Init(uint32_t BaudRate);

/** @brief 给模块上电（PWRC 置有效电平） */
void    BM16_PowerOn(void);

/** @brief 给模块断电 */
void    BM16_PowerOff(void);

/** @brief 模块是否就绪（读 STAT 引脚） */
uint8_t BM16_IsReady(void);

/**
  * @brief  STAT 引脚的原始电平（0/1，不做极性翻译）
  * @note   用来判断这个脚到底接的是什么：
  *           插着模块还一直 0   -> 脚没接 / 或模块的 STAT 是低有效
  *           跟着 LED 一起闪    -> 这脚接的是 LED 信号，不能当"就绪"用
  */
uint8_t BM16_ReadStatLevel(void);

/**
  * @brief  我们当前是否正在给模块上电（看 PWRC 的输出寄存器，不是猜的）
  * @note   LED 在闪就说明模块真的通电了，但 STAT 可能读不到 ——
  *         所以"能不能发数据"只看这个，"就绪"只看 STAT，两者分开。
  */
uint8_t BM16_IsPowered(void);

/**
  * @brief  等模块就绪
  * @param  TimeoutMs 超时毫秒
  * @retval 1 = 就绪；0 = 超时
  */
uint8_t BM16_WaitReady(uint32_t TimeoutMs);

/**
  * @brief  发一行（自动补 "\r\n"）
  * @retval 实际发出的字节数（含 \r\n）
  */
uint16_t BM16_SendLine(const char *Str);

/** @brief 发原始数据（自己保证格式） */
void     BM16_SendRaw(const uint8_t *Buf, uint16_t Len);

/**
  * @brief  把一整帧原样发出去（自己带结尾，不会自动加 "\r\n"）
  * @retval 1 = 已经排进发送缓冲；0 = 缓冲不够，整帧丢弃
  * @note   给 FireWater 这类"必须整帧完整"的格式用：
  *         宁可丢一帧，也不要发出去半帧让上位机解析出乱值。
  */
uint8_t  BM16_SendFrame(const char *Str, uint16_t Len);

/**
  * @brief  收一行（阻塞式，带超时）
  * @param  Buf 输出缓冲   MaxLen 含结尾 0 的最大长度   TimeoutMs 超时
  * @retval 这一行的字符数；0 = 超时没收到完整一行
  */
uint16_t BM16_ReadLine(char *Buf, uint16_t MaxLen, uint32_t TimeoutMs);

/** @brief 清空接收缓冲 */
void     BM16_Flush(void);

#endif /* __BSP_BM16_H */

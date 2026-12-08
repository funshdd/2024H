/**
  ******************************************************************************
  * @file    bsp/bsp_uart2.h
  * @brief   USART2 驱动（PA2 TX / PA3 RX），中断接收 + 环形缓冲
  *
  *          - 接收走中断，进环形缓冲（256 字节），主循环慢慢取，不丢字节；
  *          - 发送也走中断环形缓冲（256 字节）：SendArray() 只是把数据塞进缓冲
  *            就立刻返回，不会阻塞。这一点对蓝牙很关键 —— 9600 波特下发一行 40
  *            字符若阻塞等待要卡 40ms，菜单会顿、按键会丢；
  *          - 带 printf 风格的 UART2_Printf()，调试很方便。
  *
  *          用途：BM16 蓝牙模块、上位机日志输出。
  ******************************************************************************
  */

#ifndef __BSP_UART2_H
#define __BSP_UART2_H

#include "stm32f4xx.h"

/** @brief 接收环形缓冲大小（必须是 2 的幂） */
#define UART2_RX_BUF_SIZE       256U

/** @brief 发送环形缓冲大小（必须是 2 的幂） */
#define UART2_TX_BUF_SIZE       256U

/** @brief 默认波特率 */
#define UART2_DEFAULT_BAUD      115200U

/**
  * @brief  初始化 USART2（8N1，无流控，开接收中断）
  * @param  BaudRate 波特率，填 0 用默认 115200
  */
void     UART2_Init(uint32_t BaudRate);

/** @brief 运行中改波特率 */
void     UART2_SetBaud(uint32_t BaudRate);

/** @brief 发一个字节（非阻塞，进发送缓冲） */
void     UART2_SendByte(uint8_t Byte);

/** @brief 发一段数据（非阻塞，缓冲满时丢弃放不下的部分） */
void     UART2_SendArray(const uint8_t *Buf, uint16_t Len);

/** @brief 发字符串（非阻塞） */
void     UART2_SendString(const char *Str);

/** @brief printf 风格输出（内部用 vsnprintf，最多 128 字节一次） */
void     UART2_Printf(const char *Fmt, ...);

/**
  * @brief  发送缓冲还剩多少空位
  * @note   "整帧"发送（比如 FireWater 的一行）之前先查这个，
  *         不够就整帧丢掉，否则会发出去半帧、上位机解析出乱值。
  */
uint16_t UART2_TxFree(void);

/** @brief 接收缓冲里还有多少字节 */
uint16_t UART2_Available(void);

/**
  * @brief  取一个字节
  * @retval 1 = 取到了（*Byte 有效）；0 = 缓冲空
  */
uint8_t  UART2_ReadByte(uint8_t *Byte);

/**
  * @brief  取一行（以 '\n' 结尾，自动去掉行尾的 '\r' 和 '\n'）
  * @param  Buf 输出缓冲   MaxLen 含结尾 0 的最大长度
  * @retval 这一行的字符数；0 = 还没有完整的一行（数据会留在缓冲里）
  */
uint16_t UART2_ReadLine(char *Buf, uint16_t MaxLen);

/** @brief 清空接收缓冲 */
void     UART2_FlushRx(void);

/**
  * @brief  接收中断服务函数
  * @note   在 stm32f4xx_it.c 的 USART2_IRQHandler() 里调用
  */
void     UART2_IrqHandler(void);

#endif /* __BSP_UART2_H */

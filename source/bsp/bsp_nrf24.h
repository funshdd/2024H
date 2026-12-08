/**
  ******************************************************************************
  * @file    bsp/bsp_nrf24.h
  * @brief   NRF24L01 2.4G 收发模块（SPI2 + CE/CSN）
  *
  *          硬件（docs/pinout.txt）：
  *              PC11 CE
  *              PB2  CSN
  *              PA15 IRQ  —— 与蜂鸣器冲突，本驱动**不用中断引脚**，
  *                           改为轮询 STATUS 寄存器的 RX_DR 位。
  *              + SPI2（PC2/PC3/PB10，与 BMI088 共用总线）
  *
  *          ★ 与 BMI088 共总线的注意点
  *               - SPI 模式 0（CPOL=0, CPHA=0），每次事务前 SPI2_SetMode(0)；
  *               - 两个器件的 CS 必须互斥：一次只能选中一个，
  *                 而且 CS 拉高到下一个拉低之间要留一点空隙（本驱动每次事务后 2µs）。
  *
  *          ★ 供电
  *               NRF24L01 发射瞬间电流可达 100mA 以上，3.3V 供电必须加
  *               10µF + 0.1µF 去耦，否则会出现"能读到寄存器但发不出数据"。
  ******************************************************************************
  */

#ifndef __BSP_NRF24_H
#define __BSP_NRF24_H

#include "stm32f4xx.h"

/*==============================================================================
 * 命令字
 *============================================================================*/
#define NRF24_CMD_R_REGISTER        0x00U   /* | 寄存器地址（低 5 位） */
#define NRF24_CMD_W_REGISTER        0x20U
#define NRF24_CMD_R_RX_PAYLOAD      0x61U
#define NRF24_CMD_W_TX_PAYLOAD      0xA0U
#define NRF24_CMD_FLUSH_TX          0xE1U
#define NRF24_CMD_FLUSH_RX          0xE2U
#define NRF24_CMD_REUSE_TX_PL       0xE3U
#define NRF24_CMD_NOP               0xFFU

/*==============================================================================
 * 寄存器地址
 *============================================================================*/
#define NRF24_REG_CONFIG            0x00U
#define NRF24_REG_EN_AA             0x01U
#define NRF24_REG_EN_RXADDR         0x02U
#define NRF24_REG_SETUP_AW          0x03U
#define NRF24_REG_SETUP_RETR        0x04U
#define NRF24_REG_RF_CH             0x05U
#define NRF24_REG_RF_SETUP          0x06U
#define NRF24_REG_STATUS            0x07U
#define NRF24_REG_OBSERVE_TX        0x08U
#define NRF24_REG_RPD               0x09U
#define NRF24_REG_RX_ADDR_P0        0x0AU
#define NRF24_REG_RX_ADDR_P1        0x0BU
#define NRF24_REG_TX_ADDR           0x10U
#define NRF24_REG_RX_PW_P0          0x11U
#define NRF24_REG_FIFO_STATUS       0x17U

/* STATUS 寄存器位 */
#define NRF24_STATUS_RX_DR          0x40U
#define NRF24_STATUS_TX_DS          0x20U
#define NRF24_STATUS_MAX_RT         0x10U

/* CONFIG 寄存器位 */
#define NRF24_CONFIG_MASK_RX_DR     0x40U
#define NRF24_CONFIG_MASK_TX_DS     0x20U
#define NRF24_CONFIG_MASK_MAX_RT    0x10U
#define NRF24_CONFIG_EN_CRC         0x08U
#define NRF24_CONFIG_CRCO           0x04U
#define NRF24_CONFIG_PWR_UP         0x02U
#define NRF24_CONFIG_PRIM_RX        0x01U

/* 参数 */
#define NRF24_DEFAULT_CHANNEL       40U     /* 2400 + 40 = 2440 MHz */
#define NRF24_DEFAULT_PAYLOAD       8U      /* 每包字节数（1~32） */
#define NRF24_MAX_PAYLOAD           32U
#define NRF24_ADDR_WIDTH            5U

/*==============================================================================
 * 接口
 *============================================================================*/

/**
  * @brief  初始化并把芯片置于接收模式
  * @retval 1 = 芯片应答正常；0 = 没检测到模块（接线/供电问题）
  * @note   用"写 CONFIG 再读回来比对"来探测芯片是否存在
  */
uint8_t NRF24_Init(void);

/** @brief 芯片是否在线（最近一次探测结果） */
uint8_t NRF24_IsPresent(void);

/** @brief 切到接收模式（CE 拉高） */
void    NRF24_StartRx(void);

/** @brief 停止接收（CE 拉低） */
void    NRF24_StopRx(void);

/** @brief 设置射频通道（0~125，对应 2400~2525MHz） */
void    NRF24_SetChannel(uint8_t Channel);

/** @brief 设置收发地址（5 字节），同时写入 TX_ADDR 与 RX_ADDR_P0 */
void    NRF24_SetAddress(const uint8_t *Addr5);

/** @brief 设置每包字节数（1~32） */
void    NRF24_SetPayloadSize(uint8_t Size);

/**
  * @brief  发送一包
  * @param  Data 数据   Len 字节数（<= 设置的 payload 大小）
  * @retval 1 = 已发出（结果稍后由 NRF24_TxResult() 查询）
  */
uint8_t NRF24_Send(const uint8_t *Data, uint8_t Len);

/**
  * @brief  查询发送结果
  * @retval 0 = 还在发，1 = 成功（TX_DS），2 = 失败（MAX_RT 重传超限）
  */
uint8_t NRF24_TxResult(void);

/** @brief 是否有待读数据（RX_DR） */
uint8_t NRF24_DataReady(void);

/**
  * @brief  读一包
  * @param  Data 输出缓冲   Len 最多读多少字节
  * @retval 实际读到的字节数；0 表示没数据
  */
uint8_t NRF24_Read(uint8_t *Data, uint8_t Len);

/** @brief 读寄存器（调试用） */
uint8_t NRF24_ReadReg(uint8_t Reg);

/** @brief 写寄存器（调试用） */
void    NRF24_WriteReg(uint8_t Reg, uint8_t Value);

/** @brief 读 STATUS，并清掉 RX_DR/TX_DS/MAX_RT */
uint8_t NRF24_ReadStatus(void);

/** @brief 清空收发 FIFO 和状态标志 */
void    NRF24_FlushAll(void);

#endif /* __BSP_NRF24_H */

/**
  ******************************************************************************
  * @file    bsp/bsp_clock.h
  * @brief   系统时钟、微秒/毫秒延时、1ms 系统节拍
  *
  *          本板 HSE 为 8MHz 无源晶振（BOM: X1 XC53G2-8.000），
  *          F401 最高主频 84MHz，配置为:
  *              SYSCLK = 84MHz   (PLL: 8MHz/8 * 336 / 4)
  *              AHB    = 84MHz
  *              APB1   = 42MHz   (上限 42MHz)
  *              APB2   = 84MHz   (上限 84MHz)
  *              定时器时钟: APB1 定时器 = 84MHz, APB2 定时器 = 84MHz
  *
  * @note    工程模板里 system_stm32f4xx.c 的 PLL 参数是按 25MHz 晶振写的
  *          (PLL_M=25, PLL_P=2)，在本板上跑不出 84MHz。所以这里不用模板的
  *          SystemInit 结果，直接重新配置 RCC 并覆盖 SystemCoreClock。
  ******************************************************************************
  */

#ifndef __BSP_CLOCK_H
#define __BSP_CLOCK_H

#include "stm32f4xx.h"

/* 板载晶振频率（与 BOM 一致） */
#define BSP_HSE_VALUE           8000000U
/* 目标主频（F401 上限） */
#define BSP_SYSCLK_VALUE        84000000U

/**
  * @brief  配置 84MHz 系统时钟（HSE 起振失败时自动退回 HSI 16MHz 源）
  * @note   必须在 main 一开始调用，之后再初始化任何外设
  */
void     BSP_Clock_Init(void);

/** @brief 返回当前 SYSCLK 频率(Hz)，供 TIM/串口波特率等计算使用 */
uint32_t BSP_Clock_GetSysClk(void);

/** @brief 初始化 DWT 周期计数器（给 BSP_Delay_Us 用），BSP_Clock_Init 之后调用 */
void     BSP_Delay_Init(void);

/** @brief 微秒级忙等延时（DWT，精度 ±1 个内核周期） */
void     BSP_Delay_Us(uint32_t us);

/** @brief 毫秒级忙等延时（不依赖 SysTick，初始化阶段也能用） */
void     BSP_Delay_Ms(uint32_t ms);

/** @brief 启动 1ms SysTick 节拍（中断服务函数在 stm32f4xx_it.c 里调用 BSP_Tick_Inc） */
void     BSP_Tick_Init(void);

/** @brief 读取开机以来的毫秒数（32 位回绕，约 49.7 天） */
uint32_t BSP_Tick_Get(void);

/** @brief SysTick 中断里调用，节拍 +1 */
void     BSP_Tick_Inc(void);

#endif /* __BSP_CLOCK_H */

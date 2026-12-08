/**
  ******************************************************************************
  * @file    bsp/bsp_debug.h
  * @brief   调试口配置：**只保留 SWD，不要 JTAG**
  *
  *          本板调试口（docs/pinout.txt）：
  *              PA13 SWDIO
  *              PA14 SWCLK
  *
  *          JTAG 的 5 个脚里，本板只用 SWD 两个，其余三个全部释放：
  *
  *              脚         JTAG 功能    本工程用途
  *              PA13       JTMS/SWDIO   SWD —— 保留
  *              PA14       JTCK/SWCLK   SWD —— 保留
  *              PA15       JTDI         蜂鸣器 TIM2_CH1（默认高阻输入）
  *              PB3        JTDO         普通输入 + 下拉（未使用）
  *              PB4        NJTRST       普通输入 + 下拉（未使用）
  *
  *          ⚠ 关键点：**STM32F4 没有 F1 的 AFIO->MAPR.SWJ_CFG**，标准库里也没有
  *          GPIO_PinRemapConfig。F4 上"关掉 JTAG"不是改某个开关位，而是把这些脚
  *          从 AF0(JTAG) 改成普通 IO 或别的复用功能；脚一离开 AF0，JTAG 那一路
  *          就接不上了。
  *
  *          F1 上的等价写法（移植时参考）：
  *              RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
  *              GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
  *
  *          ⚠ 另外一个坑：PA15 是 JTDI，本工程给了蜂鸣器，所以**调试器也必须选
  *          SWD 模式**（Keil: Options for Target → Debug → Settings → Port = SW，
  *          Connect = under Reset）。
  ******************************************************************************
  */

#ifndef __BSP_DEBUG_H
#define __BSP_DEBUG_H

#include "stm32f4xx.h"

/*==============================================================================
 * 编译开关
 *============================================================================*/
/**
  * @brief  是否显式把 PA13/PA14 配成 SWD（AF0 + 上拉/下拉）
  *         1 = 配（默认）：写法与复位默认值完全一致，等于"钉住"SWD，防止别处改坏
  *         0 = 不配：完全相信复位默认值（更保守；怀疑调试口被扰动时改 0）
  */
#ifndef BSP_DEBUG_CONFIG_SWD_PINS
#define BSP_DEBUG_CONFIG_SWD_PINS   1
#endif

/*==============================================================================
 * 接口
 *============================================================================*/

/**
  * @brief  把 PA13/PA14 钉成 SWD 复用功能（AF0）
  * @note   取值与复位默认值一致：
  *             PA13 SWDIO = AF0 + 上拉
  *             PA14 SWCLK = AF0 + 下拉
  *             速度用 Low（也是复位默认），不加大边沿速度，避免长线振铃。
  *         由 BSP_Debug_Init() 自动调用（受 BSP_DEBUG_CONFIG_SWD_PINS 控制）。
  */
void    BSP_Debug_ConfigSwdPins(void);

/**
  * @brief  释放 JTAG 引脚（PB3/PB4；PA15 归蜂鸣器驱动）
  * @note   之后 JTAG 不可用，只剩 SWD。
  */
void    BSP_Debug_ReleaseJtag(void);

/**
  * @brief  调试口总初始化：钉住 SWD + 释放 JTAG + 打开调试冻结
  * @note   放在 main 最前面；不依赖系统时钟
  */
void    BSP_Debug_Init(void);

/**
  * @brief  自检：JTAG 是否已经彻底释放（只剩 SWD）
  * @retval 1 = PA15/PB3/PB4 都不是 AF0(JTAG)，JTAG 已关
  *         0 = 还有脚挂着 JTAG
  * @note   判据：MODER 不是"复用" -> 肯定不是 JTAG；
  *         MODER 是复用但 AFR != 0 -> 是别的复用功能（如 TIM2），也不是 JTAG。
  */
uint8_t BSP_Debug_JtagReleased(void);

/**
  * @brief  当前是否有调试器连着（DHCSR.C_DEBUGEN）
  * @retval 1 = 调试器已连接，0 = 没接
  */
uint8_t BSP_Debug_IsAttached(void);

/**
  * @brief  当前内核是否处于暂停状态（DHCSR.C_HALT）
  */
uint8_t BSP_Debug_IsHalted(void);

#endif /* __BSP_DEBUG_H */

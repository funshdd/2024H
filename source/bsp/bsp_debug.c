/**
  ******************************************************************************
  * @file    bsp/bsp_debug.c
  * @brief   调试口配置实现：只保留 SWD，释放 JTAG
  ******************************************************************************
  */

#include "bsp_debug.h"
#include "bsp_pinout.h"

/**
  * @brief  内核暂停时需要一起冻结的外设（都挂在 DBGMCU_APB1FZ 上）
  */
static const uint32_t s_dbg_freeze_list[] =
{
    DBGMCU_TIM2_STOP,       /* 蜂鸣器 PWM */
    DBGMCU_TIM3_STOP,       /* 编码器 B   */
    DBGMCU_TIM4_STOP,       /* 编码器 A   */
    DBGMCU_TIM5_STOP,       /* 电机 PWM   */
    DBGMCU_WWDG_STOP,
    DBGMCU_IWDG_STOP
};

/*==============================================================================
 * 内部工具
 *============================================================================*/

/**
  * @brief  判断某个脚当前是否还挂在 JTAG 上（AF0）
  * @param  Port GPIO 端口
  * @param  Pos  0~15
  * @retval 1 = 是 AF0(即 JTAG)，0 = 不是
  */
static uint8_t BspDebug_PinIsJtag(GPIO_TypeDef *Port, uint8_t Pos)
{
    uint32_t moder;
    uint32_t afr;
    uint32_t tmp;

    moder = (Port->MODER >> ((uint32_t)Pos * 2U)) & 0x03U;
    if (moder != 0x02U)
    {
        return 0U;                      /* 输入/输出/模拟：肯定不是复用的 JTAG */
    }

    tmp = (Pos < 8U) ? Port->AFR[0] : Port->AFR[1];
    afr = (tmp >> (((uint32_t)Pos & 0x07U) * 4U)) & 0x0FU;

    return (afr == 0U) ? 1U : 0U;       /* AF0 = SWJ(JTAG)；其它 AF 是外设 */
}

/*==============================================================================
 * 对外接口
 *============================================================================*/

/**
  * @brief  把 PA13/PA14 钉成 SWD 复用功能（AF0）
  */
void BSP_Debug_ConfigSwdPins(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB1PeriphClockCmd(SWD_GPIO_CLK, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Low_Speed;   /* 与复位默认一致，不加大边沿速度 */

    /* PA13 SWDIO：AF0 + 上拉 */
    gpio.GPIO_Pin  = SWD_SWDIO_PIN;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(SWD_SWDIO_PORT, &gpio);
    GPIO_PinAFConfig(SWD_SWDIO_PORT, SWD_SWDIO_PIN_SRC, GPIO_AF_SWJ);

    /* PA14 SWCLK：AF0 + 下拉 */
    gpio.GPIO_Pin  = SWD_SWCLK_PIN;
    gpio.GPIO_PuPd = GPIO_PuPd_DOWN;
    GPIO_Init(SWD_SWCLK_PORT, &gpio);
    GPIO_PinAFConfig(SWD_SWCLK_PORT, SWD_SWCLK_PIN_SRC, GPIO_AF_SWJ);
}

/**
  * @brief  释放 JTAG 引脚（PB3/PB4）
  * @note   PA15(JTDI) 不在这里处理 —— 它归蜂鸣器驱动：默认高阻输入，
  *         发声时才切成 AF1/TIM2_CH1，两种情况都不是 JTAG。
  */
void BSP_Debug_ReleaseJtag(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB1PeriphClockCmd(JTAG_GPIO_CLK, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode  = GPIO_Mode_IN;
    gpio.GPIO_OType = GPIO_OType_PP;    /* 输入模式下无效 */
    gpio.GPIO_PuPd  = GPIO_PuPd_DOWN;   /* 下拉，避免悬空 */
    gpio.GPIO_Speed = GPIO_Low_Speed;

    gpio.GPIO_Pin = JTAG_JTDO_PIN;      /* PB3  JTDO   -> 普通输入 */
    GPIO_Init(JTAG_JTDO_PORT, &gpio);

    gpio.GPIO_Pin = JTAG_NJTRST_PIN;    /* PB4  NJTRST -> 普通输入 */
    GPIO_Init(JTAG_NJTRST_PORT, &gpio);
}

/**
  * @brief  调试口总初始化
  */
void BSP_Debug_Init(void)
{
    uint32_t i;

    /* 1. 钉住 SWD（PA13/PA14） */
#if (BSP_DEBUG_CONFIG_SWD_PINS != 0)
    BSP_Debug_ConfigSwdPins();
#endif

    /* 2. 释放 JTAG（PB3/PB4；PA15 由蜂鸣器驱动接管） */
    BSP_Debug_ReleaseJtag();

    /* 3. 调试冻结：内核暂停时定时器/看门狗一起停 */
    for (i = 0U; i < (sizeof(s_dbg_freeze_list) / sizeof(s_dbg_freeze_list[0])); i++)
    {
        DBGMCU_APB1PeriphConfig(s_dbg_freeze_list[i], ENABLE);
    }
}

/**
  * @brief  自检：JTAG 是否已经彻底释放
  */
uint8_t BSP_Debug_JtagReleased(void)
{
    /* PA15 归蜂鸣器：高阻输入，或 AF1(TIM2)，都不是 AF0 */
    if (BspDebug_PinIsJtag(SWD_JTDI_PORT, SWD_JTDI_POS) != 0U)
    {
        return 0U;
    }
    if (BspDebug_PinIsJtag(JTAG_JTDO_PORT, JTAG_JTDO_POS) != 0U)
    {
        return 0U;
    }
    if (BspDebug_PinIsJtag(JTAG_NJTRST_PORT, JTAG_NJTRST_POS) != 0U)
    {
        return 0U;
    }
    return 1U;
}

/**
  * @brief  是否有调试器连接
  */
uint8_t BSP_Debug_IsAttached(void)
{
    return ((CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) != 0U) ? 1U : 0U;
}

/**
  * @brief  内核是否被暂停
  */
uint8_t BSP_Debug_IsHalted(void)
{
    return ((CoreDebug->DHCSR & CoreDebug_DHCSR_C_HALT_Msk) != 0U) ? 1U : 0U;
}

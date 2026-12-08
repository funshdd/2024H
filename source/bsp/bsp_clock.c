/**
  ******************************************************************************
  * @file    bsp/bsp_clock.c
  * @brief   系统时钟 / 延时 / 系统节拍 实现
  ******************************************************************************
  */

#include "bsp_clock.h"

/*------------------------------------------------------------------------------
 * 内部变量
 *----------------------------------------------------------------------------*/
static uint32_t s_sysclk_hz      = 16000000U;   /* 当前 SYSCLK，默认 HSI */
static uint32_t s_cycles_per_us  = 16U;         /* DWT: 一个微秒的内核周期数 */
static volatile uint32_t s_tick_ms = 0U;        /* 系统节拍(ms) */

/* PLL 参数：VCO 输入固定 1MHz，VCO = 336MHz，/4 得到 84MHz */
#define BSP_PLL_N               336U
#define BSP_PLL_P               4U      /* 2/4/6/8 */
#define BSP_PLL_Q               7U      /* 336/7 = 48MHz，给 USB 用 */
#define BSP_PLL_LOCK_TIMEOUT    0x08000U

/*==============================================================================
 * 时钟
 *============================================================================*/

/**
  * @brief  配置系统时钟
  * @note   流程：复位 RCC -> 开 HSE(8MHz) -> 配 PLL(84MHz) -> 设 Flash 等待
  *         -> 切 SYSCLK 到 PLL。HSE 起振失败时用 HSI(16MHz) 作为 PLL 源，
  *         主频仍然是 84MHz，只是精度差一些；PLL 也起不来则退回 HSI 直跑 16MHz。
  */
void BSP_Clock_Init(void)
{
    uint32_t pll_m;
    uint32_t timeout;
    uint8_t  use_hse;

    /* 1. 把 RCC 恢复到复位默认值（HSI 16MHz，PLL/HSE 关闭） */
    RCC_DeInit();

    /* 2. 尝试启动 HSE */
    RCC_HSEConfig(RCC_HSE_ON);
    if (RCC_WaitForHSEStartUp() == SUCCESS)
    {
        use_hse = 1U;
        pll_m   = BSP_HSE_VALUE / 1000000U;         /* 8MHz  -> 1MHz */
    }
    else
    {
        use_hse = 0U;
        pll_m   = 16000000U / 1000000U;             /* HSI 16MHz -> 1MHz */
        RCC_HSEConfig(RCC_HSE_OFF);
    }

    /* 3. 电压调节器量程：F401 跑 84MHz 要选 Scale 2（ST 官方 F401@84MHz 例程
     *    也是这么配的；Scale 3 只到 60MHz，选错会跑飞/取指不稳）。 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_PWR, ENABLE);
    PWR_MainRegulatorModeConfig(PWR_Regulator_Voltage_Scale2);
    timeout = BSP_PLL_LOCK_TIMEOUT;
    while ((PWR_GetFlagStatus(PWR_FLAG_VOSRDY) == RESET) && (timeout > 0U))
    {
        timeout--;
    }

    /* 4. PLL 配置：(src / M) * N / P = 1MHz * 336 / 4 = 84MHz */
    RCC_PLLConfig(use_hse ? RCC_PLLSource_HSE : RCC_PLLSource_HSI,
                  pll_m, BSP_PLL_N, BSP_PLL_P, BSP_PLL_Q);

    /* 5. 总线分频：AHB 84MHz / APB1 42MHz / APB2 84MHz */
    RCC_HCLKConfig(RCC_SYSCLK_Div1);
    RCC_PCLK1Config(RCC_HCLK_Div2);
    RCC_PCLK2Config(RCC_HCLK_Div1);

    /* 6. 84MHz 需要 2 个 Flash 等待周期(2.7~3.6V, 60~90MHz)，并打开缓存 */
    FLASH_SetLatency(FLASH_Latency_2);
    FLASH_PrefetchBufferCmd(ENABLE);
    FLASH_InstructionCacheCmd(ENABLE);
    FLASH_DataCacheCmd(ENABLE);

    /* 7. 打开 PLL 并等待锁定 */
    RCC_PLLCmd(ENABLE);
    timeout = BSP_PLL_LOCK_TIMEOUT;
    while ((RCC_GetFlagStatus(RCC_FLAG_PLLRDY) == RESET) && (timeout > 0U))
    {
        timeout--;
    }

    if (timeout > 0U)
    {
        /* 8. 切换 SYSCLK 到 PLL */
        RCC_SYSCLKConfig(RCC_SYSCLKSource_PLLCLK);
        while (RCC_GetSYSCLKSource() != 0x08U)      /* 0x08 = PLL 作为系统时钟 */
        {
        }
        s_sysclk_hz = BSP_SYSCLK_VALUE;
    }
    else
    {
        /* PLL 异常：保持 HSI 16MHz 运行，避免死机 */
        RCC_PLLCmd(DISABLE);
        RCC_SYSCLKConfig(RCC_SYSCLKSource_HSI);
        while (RCC_GetSYSCLKSource() != 0x00U)
        {
        }
        FLASH_SetLatency(FLASH_Latency_0);
        s_sysclk_hz = 16000000U;
    }

    /* 8. 同步给 std_periph / CMSIS（BSP_Clock_Init 之后 SystemCoreClock 才可信）
     *    这里直接赋值而不用 SystemCoreClockUpdate()，是因为后者的计算依赖
     *    HSE_VALUE 宏，容易和实际晶振对不上。 */
    SystemCoreClock = s_sysclk_hz;

    /* 9. 顺便把实测结果记录下来供延时使用 */
    s_cycles_per_us = s_sysclk_hz / 1000000U;
    if (s_cycles_per_us == 0U)
    {
        s_cycles_per_us = 1U;
    }

    /* 10. DWT 直接在这里开好，避免"忘了调 BSP_Delay_Init"导致
     *     软件 I2C 的延时变成 0、时钟冲到几 MHz（OLED 会花屏）。
     *     BSP_Delay_Init() 仍然保留，重复调用无害。 */
    BSP_Delay_Init();
}

/**
  * @brief  读取当前 SYSCLK
  */
uint32_t BSP_Clock_GetSysClk(void)
{
    return s_sysclk_hz;
}

/*==============================================================================
 * 延时
 *============================================================================*/

/**
  * @brief  初始化 DWT 周期计数器
  */
void BSP_Delay_Init(void)
{
    /* 允许访问 DWT */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    DWT->CYCCNT = 0U;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    s_cycles_per_us = SystemCoreClock / 1000000U;
    if (s_cycles_per_us == 0U)
    {
        s_cycles_per_us = 1U;
    }
}

/**
  * @brief  微秒延时（忙等，DWT 周期计数器）
  * @param  us 延时长度，1 ~ 数万微秒
  * @note   如果忘了调用 BSP_Delay_Init()，这里会退化成粗略的空循环，
  *         不会因为 CYCCNT 恒为 0 而死等。
  */
void BSP_Delay_Us(uint32_t us)
{
    uint32_t start;
    uint32_t ticks;

    if (us == 0U)
    {
        return;
    }

    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U)
    {
        /* 忘了调 BSP_Delay_Init()：现场补一次，避免延时变成 0 */
        BSP_Delay_Init();
    }

    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U)
    {
        /* 真的用不了 DWT 时退化成空循环（精度不保证） */
        volatile uint32_t n = (us * (s_sysclk_hz / 4000000U)) + 1U;
        while (n > 0U)
        {
            n--;
        }
        return;
    }

    /* 防止 us * cycles 溢出（32 位 / 84 ≈ 51 秒） */
    if (us > (0xFFFFFFFFU / s_cycles_per_us))
    {
        us = 0xFFFFFFFFU / s_cycles_per_us;
    }

    ticks = us * s_cycles_per_us;
    start = DWT->CYCCNT;
    while ((DWT->CYCCNT - start) < ticks)
    {
    }
}

/**
  * @brief  毫秒延时（不依赖 SysTick）
  */
void BSP_Delay_Ms(uint32_t ms)
{
    while (ms > 0U)
    {
        BSP_Delay_Us(1000U);
        ms--;
    }
}

/*==============================================================================
 * 系统节拍
 *============================================================================*/

/**
  * @brief  启动 1ms SysTick
  */
void BSP_Tick_Init(void)
{
    /* SysTick_Config 内部已清 COUNTFLAG、设置重装值并开中断 */
    if (SysTick_Config(SystemCoreClock / 1000U) != 0U)
    {
        /* 重装值超出 24 位范围（主频异常）时死循环便于排查 */
        while (1)
        {
        }
    }

    /* 优先级放到最低，避免打断别的中断 */
    NVIC_SetPriority(SysTick_IRQn, 0x0FU);
}

/**
  * @brief  读取毫秒节拍
  */
uint32_t BSP_Tick_Get(void)
{
    return s_tick_ms;
}

/**
  * @brief  SysTick 中断服务里调用
  */
void BSP_Tick_Inc(void)
{
    s_tick_ms++;
}

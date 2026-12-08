/**
  ******************************************************************************
  * @file    bsp/bsp_buzz.c
  * @brief   蜂鸣器 PWM 驱动实现（TIM2_CH1 / PA15）
  *
  *          PA15 默认是 JTAG 的 JTDI，在 STM32F4 上把它配成复用功能(AF1=TIM2)
  *          即可当 TIM2_CH1 用。
  *
  *          ★ 重要设计：**按需接管 PA15**
  *
  *          本板实测：固件只要一驱动 PA15，SWD 下载/调试就可能失败
  *          （PA15 与 PA14(SWCLK) 相邻，而且 PA15 本身就是 JTDI）。
  *          所以这里不在 Buzzer_Init() 里立刻接管这个脚，而是：
  *
  *              Buzzer_Init()   -> PA15 = 输入 + 下拉（高阻、静音、完全不驱动）
  *              第一次发声时     -> 才把 PA15 交给 TIM2，之后一直保持
  *
  *          这样"上电 → 第一次响"之间调试口是干净的：下载、单步都不受影响。
  *          代价是只要响过一次，SWD 可能就断了 —— 需要单步调试"会响的那段代码"时，
  *          把 bsp_buzz.h 里的 BSP_BUZZER_ENABLE 设 0。
  ******************************************************************************
  */

#include "bsp_buzz.h"
#include "bsp_pinout.h"
#include "bsp_clock.h"

#define BUZZ_FREQ_MIN_HZ        20U
#define BUZZ_FREQ_MAX_HZ        20000U

/*------------------------------------------------------------------------------
 * 内部状态
 *----------------------------------------------------------------------------*/
static uint32_t s_tim_clk;      /* TIM2 计数时钟(Hz) */
static uint32_t s_freq_hz;      /* 当前音调        */
static uint8_t  s_duty_pct;     /* 当前占空比(0~100) */
static uint8_t  s_is_on;        /* 1 = 正在发声    */

static uint8_t  s_beep_active;  /* 1 = Beep 计时中 */
static uint32_t s_beep_start;   /* Beep 开始时刻(ms) */
static uint16_t s_beep_ms;      /* Beep 时长(ms)   */

static uint8_t  s_cfg_ok;       /* 1 = 功能开启（BSP_BUZZER_ENABLE != 0） */
static uint8_t  s_taken;        /* 1 = PA15/TIM2 已经被接管 */

/*==============================================================================
 * 内部函数
 *============================================================================*/

/**
  * @brief  从 RCC 寄存器推 TIM2 的计数时钟
  * @note   APB1 分频不为 1 时，定时器时钟是 PCLK1 的 2 倍。
  *         这里直接从 CFGR 读分频系数，不依赖 HSE_VALUE 宏。
  */
static uint32_t Buzzer_GetTimClock(void)
{
    uint32_t sysclk = BSP_Clock_GetSysClk();
    uint32_t ppre1  = (RCC->CFGR & RCC_CFGR_PPRE1) >> 10;
    uint32_t div;
    uint32_t pclk1;

    /* 0xx = /1, 100 = /2, 101 = /4, 110 = /8, 111 = /16 */
    if (ppre1 < 4U)
    {
        div = 1U;
    }
    else
    {
        div = 1U << (ppre1 - 3U);
    }

    pclk1 = sysclk / div;

    return (div == 1U) ? pclk1 : (pclk1 * 2U);
}

/**
  * @brief  按频率/占空比算出 PSC/ARR/CCR 并写入 TIM2
  */
static void Buzzer_Apply(uint32_t FreqHz, uint8_t DutyPct)
{
    uint32_t ticks;         /* 一个 PWM 周期的计数数 (PSC+1)*(ARR+1) */
    uint32_t psc = 0U;
    uint32_t arr;

    if (s_tim_clk == 0U)
    {
        s_tim_clk = 84000000U;
    }

    if (FreqHz < BUZZ_FREQ_MIN_HZ)
    {
        FreqHz = BUZZ_FREQ_MIN_HZ;
    }
    if (FreqHz > BUZZ_FREQ_MAX_HZ)
    {
        FreqHz = BUZZ_FREQ_MAX_HZ;
    }

    ticks = s_tim_clk / FreqHz;
    if (ticks < 2U)
    {
        ticks = 2U;
    }

    /* 分频到 16 位 ARR 装得下为止 */
    if (ticks > 65536U)
    {
        psc = (ticks + 65535U) / 65536U;
        if (psc > 0U)
        {
            psc--;
        }
        if (psc > 0xFFFFU)
        {
            psc = 0xFFFFU;
        }
    }

    arr = ticks / (psc + 1U);
    if (arr > 65536U)
    {
        arr = 65536U;
    }
    if (arr < 2U)
    {
        arr = 2U;
    }

    TIM_PrescalerConfig(BUZZ_TIM, (uint16_t)psc, TIM_PSCReloadMode_Immediate);
    TIM_SetAutoreload(BUZZ_TIM, arr - 1U);

    if (s_is_on != 0U)
    {
        TIM_SetCompare1(BUZZ_TIM, (arr * (uint32_t)DutyPct) / 100U);
    }
    else
    {
        TIM_SetCompare1(BUZZ_TIM, 0U);      /* CCR = 0 输出恒低 = 静音 */
    }
}

/**
  * @brief  把 PA15 配成"输入 + 下拉"
  * @note   不驱动任何电平：下拉把三极管关死（静音），
  *         也不会和 SWCLK / JTDI 抢线。
  */
static void Buzzer_PinIdle(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB1PeriphClockCmd(BUZZ_GPIO_CLK, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = BUZZ_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_IN;
    gpio.GPIO_OType = GPIO_OType_PP;    /* 输入模式下无效 */
    gpio.GPIO_PuPd  = GPIO_PuPd_DOWN;
    gpio.GPIO_Speed = GPIO_Low_Speed;
    GPIO_Init(BUZZ_PORT, &gpio);
}

/**
  * @brief  真正把 PA15 交给 TIM2（第一次要发声时才调用）
  */
static void Buzzer_TakePin(void)
{
    GPIO_InitTypeDef        gpio;
    TIM_TimeBaseInitTypeDef time_base;
    TIM_OCInitTypeDef       oc;

    if ((s_taken != 0U) || (s_cfg_ok == 0U))
    {
        return;
    }

    RCC_AHB1PeriphClockCmd(BUZZ_GPIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(BUZZ_TIM_CLK, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = BUZZ_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_DOWN;
    gpio.GPIO_Speed = GPIO_Fast_Speed;
    GPIO_Init(BUZZ_PORT, &gpio);

    GPIO_PinAFConfig(BUZZ_PORT, BUZZ_PIN_SRC, BUZZ_AF);

    /* ---- TIM2 时基（先给占位值，稍后 Apply 精确设置） ---- */
    time_base.TIM_Prescaler         = 0U;
    time_base.TIM_CounterMode       = TIM_CounterMode_Up;
    time_base.TIM_Period            = 0xFFFFU;
    time_base.TIM_ClockDivision     = TIM_CKD_DIV1;
    time_base.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(BUZZ_TIM, &time_base);

    /* ---- TIM2_CH1 PWM 输出 ---- */
    oc.TIM_OCMode       = TIM_OCMode_PWM1;
    oc.TIM_OutputState  = TIM_OutputState_Enable;
    oc.TIM_OutputNState = TIM_OutputNState_Disable;
    oc.TIM_Pulse        = 0U;
    oc.TIM_OCPolarity   = TIM_OCPolarity_High;
    oc.TIM_OCNPolarity  = TIM_OCNPolarity_High;
    oc.TIM_OCIdleState  = TIM_OCIdleState_Reset;
    oc.TIM_OCNIdleState = TIM_OCNIdleState_Reset;
    TIM_OC1Init(BUZZ_TIM, &oc);

    TIM_OC1PreloadConfig(BUZZ_TIM, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(BUZZ_TIM, ENABLE);

    /* 计数器常开，用 CCR=0 表示静音，避免频繁启停 */
    TIM_Cmd(BUZZ_TIM, ENABLE);

    s_taken = 1U;
    Buzzer_Apply(s_freq_hz, s_duty_pct);    /* 此时 s_is_on 还是 0，输出低 */
}

/*==============================================================================
 * 对外接口
 *============================================================================*/

/**
  * @brief  上电/复位后尽快把蜂鸣器关掉（main 第一句调用）
  * @note   PA15 复位默认是 AF0(JTDI) + 内部上拉，会把三极管顶开让蜂鸣器通电。
  *         这里把它配成"输入 + 下拉"：不驱动、绝对静音，也不碰 SWD。
  */
void Buzzer_EarlyOff(void)
{
    Buzzer_PinIdle();
}

/**
  * @brief  初始化蜂鸣器
  * @note   只记录参数 + 把 PA15 置于高阻静音状态，**不接管 PA15**；
  *         真正接管发生在第一次发声时（见文件头说明）。
  */
void Buzzer_Init(void)
{
    Buzzer_PinIdle();

    s_is_on       = 0U;
    s_beep_active = 0U;
    s_taken       = 0U;

#if (BSP_BUZZER_ENABLE != 0)
    s_tim_clk  = Buzzer_GetTimClock();
    s_freq_hz  = BUZZ_DEFAULT_FREQ_HZ;
    s_duty_pct = BUZZ_DEFAULT_DUTY_PCT;
    s_cfg_ok   = 1U;
#else
    /* 编译期关掉：永远不接管 PA15，所有接口都是空操作 */
    s_cfg_ok   = 0U;
#endif
}

/**
  * @brief  设置音调
  */
void Buzzer_SetFreq(uint32_t FreqHz)
{
    if (s_cfg_ok == 0U)
    {
        return;
    }
    s_freq_hz = FreqHz;
    if (s_taken != 0U)
    {
        Buzzer_Apply(s_freq_hz, s_duty_pct);
    }
}

/**
  * @brief  设置占空比（音量）
  */
void Buzzer_SetDuty(uint8_t DutyPercent)
{
    if (s_cfg_ok == 0U)
    {
        return;
    }
    if (DutyPercent > 100U)
    {
        DutyPercent = 100U;
    }
    s_duty_pct = DutyPercent;
    if (s_taken != 0U)
    {
        Buzzer_Apply(s_freq_hz, s_duty_pct);
    }
}

/**
  * @brief  开始发声
  */
void Buzzer_On(void)
{
    if (s_cfg_ok == 0U)
    {
        return;
    }

    Buzzer_TakePin();       /* 第一次响：现在才接管 PA15 */
    s_is_on = 1U;
    Buzzer_Apply(s_freq_hz, s_duty_pct);
}

/**
  * @brief  停止发声
  */
void Buzzer_Off(void)
{
    s_is_on       = 0U;
    s_beep_active = 0U;

    if (s_taken != 0U)
    {
        TIM_SetCompare1(BUZZ_TIM, 0U);
    }
}

/**
  * @brief  是否正在发声
  */
uint8_t Buzzer_IsOn(void)
{
    return ((s_cfg_ok != 0U) && (s_taken != 0U)) ? s_is_on : 0U;
}

/**
  * @brief  切换静音/发声
  */
void Buzzer_Toggle(void)
{
    if (s_cfg_ok == 0U)
    {
        return;
    }

    if (s_is_on != 0U)
    {
        Buzzer_Off();
    }
    else
    {
        Buzzer_On();
    }
}

/**
  * @brief  非阻塞响一声
  */
void Buzzer_Beep(uint32_t FreqHz, uint16_t DurationMs)
{
    if (s_cfg_ok == 0U)
    {
        return;
    }

    if (DurationMs == 0U)
    {
        Buzzer_Off();
        return;
    }

    Buzzer_TakePin();       /* 第一次响：现在才接管 PA15 */

    s_freq_hz = FreqHz;
    s_is_on   = 1U;
    Buzzer_Apply(s_freq_hz, s_duty_pct);

    s_beep_start  = BSP_Tick_Get();
    s_beep_ms     = DurationMs;
    s_beep_active = 1U;
}

/**
  * @brief  用默认音调响一声
  */
void Buzzer_BeepDefault(uint16_t DurationMs)
{
    Buzzer_Beep(BUZZ_DEFAULT_FREQ_HZ, DurationMs);
}

/**
  * @brief  计时服务：Beep 到点自动停
  */
void Buzzer_Task(void)
{
    if ((s_cfg_ok == 0U) || (s_taken == 0U) || (s_beep_active == 0U))
    {
        return;
    }

    if ((uint32_t)(BSP_Tick_Get() - s_beep_start) >= (uint32_t)s_beep_ms)
    {
        s_beep_active = 0U;
        s_is_on       = 0U;
        TIM_SetCompare1(BUZZ_TIM, 0U);
    }
}

/**
  * @brief  Beep 是否还在响
  */
uint8_t Buzzer_IsBusy(void)
{
    return ((s_cfg_ok != 0U) && (s_taken != 0U)) ? s_beep_active : 0U;
}

/**
  ******************************************************************************
  * @file    bsp/bsp_motor.c
  * @brief   双路电机驱动实现（TB6612FNG + 编码器 + 1kHz 采样节拍）
  *
  *          分层：
  *              本文件   硬件层：GPIO/PWM/编码器/计数与速度估计
  *              lib/pid  算法层：位置式 / 增量式 PID
  *              motor_app 应用层：模式、限幅、两个环怎么串起来
  *
  *          计时：
  *              TIM5   --- 20kHz PWM（CH1=PA0, CH2=PA1），固定时基
  *              TIM4   --- A 通道编码器（TI12 四倍频）
  *              TIM3   --- B 通道编码器（TI12 四倍频）
  *              SysTick --- 1kHz 控制节拍（复用系统节拍，见文件末尾说明）
  *              TIM2   --- 蜂鸣器（本文件不碰）
  ******************************************************************************
  */

#include "bsp_motor.h"
#include "bsp_pinout.h"
#include "bsp_clock.h"

/*==============================================================================
 * 内部状态
 *============================================================================*/
static uint16_t s_pwm_arr;                  /* TIM5 ARR（一个 PWM 周期的计数） */
static int16_t  s_pwm[MOTOR_NUM];           /* 最近一次设定的占空比(‰) */
static uint16_t s_enc_last[MOTOR_NUM];      /* 上次读到的 16 位计数器值 */
static int32_t  s_count[MOTOR_NUM];         /* 累计计数（补过回绕） */
static int32_t  s_delta[MOTOR_NUM];         /* 最近 1ms 的计数增量 */
static float    s_speed[MOTOR_NUM];         /* 速度估计(counts/s) */
static uint8_t  s_ready;                    /* 1 = Motor_Init 已完成 */
static float    s_speed_tau_ms = MOT_SPEED_TAU_MS;  /* 速度低通时间常数(ms)，可运行时改 */

/*==============================================================================
 * 内部函数
 *============================================================================*/

/** @brief 限幅（整数） */
static int32_t Motor_ClampI32(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

/**
  * @brief  从 RCC 寄存器推 APB1 定时器时钟
  * @note   APB1 分频不为 1 时，定时器时钟是 PCLK1 的 2 倍（本板 84MHz）。
  *         和 bsp_buzz.c 里的算法一致，但这里不能假设 84MHz：
  *         万一以后降频跑，PWM 频率和 1kHz 节拍要跟着一起对。
  */
static uint32_t Motor_GetTimClk(void)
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
  * @brief  写方向的 IN1/IN2
  */
static void Motor_WriteIn(uint8_t Id, uint8_t In1, uint8_t In2)
{
    if (Id == MOTOR_A)
    {
        if (In1 != 0U) { GPIO_SetBits(MOT_AIN1_PORT, MOT_AIN1_PIN); }
        else           { GPIO_ResetBits(MOT_AIN1_PORT, MOT_AIN1_PIN); }

        if (In2 != 0U) { GPIO_SetBits(MOT_AIN2_PORT, MOT_AIN2_PIN); }
        else           { GPIO_ResetBits(MOT_AIN2_PORT, MOT_AIN2_PIN); }
    }
    else
    {
        if (In1 != 0U) { GPIO_SetBits(MOT_BIN1_PORT, MOT_BIN1_PIN); }
        else           { GPIO_ResetBits(MOT_BIN1_PORT, MOT_BIN1_PIN); }

        if (In2 != 0U) { GPIO_SetBits(MOT_BIN2_PORT, MOT_BIN2_PIN); }
        else           { GPIO_ResetBits(MOT_BIN2_PORT, MOT_BIN2_PIN); }
    }
}

/** @brief 写某一路的 CCR */
static void Motor_WriteCompare(uint8_t Id, uint32_t Compare)
{
    if (Id == MOTOR_A)
    {
        TIM_SetCompare1(MOT_PWM_TIM, Compare);
    }
    else
    {
        TIM_SetCompare2(MOT_PWM_TIM, Compare);
    }
}

/** @brief 方向脚 + STBY：推挽输出，初值全 0（滑行 + 待机） */
static void Motor_PinInit(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB1PeriphClockCmd(MOT_GPIO_CLK, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    gpio.GPIO_Speed = GPIO_Medium_Speed;

    gpio.GPIO_Pin = MOT_AIN1_PIN | MOT_AIN2_PIN;
    GPIO_Init(MOT_AIN1_PORT, &gpio);

    gpio.GPIO_Pin = MOT_BIN1_PIN | MOT_BIN2_PIN;
    GPIO_Init(MOT_BIN1_PORT, &gpio);

    gpio.GPIO_Pin = MOT_STBY_PIN;
    GPIO_Init(MOT_STBY_PORT, &gpio);

    /* 先确保：两边滑行 + 待机（上电别让电机窜一下） */
    GPIO_ResetBits(MOT_AIN1_PORT, MOT_AIN1_PIN);
    GPIO_ResetBits(MOT_AIN2_PORT, MOT_AIN2_PIN);
    GPIO_ResetBits(MOT_BIN1_PORT, MOT_BIN1_PIN);
    GPIO_ResetBits(MOT_BIN2_PORT, MOT_BIN2_PIN);
    GPIO_ResetBits(MOT_STBY_PORT, MOT_STBY_PIN);
}

/** @brief 两路 PWM 的引脚复用 + TIM5 时基 + 两个输出通道 */
static void Motor_PwmInit(void)
{
    GPIO_InitTypeDef        gpio;
    TIM_TimeBaseInitTypeDef tb;
    TIM_OCInitTypeDef       oc;
    uint32_t clk;
    uint32_t ticks;

    RCC_AHB1PeriphClockCmd(MOT_PWM_GPIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(MOT_PWM_TIM_CLK, ENABLE);

    /* ---- PA0 / PA1 复用成 TIM5_CH1 / CH2 ---- */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    gpio.GPIO_Speed = GPIO_Fast_Speed;

    gpio.GPIO_Pin = MOT_PWMA_PIN;
    GPIO_Init(MOT_PWMA_PORT, &gpio);
    GPIO_PinAFConfig(MOT_PWMA_PORT, MOT_PWMA_PIN_SRC, MOT_PWMA_AF);

    gpio.GPIO_Pin = MOT_PWMB_PIN;
    GPIO_Init(MOT_PWMB_PORT, &gpio);
    GPIO_PinAFConfig(MOT_PWMB_PORT, MOT_PWMB_PIN_SRC, MOT_PWMB_AF);

    /* ---- 时基：固定 BSP_MOTOR_PWM_HZ ---- */
    clk = Motor_GetTimClk();
    if (clk == 0U)
    {
        clk = 84000000U;
    }

    ticks = clk / BSP_MOTOR_PWM_HZ;
    ticks = (uint32_t)Motor_ClampI32((int32_t)ticks, 2, 65536);
    s_pwm_arr = (uint16_t)(ticks - 1U);

    tb.TIM_Prescaler         = 0U;
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_Period            = s_pwm_arr;
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(MOT_PWM_TIM, &tb);

    /* ---- CH1 / CH2：PWM1，高电平有效，CCR 预装载 ---- */
    oc.TIM_OCMode       = TIM_OCMode_PWM1;
    oc.TIM_OutputState  = TIM_OutputState_Enable;
    oc.TIM_OutputNState = TIM_OutputNState_Disable;
    oc.TIM_Pulse        = 0U;
    oc.TIM_OCPolarity   = TIM_OCPolarity_High;
    oc.TIM_OCNPolarity  = TIM_OCNPolarity_High;
    oc.TIM_OCIdleState  = TIM_OCIdleState_Reset;
    oc.TIM_OCNIdleState = TIM_OCNIdleState_Reset;

    TIM_OC1Init(MOT_PWM_TIM, &oc);
    TIM_OC2Init(MOT_PWM_TIM, &oc);

    TIM_OC1PreloadConfig(MOT_PWM_TIM, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(MOT_PWM_TIM, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(MOT_PWM_TIM, ENABLE);

    TIM_SetCompare1(MOT_PWM_TIM, 0U);
    TIM_SetCompare2(MOT_PWM_TIM, 0U);

    /* 计数器常开：占空比 0 就是"输出恒低"，不用频繁启停 */
    TIM_Cmd(MOT_PWM_TIM, ENABLE);
}

/**
  * @brief  一个编码器定时器（TI12 四倍频）
  * @param  Tim  TIM3 / TIM4
  */
static void Motor_EncoderOne(TIM_TypeDef *Tim)
{
    TIM_TimeBaseInitTypeDef tb;
    TIM_ICInitTypeDef       ic;

    /* 16 位计数器满量程：回绕在 Motor_Poll1ms() 里用 int16 差补回来 */
    tb.TIM_Prescaler         = 0U;
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_Period            = 0xFFFFU;
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(Tim, &tb);

    /* A/B 两相都数，上升沿 —— 电机轴每转 4×PPR 个计数 */
    TIM_EncoderInterfaceConfig(Tim, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);

    /* 输入滤波：fDTS/8 + 连续 6 个采样一致才认，抑制电机换向的毛刺 */
    TIM_ICStructInit(&ic);
    ic.TIM_ICFilter = 0x06U;
    ic.TIM_Channel  = TIM_Channel_1;
    TIM_ICInit(Tim, &ic);
    ic.TIM_Channel  = TIM_Channel_2;
    TIM_ICInit(Tim, &ic);

    TIM_SetCounter(Tim, 0U);
    TIM_Cmd(Tim, ENABLE);
}

/** @brief 两个编码器的引脚 + 定时器 */
static void Motor_EncoderInit(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB1PeriphClockCmd(MOT_ENC_A_GPIO_CLK | MOT_ENC_B_GPIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(MOT_ENC_A_TIM_CLK | MOT_ENC_B_TIM_CLK, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;     /* 编码器多为开漏/集电极，内部上拉兜底 */
    gpio.GPIO_Speed = GPIO_High_Speed;

    /* A 通道：PB7=CH1 / PB6=CH2 */
    gpio.GPIO_Pin = MOT_ENC_A_A_PIN | MOT_ENC_A_B_PIN;
    GPIO_Init(MOT_ENC_A_A_PORT, &gpio);
    GPIO_PinAFConfig(MOT_ENC_A_A_PORT, MOT_ENC_A_A_PIN_SRC, MOT_ENC_A_AF);
    GPIO_PinAFConfig(MOT_ENC_A_B_PORT, MOT_ENC_A_B_PIN_SRC, MOT_ENC_A_AF);

    /* B 通道：PA7=CH1 / PA6=CH2 */
    gpio.GPIO_Pin = MOT_ENC_B_A_PIN | MOT_ENC_B_B_PIN;
    GPIO_Init(MOT_ENC_B_A_PORT, &gpio);
    GPIO_PinAFConfig(MOT_ENC_B_A_PORT, MOT_ENC_B_A_PIN_SRC, MOT_ENC_B_AF);
    GPIO_PinAFConfig(MOT_ENC_B_B_PORT, MOT_ENC_B_B_PIN_SRC, MOT_ENC_B_AF);

    Motor_EncoderOne(MOT_ENC_A_TIM);
    Motor_EncoderOne(MOT_ENC_B_TIM);
}

/*==============================================================================
 * 对外接口：初始化与输出
 *============================================================================*/

/**
  * @brief  初始化电机驱动
  */
void Motor_Init(void)
{
    uint8_t i;

    s_ready     = 0U;
    s_pwm_arr   = 0U;

    for (i = 0U; i < MOTOR_NUM; i++)
    {
        s_pwm[i]      = 0;
        s_enc_last[i] = 0U;
        s_count[i]    = 0;
        s_delta[i]    = 0;
        s_speed[i]    = 0.0f;
    }

    Motor_PinInit();
    Motor_PwmInit();
    Motor_EncoderInit();

    s_ready = 1U;

    /* 现在才使能 TB6612（上面引脚初值是待机） */
    Motor_SetStandby(1U);
}

/**
  * @brief  设置占空比
  */
void Motor_SetPwm(uint8_t Id, int16_t Permille)
{
    uint32_t cmp;
    int32_t  duty;

    if ((Id >= MOTOR_NUM) || (s_ready == 0U))
    {
        return;
    }

    duty = Motor_ClampI32((int32_t)Permille, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);

    /* 先把占空比清 0：换向时 H 桥不会有"旧方向的残流" */
    Motor_WriteCompare(Id, 0U);

    if (duty > 0)
    {
        Motor_WriteIn(Id, 1U, 0U);                  /* 正转 */
        cmp = ((uint32_t)s_pwm_arr * (uint32_t)duty) / (uint32_t)MOTOR_PWM_MAX;
    }
    else if (duty < 0)
    {
        Motor_WriteIn(Id, 0U, 1U);                  /* 反转 */
        cmp = ((uint32_t)s_pwm_arr * (uint32_t)(-duty)) / (uint32_t)MOTOR_PWM_MAX;
    }
    else
    {
        Motor_WriteIn(Id, 0U, 0U);                  /* 滑行（可被手转动） */
        cmp = 0U;
    }

    Motor_WriteCompare(Id, cmp);
    s_pwm[Id] = (int16_t)duty;
}

/**
  * @brief  当前设定的占空比
  */
int16_t Motor_GetPwm(uint8_t Id)
{
    return (Id < MOTOR_NUM) ? s_pwm[Id] : 0;
}

/**
  * @brief  滑行
  */
void Motor_Coast(uint8_t Id)
{
    Motor_SetPwm(Id, 0);
}

/**
  * @brief  短路刹车
  */
void Motor_Brake(uint8_t Id)
{
    if ((Id >= MOTOR_NUM) || (s_ready == 0U))
    {
        return;
    }

    Motor_WriteCompare(Id, 0U);
    Motor_WriteIn(Id, 1U, 1U);
    s_pwm[Id] = 0;
}

/**
  * @brief  STBY 控制
  */
void Motor_SetStandby(uint8_t Enable)
{
    if (Enable != 0U)
    {
        GPIO_SetBits(MOT_STBY_PORT, MOT_STBY_PIN);
    }
    else
    {
        GPIO_ResetBits(MOT_STBY_PORT, MOT_STBY_PIN);
    }
}

/*==============================================================================
 * 对外接口：编码器 / 速度
 *============================================================================*/

/**
  * @brief  采样编码器（1kHz，在 SysTick 中断里调用）
  * @note   两个要点：
  *         1) 16 位计数器会回绕，但 **(int16_t)(now - last)** 在回绕处
  *            自动得到正确的小增量（C 的模运算），只要 1ms 内转不到半圈。
  *         2) 速度用一阶低通：1ms 的计数差量化噪声是 ±1000 counts/s，
  *            不滤的话进 PID 就是一片抖动。
  */
void Motor_Poll1ms(void)
{
    const float alpha = (s_speed_tau_ms > 0.0f)
                        ? (1000.0f / (s_speed_tau_ms * (float)MOT_CTRL_HZ))
                        : 1.0f;
    uint8_t i;

    for (i = 0U; i < MOTOR_NUM; i++)
    {
        TIM_TypeDef *tim = (i == MOTOR_A) ? MOT_ENC_A_TIM : MOT_ENC_B_TIM;
        int32_t     sign = (i == MOTOR_A) ? (int32_t)MOT_ENC_A_SIGN
                                          : (int32_t)MOT_ENC_B_SIGN;
        uint16_t    now  = (uint16_t)TIM_GetCounter(tim);
        int32_t     d    = (int32_t)(int16_t)((uint16_t)(now - s_enc_last[i])) * sign;
        float       raw;

        s_enc_last[i] = now;
        s_delta[i]    = d;
        s_count[i]   += d;

        /* counts/ms -> counts/s */
        raw = (float)d * (float)MOT_CTRL_HZ;
        s_speed[i] += (alpha < 1.0f) ? (alpha * (raw - s_speed[i])) : raw;
    }
}

/** @brief 累计计数 */
int32_t Motor_GetCount(uint8_t Id)
{
    return (Id < MOTOR_NUM) ? s_count[Id] : 0;
}

/** @brief 最近 1ms 的增量 */
int32_t Motor_GetDelta(uint8_t Id)
{
    return (Id < MOTOR_NUM) ? s_delta[Id] : 0;
}

/**
  * @brief  直接读硬件计数器（排障用，不经过中断）
  */
uint16_t Motor_GetRawCounter(uint8_t Id)
{
    if (Id >= MOTOR_NUM)
    {
        return 0U;
    }

    return (uint16_t)TIM_GetCounter((Id == MOTOR_A) ? MOT_ENC_A_TIM : MOT_ENC_B_TIM);
}

/**
  * @brief  运行时设置速度估计的低通时间常数
  * @param  TauMs 毫秒；< 2 会被夹到 2，> 200 夹到 200
  * @note   "电机抖/嗡嗡响"最常见的原因是速度估计的量化噪声被速度环的
  *         P 项放大成了占空比抖动。调大它（比如 20 -> 40）能把抖动压下去，
  *         代价是速度环变慢、跟随滞后一点。菜单里对应 `SpdFltr`。
  */
void Motor_SetSpeedTau(float TauMs)
{
    if (TauMs < 2.0f)
    {
        TauMs = 2.0f;
    }
    if (TauMs > 200.0f)
    {
        TauMs = 200.0f;
    }

    s_speed_tau_ms = TauMs;
}

/** @brief 速度估计 */
float Motor_GetSpeed(uint8_t Id)
{
    return (Id < MOTOR_NUM) ? s_speed[Id] : 0.0f;
}

/** @brief 计数清零 */
void Motor_ZeroCount(uint8_t Id)
{
    if (Id >= MOTOR_NUM)
    {
        return;
    }

    s_count[Id] = 0;
    s_delta[Id] = 0;
    s_speed[Id] = 0.0f;
}

/** @brief 计数 -> 角度(度) */
float Motor_CountToDeg(int32_t Count)
{
    if (MOTOR_COUNT_PER_REV <= 0)
    {
        return 0.0f;
    }

    return ((float)Count * 360.0f) / (float)MOTOR_COUNT_PER_REV;
}

/** @brief 角度(度) -> 计数 */
int32_t Motor_DegToCount(float Deg)
{
    return (int32_t)((Deg * (float)MOTOR_COUNT_PER_REV) / 360.0f);
}
/*==============================================================================
 * 注意：1kHz 控制节拍**不在这里**
 *
 *   采样由 user/stm32f4xx_it.c 的 SysTick_Handler() 驱动：
 *
 *        SysTick（1ms） -> BSP_Tick_Inc() -> MotApp_ControlIsr()
 *                                              -> Motor_Poll1ms()  （本文件）
 *
 *   ★ 为什么不用单独开一个定时器：
 *     本工程最早用的是 TIM6——但 **STM32F401 没有 TIM6/TIM7**（没有 DAC，
 *     就没有这两个基本定时器；CubeMX 的 pinout.ioc 里也只有 TIM2/3/4/5）。
 *     写一个不存在的外设的寄存器不会有任何反应，中断也永远不来，表现就是
 *     "Loop 一直是 0、编码器不计数、PWM 不输出"，而且完全没有任何报错。
 *     SysTick 本来就以 1kHz 在跑（按键/蜂鸣器/超时全靠它），直接复用最稳。
 *
 *   代价是控制循环跑在最低优先级（SysTick 优先级 15），会被 UART 中断抢占
 *   几微秒——对这个量级的机械闭环完全无所谓；换来的是"一定跑得起来"。
 *============================================================================*/

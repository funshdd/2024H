/**
  ******************************************************************************
  * @file    bsp/bsp_motor.h
  * @brief   双路直流电机驱动：TB6612FNG（PWM + 方向）+ 增量式编码器
  *
  *          硬件（docs/pinout.txt，宏都在 bsp_pinout.h 第 8 节）：
  *
  *              A 通道  PB8 AIN1 / PB9 AIN2 / PA0 PWMA(TIM5_CH1)
  *                      PB7/PB6 编码器 A 相/B 相 -> TIM4_CH1/CH2
  *              B 通道  PC0 BIN1 / PC1 BIN2 / PA1 PWMB(TIM5_CH2)
  *                      PA7/PA6 编码器 A 相/B 相 -> TIM3_CH1/CH2
  *              PB5     STBY（低 = 整片待机，两边一起关）
  *
  *          ★ 为什么两路 PWM 都在 TIM5：
  *            TIM2 的时基给蜂鸣器了（PA15 = TIM2_CH1，发声时动态改 PSC/ARR）。
  *            PA1 除了 TIM2_CH2 还能复用成 TIM5_CH2，于是两路 PWM 共用一个
  *            固定 20kHz 的时基，蜂鸣器怎么叫都不会干扰电机占空比。
  *
  *          ★ 三件事都在这里做完了，上层（motor_app）只管算 PID：
  *              1) 占空比 -1000~+1000‰ 直接对应"反转 ~ 正转"，
  *                 正负号 = 转向，绝对值 = 占空比，不用担心 IN1/IN2 的时序；
  *              2) 编码器四倍频计数，16 位计数器回绕在驱动里补成 int32，
  *                 上层拿到的就是"从清零开始累计了多少个计数"，不会跳变；
  *              3) 1kHz 的速度估计：相邻两次采样的计数差 + 一阶低通。
  *                 1ms 采一次虽然细，但量化噪声有 ±1000 counts/s，
  *                 低通之后才是能进 PID 的速度（MOT_SPEED_TAU_MS 默认 20ms）。
  *
  *          ★ 1kHz 节拍从哪来：
  *            直接复用 **SysTick**（1ms，本来就为按键/蜂鸣器/超时在跑）：
  *
  *                SysTick_Handler -> BSP_Tick_Inc() -> MotApp_ControlIsr()
  *                                                        -> Motor_Poll1ms()
  *
  *            ★ 早期版本用的是 TIM6，结果是"Loop 一直是 0、什么都不动"——
  *              **STM32F401 没有 TIM6/TIM7**（没有 DAC 就没有这两个基本定时器）。
  *              写不存在的外设不报错、中断也永远不来，属于最难查的那种坑。
  *
  *            这样采样/闭环不受 OLED 刷屏（20ms 级）影响，周期是硬的。
  ******************************************************************************
  */

#ifndef __BSP_MOTOR_H
#define __BSP_MOTOR_H

#include "stm32f4xx.h"

/*==============================================================================
 * 通道编号
 *============================================================================*/
#define MOTOR_A             0U      /* A 通道：M1，PB8/PB9 + PA0 + TIM4 编码器 */
#define MOTOR_B             1U      /* B 通道：M2，PC0/PC1 + PA1 + TIM3 编码器 */
#define MOTOR_NUM           2U

/*==============================================================================
 * 编译期参数
 *============================================================================*/

/** @brief 满占空比刻度：SetPwm() 传 ±1000 就是 ±100%（千分比，PID 用着顺手） */
#define MOTOR_PWM_MAX       1000

/** @brief PWM 频率(Hz)：TB6612 支持到 100kHz，20kHz 在音频之外，电机也顺 */
#ifndef BSP_MOTOR_PWM_HZ
#define BSP_MOTOR_PWM_HZ    20000U
#endif

/**
  * @brief 编码器/减速比参数 —— 只影响"计数 <-> 角度"的换算，不影响闭环
  * @note  默认按常见的 13 线霍尔编码器 + 1:30 减速箱算：
  *            每转计数 = PPR × 减速比 × 4(四倍频) = 13 × 30 × 4 = 1560
  *        手上电机不同就改这两个数（或者干脆不用角度，菜单里看计数也行）。
  *
  *        ★ 怎么量：上电后按 `Motor -> Zero`，用手把轮子**正转一整圈**，
  *          看 `M1Cnt` 变化了多少，把这个数填进 MOTOR_COUNT_PER_REV 即可。
  */
#ifndef MOT_ENC_PPR
#define MOT_ENC_PPR         13U     /* 电机轴每转 A 相脉冲数 */
#endif
#ifndef MOT_ENC_GEAR
#define MOT_ENC_GEAR        30U     /* 减速比（10/20/30/48/90 ...） */
#endif
#define MOT_ENC_EDGE        4U      /* TI12 模式 = 四倍频 */
#define MOTOR_COUNT_PER_REV ((int32_t)(MOT_ENC_PPR * MOT_ENC_GEAR * MOT_ENC_EDGE))

/**
  * @brief 编码器方向
  * @note  如果"给正占空比电机正转、但计数越来越小"，把对应通道改成 -1。
  *        不改的话速度/位置环会正反馈，电机直接冲到底。
  */
#ifndef MOT_ENC_A_SIGN
#define MOT_ENC_A_SIGN      (+1)
#endif
#ifndef MOT_ENC_B_SIGN
#define MOT_ENC_B_SIGN      (-1)
#endif

/**
  * @brief 速度估计的低通时间常数(ms)
  * @note  太小 -> 速度抖动大，PID 的微分项（增量式的 Kp*(e0-e1)）会被
  *        量化噪声喂饱，输出一直抖，甚至被斜率限幅不对称地削掉一块 -> 稳态偏差；
  *        太大 -> 速度环反应慢、跟随滞后。20ms 是"1kHz 采样 + 量化 ±1 计数"
  *        下比较平衡的值（实测 10ms 时速度环会稳态偏高约 2%，20ms 就没有了）。
  */
#ifndef MOT_SPEED_TAU_MS
#define MOT_SPEED_TAU_MS    20.0f
#endif

/** @brief 控制节拍频率(Hz)：Motor_Poll1ms() 必须按这个频率调用（SysTick 1ms） */
#define MOT_CTRL_HZ         1000U

/*==============================================================================
 * 初始化与输出
 *============================================================================*/

/**
  * @brief  初始化电机驱动（GPIO + TIM5 PWM + TIM3/TIM4 编码器）
  * @note   初始化后 STBY 拉高（驱动器使能），但两路占空比都是 0 = 滑行，
  *         电机不会自己动。编码器计数从 0 开始。
  */
void    Motor_Init(void);

/**
  * @brief  设置某一路的 PWM
  * @param  Id       MOTOR_A / MOTOR_B
  * @param  Permille -1000 ~ +1000：正 = 正转，负 = 反转，0 = 滑行（高阻）
  * @note   内部会先清 CCR 再改 IN1/IN2，换向瞬间不会两边直通。
  */
void    Motor_SetPwm(uint8_t Id, int16_t Permille);

/** @brief 当前设定的占空比（-1000 ~ +1000） */
int16_t Motor_GetPwm(uint8_t Id);

/** @brief 滑行：IN1=IN2=0，占空比 0（电机两端悬空，可以被手轻松转动） */
void    Motor_Coast(uint8_t Id);

/** @brief 短路刹车：IN1=IN2=1（电机绕组短接，转起来有阻力） */
void    Motor_Brake(uint8_t Id);

/**
  * @brief  TB6612 待机控制
  * @param  Enable 1 = 使能（STBY 高）；0 = 待机（STBY 低，两路都断电）
  */
void    Motor_SetStandby(uint8_t Enable);

/*==============================================================================
 * 编码器 / 速度（由 1kHz 控制节拍维护）
 *============================================================================*/

/**
  * @brief  采样一次编码器（**必须 1kHz 调用**）
  * @note   读 TIM3/TIM4 计数 -> 算 1ms 增量 -> 累加成 int32 -> 更新速度估计。
  *         放在 SysTick 的 1kHz 中断里，所以位置/速度的时间基准是硬的。
  */
void    Motor_Poll1ms(void);

/** @brief 累计计数（从 Motor_ZeroCount 起，int32，正负表示方向） */
int32_t Motor_GetCount(uint8_t Id);

/** @brief 最近 1ms 的计数增量（调试用，正常闭环请用 Motor_GetSpeed） */
int32_t Motor_GetDelta(uint8_t Id);

/**
  * @brief  直接读编码器定时器的 16 位计数器（**排障专用，不经过中断**）
  * @note   手转电机时：
  *           这个值在变、而菜单里 M1Cnt 不变 -> 脉冲进到 MCU 了，问题在中断/累计
  *           这个值一点也不动               -> 根本没有脉冲：查编码器供电、A/B 线、引脚
  *         计数器 0~65535 循环；正转是变大还是变小取决于 A/B 相序。
  */
uint16_t Motor_GetRawCounter(uint8_t Id);

/** @brief 速度估计（counts/s，已低通；正负表示方向） */
float   Motor_GetSpeed(uint8_t Id);

/**
  * @brief  运行时设置速度低通时间常数(ms)，默认 `MOT_SPEED_TAU_MS`
  * @note   电机"抖 / 嗡嗡响"时把它调大（20 -> 30/40）能压掉占空比抖动，
  *         代价是速度环变慢、跟随略滞后。菜单 `Motor -> Speed -> SpdFltr`。
  */
void    Motor_SetSpeedTau(float TauMs);

/** @brief 把某一路的累计计数清零（位置环的"对零点"） */
void    Motor_ZeroCount(uint8_t Id);

/** @brief 计数 -> 角度(度)，按 MOT_ENC_PPR / MOT_ENC_GEAR 换算 */
float   Motor_CountToDeg(int32_t Count);

/** @brief 角度(度) -> 计数，CountToDeg 的反函数 */
int32_t Motor_DegToCount(float Deg);

/*==============================================================================
 * 控制节拍
 *
 *   不需要初始化：采样由 user/stm32f4xx_it.c 的 SysTick_Handler() 驱动，
 *   SysTick 在 BSP_Tick_Init() 里就已经按 1kHz 跑起来了。
 *============================================================================*/

#endif /* __BSP_MOTOR_H */

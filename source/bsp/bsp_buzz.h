/**
  ******************************************************************************
  * @file    bsp/bsp_buzz.h
  * @brief   蜂鸣器驱动（TIM2_CH1 / PA15）
  *
  *          硬件（docs/pinout.txt）：
  *              PA15 -> S8050(Q1) -> 蜂鸣器 BUZ1（2.8kHz）
  *
  *          ★ 按需接管 PA15
  *
  *          本板实测：固件只要一驱动 PA15，SWD 下载/调试就可能失败
  *          （PA15 与 PA14(SWCLK) 相邻，而且 PA15 本身就是 JTAG 的 JTDI）。
  *          所以驱动层这样安排：
  *
  *              Buzzer_EarlyOff() / Buzzer_Init()
  *                  -> PA15 = 输入 + 下拉（高阻、静音、完全不驱动）
  *              第一次发声（Buzzer_On / Buzzer_Beep）
  *                  -> 这时才把 PA15 交给 TIM2_CH1，之后一直保持
  *
  *          效果：上电到"第一次响"之间调试口是干净的，下载、单步都不受影响。
  *          需要单步调试会响的那段代码时，把 BSP_BUZZER_ENABLE 设 0。
  ******************************************************************************
  */

#ifndef __BSP_BUZZ_H
#define __BSP_BUZZ_H

#include "stm32f4xx.h"

/*==============================================================================
 * 编译开关
 *============================================================================*/
/**
  * @brief  蜂鸣器功能开关
  *         1 = 正常使用（第一次发声时接管 PA15）
  *         0 = 关闭：PA15 只做"输入 + 下拉"，固件完全不驱动，SWD 一定安全
  */
#ifndef BSP_BUZZER_ENABLE
#define BSP_BUZZER_ENABLE       1
#endif

/* 默认音调与占空比 */
#define BUZZ_DEFAULT_FREQ_HZ    2800U   /* 谐振点，最响 */
#define BUZZ_DEFAULT_DUTY_PCT   50U

/**
  * @brief  上电/复位后尽快把蜂鸣器关掉（放在 main 第一句）
  * @note   PA15 复位默认是 AF0(JTDI)+内部上拉，会把三极管顶开让蜂鸣器通电；
  *         这里把它配成"输入 + 下拉"：不驱动、绝对静音，也不碰 SWD。
  */
void    Buzzer_EarlyOff(void);

/**
  * @brief  初始化蜂鸣器
  * @note   只记录参数 + 把 PA15 置于高阻静音状态，**不接管 PA15**；
  *         真正接管发生在第一次发声时。
  */
void    Buzzer_Init(void);

/** @brief 设置音调（20~20000Hz） */
void    Buzzer_SetFreq(uint32_t FreqHz);

/** @brief 设置占空比 = 音量（0~100，0 静音，50 最响） */
void    Buzzer_SetDuty(uint8_t DutyPercent);

/** @brief 开始发声 */
void    Buzzer_On(void);

/** @brief 停止发声 */
void    Buzzer_Off(void);

/** @brief 是否正在发声 */
uint8_t Buzzer_IsOn(void);

/** @brief 静音 <-> 发声 切换 */
void    Buzzer_Toggle(void);

/**
  * @brief  非阻塞"哔"一声（立即开始，到时间由 Buzzer_Task 关闭）
  * @param  FreqHz     音调，用 BUZZ_DEFAULT_FREQ_HZ 即可
  * @param  DurationMs 持续毫秒数
  */
void    Buzzer_Beep(uint32_t FreqHz, uint16_t DurationMs);

/** @brief 用默认音调"哔"一声 */
void    Buzzer_BeepDefault(uint16_t DurationMs);

/**
  * @brief  计时服务，处理 Beep 自动停止。放在主循环里反复调用即可。
  */
void    Buzzer_Task(void);

/** @brief  Beep 是否还在响 */
uint8_t Buzzer_IsBusy(void);

#endif /* __BSP_BUZZ_H */

/**
  ******************************************************************************
  * @file    lib/pid/pid.h
  * @brief   PID 控制库：位置式 + 增量式（纯算法，不依赖任何硬件）
  *
  *          ★ 和 lib/attitude 一样：只依赖 <stdint.h>，没有全局变量、没有动态
  *            内存，状态全在调用者给的 PidPos_t / PidInc_t 里。所以它既能编进
  *            固件，也能在 PC 上用假对象跑回归（tools/host_test/pid_test.c）。
  *
  *          两种形式的区别（T = 控制周期，本工程固定 1ms）：
  *
  *            位置式  u(k) = Kp*e(k) + Ki*Σe(j) + Kd*[e(k)-e(k-1)]
  *                   输出直接就是执行量（比如 PWM 占空比），积分项单独存放
  *                   并且限幅。适合**位置/角度环**：误差是"还差多少个计数"。
  *
  *            增量式  Δu(k) = Kp*[e(k)-e(k-1)] + Ki*e(k) + Kd*[e(k)-2e(k-1)+e(k-2)]
  *                   u(k)  = u(k-1) + Δu(k)
  *                   输出的是"在上一拍的基础上加多少"，执行机构天然带记忆，
  *                   不怕积分项丢失；但也因此换模式/重新使能时要 Reset()
  *                   或 SetOut() 清一下，否则会接着上一次的占空比往下算。
  *                   适合**速度环**：误差是"还差多少 counts/s"。
  *
  *          ★ Ki / Kd 已经把周期折进去了（Ki = Kp*T/Ti，Kd = Kp*Td/T），
  *            这是国内教材里最常见的离散写法，调参时按"每一拍"理解就行。
  *            本工程控制周期固定 1ms（TIM6 1kHz），**不要随手改频率**，
  *            改了等于把所有积分/微分增益按比例改掉。
  *
  *          ★ 三个防饱和措施（都在库里面，不用上层操心）：
  *              1) 输出限幅        OutMin / OutMax
  *              2) 积分限幅        位置式：IntMin / IntMax 直接卡住 Σe
  *                                 而且"输出已经顶到限幅、误差还往同方向推"时不积分
  *              3) 增量限幅        增量式：DeltaMax 卡住每一拍 Δu
  *                                 —— 它同时就是"PWM 上升/下降斜率限制"，
  *                                    电机启动不会一下子顶到 100%，
  *                                    电流冲击小，也更容易调稳。
  *
  *          典型用法（1kHz 控制中断里）：
  *
  *              PidInc_t sp;                    // 速度环（增量式）
  *              PidPos_t po;                    // 位置环（位置式）
  *
  *              PidInc_Init(&sp, 0.35f, 0.02f, 0.0f, -1000.0f, 1000.0f);
  *              PidInc_SetDeltaMax(&sp, 40.0f); // 每毫秒最多加 40‰（= 4%/ms）
  *
  *              PidPos_Init(&po, 25.0f, 0.8f, 0.0f, -3000.0f, 3000.0f);
  *              PidPos_SetIntLimit(&po, -800.0f, 800.0f);
  *
  *              // 每 1ms：
  *              u_sp = PidInc_Update(&sp, target_speed - speed);      // ‰
  *              // 每 5ms：
  *              cmd  = PidPos_Update(&po, target_pos - pos);          // counts/s
  ******************************************************************************
  */

#ifndef __PID_H
#define __PID_H

#include <stdint.h>

/*==============================================================================
 * 增量式（速度环）
 *============================================================================*/

/**
  * @brief 增量式 PID 状态
  * @note  所有字段都可以读，但**不要直接改写**，用下面的接口改。
  */
typedef struct
{
    float Kp;           /* 比例增益（输出单位 / 误差单位） */
    float Ki;           /* 积分增益（输出单位 / 误差单位 / 拍） */
    float Kd;           /* 微分增益（输出单位 / 误差单位） */
    float OutMin;       /* 输出下限 */
    float OutMax;       /* 输出上限 */
    float DeltaMax;     /* 单拍输出增量限幅（0 = 不限） */
    float e1;           /* e(k-1) */
    float e2;           /* e(k-2) */
    float Out;          /* 累计输出 u(k) */
    uint8_t Inited;     /* 1 = 已经跑过至少一拍 */
} PidInc_t;

/**
  * @brief  初始化增量式 PID（状态清零）
  * @param  OutMin / OutMax 输出范围，比如 PWM 的 -1000 ~ +1000‰
  */
void   PidInc_Init(PidInc_t *Pid, float Kp, float Ki, float Kd,
                   float OutMin, float OutMax);

/** @brief 只改增益，保留 e(k-1)/e(k-2)/Out（菜单调参用，切换瞬间不跳变） */
void   PidInc_SetGains(PidInc_t *Pid, float Kp, float Ki, float Kd);

/**
  * @brief  单拍输出增量限幅（0 = 不限）
  * @note   它等于执行机构的斜率限制：40 -> 占空比每毫秒最多变 4%，
  *         从 0 到 100% 需要 25ms。电机启动/换向的电流尖峰小很多。
  */
void   PidInc_SetDeltaMax(PidInc_t *Pid, float DeltaMax);

/** @brief 直接设定累计输出（切换模式时把输出对齐到实际已经加上的量） */
void   PidInc_SetOut(PidInc_t *Pid, float Out);

/** @brief 清空历史（e1/e2/Out 全清 0，下一拍重新开始算） */
void   PidInc_Reset(PidInc_t *Pid);

/**
  * @brief  跑一拍
  * @param  Err 本拍误差 = 目标 - 实际
  * @retval 本拍的累计输出 u(k)（已限幅）
  */
float  PidInc_Update(PidInc_t *Pid, float Err);

/*==============================================================================
 * 位置式（位置环）
 *============================================================================*/

/**
  * @brief 位置式 PID 状态
  * @note  Integral 存的是 **Σe(j)**（误差的累加，不带 Ki），Ki 在输出时乘。
  */
typedef struct
{
    float Kp;           /* 比例增益 */
    float Ki;           /* 积分增益 */
    float Kd;           /* 微分增益 */
    float OutMin;       /* 输出下限 */
    float OutMax;       /* 输出上限 */
    float IntMin;       /* 积分项（Σe）下限，0/0 表示不限 */
    float IntMax;       /* 积分项（Σe）上限 */
    float Integral;     /* Σe(j) */
    float e1;           /* e(k-1) */
    float Out;          /* 上一拍输出（饱和判断用） */
    uint8_t Inited;
} PidPos_t;

/**
  * @brief  初始化位置式 PID（状态清零）
  */
void   PidPos_Init(PidPos_t *Pid, float Kp, float Ki, float Kd,
                   float OutMin, float OutMax);

/** @brief 只改增益，保留积分和历史 */
void   PidPos_SetGains(PidPos_t *Pid, float Kp, float Ki, float Kd);

/**
  * @brief  积分项（Σe）限幅
  * @note   传 0,0 表示不单独限幅（只靠输出限幅）。
  *         Σe 的量纲是"误差 × 拍数"，所以这个值一般比输出大不少。
  */
void   PidPos_SetIntLimit(PidPos_t *Pid, float IntMin, float IntMax);

/** @brief 清空历史（积分、e(k-1)、输出全清 0） */
void   PidPos_Reset(PidPos_t *Pid);

/**
  * @brief  跑一拍
  * @param  Err 本拍误差 = 目标 - 实际
  * @retval 本拍输出 u(k)（已限幅）
  */
float  PidPos_Update(PidPos_t *Pid, float Err);

#endif /* __PID_H */

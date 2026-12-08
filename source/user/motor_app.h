/**
  ******************************************************************************
  * @file    user/motor_app.h
  * @brief   电机应用层：两个实验 + 手动开环
  *
  *          ★ 本文件**不碰任何寄存器**（只 include bsp_motor.h / pid.h），
  *            所以能直接在 PC 上用假电机跑回归（tools/host_test/pid_test.c）。
  *
  *          菜单 Motor 就是下面两个实验，一一对应：
  *
  *          ┌─ 实验一：速度环（M1 / M2 各自设定速度旋转，增量式 PID）─────┐
  *          │  MOT_APP_SPEED                                             │
  *          │      M1Set / M2Set 各给一个目标速度(counts/s)，            │
  *          │      两路各自跑自己的增量式速度环：                        │
  *          │          速度_PID(增量式, 1kHz) -> PWM                     │
  *          │      给的是"转速"不是"占空比"，所以电池掉压、加负载，      │
  *          │      转速都不变 —— 这就是闭环相对开环的意义。              │
  *          └────────────────────────────────────────────────────────────┘
  *
  *          ┌─ 实验二：位置式 PID 的电机传动系统（M2 跟随 M1）──────────┐
  *          │  MOT_APP_FOLLOW                                            │
  *          │      两个轮胎同一位置贴标志；用手转 M1，M2 跟同样的角度。  │
  *          │                                                            │
  *          │          位置_PID(位置式, 200Hz) -> 速度指令(counts/s)     │
  *          │              + 前馈 Kff × M1转速   <- 跟随"正在转"的 M1    │
  *          │          速度_PID(增量式, 1kHz)   -> PWM(M2)               │
  *          │                                                            │
  *          │      ★ 为什么串一个速度内环，而不是位置环直接出 PWM：      │
  *          │        小减速电机的"电压->转速"有摩擦、死区、齿隙，位置环  │
  *          │        直接出 PWM 时想不震就必须把增益压得很低，于是又慢又 │
  *          │        拖。串上速度环以后，被控对象变成"速度指令->实际速度"│
  *          │        这个近似积分环节，位置环增益可以放心开大：          │
  *          │        精度高（积分消静差）、响应快（增益大）、            │
  *          │        震荡小（内环自带阻尼）。                            │
  *          └────────────────────────────────────────────────────────────┘
  *
  *          MOT_APP_OFF：两路都滑行（M1 可以随便用手转）；这时如果
  *          `M1PWM`/`M2PWM` 不是 0，就跑手动开环占空比 —— 只用来验证
  *          "接线/转向/编码器方向"，是上面两个实验能成立的前提。
  *
  *          时序（全部在 SysTick 的 1kHz 中断里跑，不受 OLED 刷屏影响）：
  *              每 1ms   采样编码器 + 速度环
  *              每 5ms   位置环（200Hz）
  ******************************************************************************
  */

#ifndef __MOTOR_APP_H
#define __MOTOR_APP_H

#include <stdint.h>

/*==============================================================================
 * 模式
 *============================================================================*/
#define MOT_APP_OFF         0U      /* 停止（两路都可手转；MxPWM 非 0 时跑开环） */
#define MOT_APP_SPEED       1U      /* 实验一：M1、M2 各自的速度环（增量式 PID） */
#define MOT_APP_FOLLOW      2U      /* 实验二：M2 跟随 M1（位置式 PID + 速度内环） */

/*==============================================================================
 * 编译期参数（都在头文件里，方便按自己电机改）
 *============================================================================*/

/** @brief 位置环分频：1kHz / 5 = 200Hz。内环(1kHz)必须比外环快，别调反 */
#ifndef MOT_APP_OUTER_DIV
#define MOT_APP_OUTER_DIV   5U
#endif

/**
  * @brief 速度指令限幅(counts/s)
  * @note  位置环算出来的速度指令不会超过它。相当于限制 M2 的最大追赶速度，
  *        防止大误差时一脚地板油（也保护电源）。
  */
#ifndef MOT_APP_VEL_MAX
#define MOT_APP_VEL_MAX     3000
#endif

/**
  * @brief 位置死区(counts)：误差进到 ± 这个范围就认为到位
  * @note  到位时不只是把速度指令给 0，还要**把速度内环的输出也清零**
  *        （增量式 PID 会保持上一次的占空比，不清零就一直在推）。
  *        2 个计数 ≈ 0.46°，编码器自身的抖动 ±1 也不会把它踢出死区。
  */
#ifndef MOT_APP_DEADBAND
#define MOT_APP_DEADBAND    2
#endif

/**
  * @brief 最小有效速度(counts/s)：小于它的速度指令一律当 0
  * @note  ★ 为什么必须要有这个门槛：
  *        1kHz 采样 + 1560 计数/圈，在 60 counts/s 时每毫秒只有 0.06 个计数，
  *        测出来的速度基本是"0 或 1000"在跳 —— 速度内环拿这种反馈必然乱抖。
  *        所以低于这个速度就干脆不动（轮子的静摩擦会把它按住），
  *        位置环攒够误差再一次性走，反而更稳、更安静。
  *        代价：跟随"极慢的手转"（< ~14°/s）时会有 2~3 个计数(≈0.5°)的滞后。
  */
#ifndef MOT_APP_VMIN
#define MOT_APP_VMIN        60.0f
#endif
#define MOT_APP_VMIN_I      ((int32_t)MOT_APP_VMIN)

/**
  * @brief PWM 斜率限制(‰/ms)
  * @note  40 = 每毫秒最多变 4%，从 0 到 100% 用 25ms。启动电流冲击小，
  *        也不会因为 PID 一拍打满而抖。想更猛就调大，别超过 200。
  */
#ifndef MOT_APP_SLEW_PER_MS
#define MOT_APP_SLEW_PER_MS 40.0f
#endif

/** @brief 位置环积分项（Σe）限幅，配合 Ki 一起决定退饱和快慢 */
#ifndef MOT_APP_POS_INT_MAX
#define MOT_APP_POS_INT_MAX 800.0f
#endif

/**
  * @brief 堵转保护：输出 > 300‰ 且 100ms 内编码器几乎没动 -> 判堵转
  * @note  电机卡住/编码器没接/线序错，都会触发。触发后自动停机，
  *        菜单 Status 显示 STALL，按 Stop 或重新 Start 清除。
  */
#ifndef MOT_APP_STALL_PWM
#define MOT_APP_STALL_PWM   300
#endif
#ifndef MOT_APP_STALL_MS
#define MOT_APP_STALL_MS    100U
#endif

/**
  * @brief 跑飞保护：跟随误差连续 200ms 超过 ±300 计数（≈ ±69°）就判"符号反了/失控"
  * @note  ★ 为什么需要它：
  *        如果 M2 的"正占空比"和"编码器计数变大"不是同一个方向（电机线/编码器
  *        A/B 任一处接反），位置环就会变成正反馈：一有误差，输出让它更错，
  *        误差越追越大，几毫秒就顶到 100% —— 现场表现就是"一动 M1，M2 疯转"。
  *        有了这条，最坏情况也只是 200ms 后停机并显示 LOST，不会飞车。
  *        正常跟随的误差在 10 个计数以内，不会误触发。
  */
#ifndef MOT_APP_ERR_MAX
#define MOT_APP_ERR_MAX     300
#endif
#ifndef MOT_APP_ERR_MS
#define MOT_APP_ERR_MS      200U
#endif

/** @brief 故障码（MotApp_Status_t.fault） */
#define MOT_APP_FAULT_NONE  0U
#define MOT_APP_FAULT_STALL 1U      /* 堵转：给力了但编码器不动 */
#define MOT_APP_FAULT_LOST  2U      /* 跑飞：误差长时间大得离谱 / 转向与编码器相反 */

/**
  * @brief 方向保护：速度环里"输出为正、实测速度却持续为负"就是接反了
  * @note  判据：|占空比| > 30% 且实测速度与输出方向相反，连续 200ms。
  *        这时如果不管，速度环会一直加力去"追一个永远不会来的速度"，
  *        表现就是满占空比空转。触发后停机并显示 LOST。
  */
#ifndef MOT_APP_DIR_PWM
#define MOT_APP_DIR_PWM     300
#endif
#ifndef MOT_APP_DIR_MS
#define MOT_APP_DIR_MS      200U
#endif
#ifndef MOT_APP_DIR_VEL
#define MOT_APP_DIR_VEL     200.0f  /* 反向速度超过它才算"真的在倒转" */
#endif

/*==============================================================================
 * 可在菜单里改的参数（就是 UI 直接绑定的那几个变量）
 *
 * ★ 为什么不是 volatile：
 *     UI 是通过 int32_t* / float* 直接改这些变量的，加 volatile 类型对不上。
 *     Cortex-M4 上 32 位对齐的读写本身就是原子的，而中断里每拍只读一次，
 *     菜单在两次中断之间写入，读到的要么是旧值要么是新值，不会读到半个值。
 *============================================================================*/

/** @brief M1 开环占空比(%)，-100 ~ +100；改它 = 自动切到 MOT_APP_OFF 手动模式 */
extern int32_t MotApp_CfgM1Pwm;

/** @brief M2 开环占空比(%)，-100 ~ +100；验证 M2 的转向/编码器方向用 */
extern int32_t MotApp_CfgM2Pwm;

/** @brief M1 目标速度(counts/s)，MOT_APP_SPEED（实验一）用 */
extern int32_t MotApp_CfgM1Vel;

/** @brief M2 目标速度(counts/s)，MOT_APP_SPEED（实验一）用 */
extern int32_t MotApp_CfgM2Vel;

/** @brief 速度环增益（增量式 PID）：输出是 PWM‰，误差是 counts/s */
extern float   MotApp_CfgSpKp;
extern float   MotApp_CfgSpKi;
extern float   MotApp_CfgSpKd;

/**
  * @brief 速度估计的低通时间常数(ms)，默认 `MOT_SPEED_TAU_MS`
  * @note  ★ "电机抖 / 嗡嗡响"的第一个旋钮：
  *        1kHz 采样下速度的量化噪声约 ±100 counts/s，速度环的 P 项会把它
  *        放大成占空比抖动。把这个值调大（20 -> 30/40）抖动明显变小，
  *        代价是速度环变慢（跟随时更滞后，但手转演示完全够）。
  *        菜单里是 `Motor -> Speed -> SpdFltr`，改完下一拍生效。
  */
extern int32_t MotApp_CfgSpTau;

/** @brief 位置环增益（位置式 PID）：输出是速度指令 counts/s，误差是 counts */
extern float   MotApp_CfgPoKp;
extern float   MotApp_CfgPoKi;
extern float   MotApp_CfgPoKd;

/** @brief 速度前馈系数：0 = 不用，1 = 完全按 M1 的转速给 M2 补速度 */
extern float   MotApp_CfgFF;

/**
  * @brief 跟随取反（镜像）：0 = 同向，1 = 镜像
  * @note  只影响"M2 的目标从哪来"，和编码器方向（`MOT_ENC_x_SIGN`）是两件事：
  *
  *          0：目标 = +M1 计数。两个轮子像差速车一样同向前进（默认）；
  *          1：目标 = -M1 计数。两个电机**机械上镜像安装**、但希望两个标志
  *             **视觉上同向**转（皮带/齿轮传动那种）时用这个。
  *
  *        ★ 改这个之前必须先确认 `M2PWM=+20` 时 `M2Cnt` 是变大的，
  *          否则无论镜像与否都会正反馈。
  */
extern int32_t MotApp_CfgMirror;

/*==============================================================================
 * 运行状态（只读，菜单显示用）
 *============================================================================*/
typedef struct
{
    uint8_t  mode;          /* MOT_APP_xxx */
    uint8_t  fault;         /* MOT_APP_FAULT_xxx：0 无 / 1 堵转 / 2 跑飞 */
    int32_t  cnt1;          /* M1 累计计数 */
    int32_t  cnt2;          /* M2 累计计数 */
    float    spd1;          /* M1 速度(counts/s) */
    float    spd2;          /* M2 速度(counts/s) */
    int32_t  tgt2;          /* M2 目标位置(计数) = cnt1 + 对齐偏移 */
    int32_t  err2;          /* 位置误差 = tgt2 - cnt2 */
    float    vel_cmd;       /* 位置环给速度环的指令(counts/s) */
    int16_t  pwm1;          /* M1 实际占空比(‰) */
    int16_t  pwm2;          /* M2 实际占空比(‰) */
    uint32_t isr_cnt;       /* 1kHz 中断计数：菜单 Loop 行显示它/1000 = 秒 */
} MotApp_Status_t;

/*==============================================================================
 * 接口
 *============================================================================*/

/**
  * @brief  初始化电机 + 两个 PID + 启动 1kHz 控制节拍
  * @note   控制节拍挂在 SysTick 上（1ms），初始化完成后自动开始；默认 OFF。
  */
void    MotApp_Init(void);

/**
  * @brief  1kHz 控制中断（在 SysTick_Handler 里调用）
  * @note   采样 + PID + 输出，全在这里。不要在别处再调。
  */
void    MotApp_ControlIsr(void);

/** @brief 切到"停止"（两路滑行） */
void    MotApp_Stop(void);

/**
  * @brief 实验一：M1、M2 各自按 `MotApp_CfgM1Vel` / `MotApp_CfgM2Vel` 转（两个速度环并行）
  * @note  给 0 的那一路就按"0 转速"闭环（基本等于刹住）。
  *        想只测一路，把另一路设 0 即可。
  */
void    MotApp_StartSpeed(void);

/**
  * @brief 实验二：M2 跟随 M1
  * @note  会自动"对齐"：以进入这一刻的位置为基准，
  *        所以不会一按就冲到某个绝对零位。
  *        ★ 开这个之前，先用实验一确认两路都能稳在设定速度
  *          （也就是方向和编码器方向都对），否则位置环会正反馈。
  */
void    MotApp_StartFollow(void);

/**
  * @brief  重新对齐（M2 目标 = M1 当前位置）
  * @note   用手把两个轮子的标志转到同一位置，按一下这个，
  *         之后 M2 就以"现在的相对位置"为基准跟随。
  */
void    MotApp_Align(void);

/**
  * @brief  编码器计数清零 + PID 状态清空
  * @note   跟随模式下清零后，目标 = M1 的计数（偏移归 0）。
  */
void    MotApp_Zero(void);

/** @brief 读运行状态（返回内部结构体指针，只读） */
const MotApp_Status_t *MotApp_GetStatus(void);

#endif /* __MOTOR_APP_H */

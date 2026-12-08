/**
  ******************************************************************************
  * @file    lib/attitude/attitude.h
  * @brief   姿态解算库（AHRS）：Mahony / Madgwick 六轴融合
  *
  *          ★ 本库**不依赖任何芯片、任何板级驱动**：
  *            输入只有"角速度(dps) + 加速度(g) + 采样间隔 dt"，
  *            输出只有"四元数 + 欧拉角"。
  *            所以 BMI088 / MPU6050 / ICM20602 / LSM6DS3 ... 都能用；
  *            换传感器只需要换上层适配（本工程是 bsp/bsp_attitude.c），
  *            这一层一行都不用改。
  *
  *          依赖：只有 <math.h> / <stdint.h>，没有全局变量、没有动态内存，
  *                状态全在调用者给的 Att_t 里 —— 因此也可以在 PC 上直接编译、
  *                用假数据跑回归测试（见 tools/host_test/）。
  *
  *          数据流：
  *
  *              角速度(dps) / 加速度(g)
  *                -> 输入体检（NaN、离谱值当 0）
  *                -> 一阶低通（acc_tau / gyro_tau）
  *                -> 减零偏、dps -> rad/s
  *                -> 加速度模长检查：|a| 偏离 1g 太多（摔、撞、加速）就**只积分陀螺**
  *                -> Mahony 互补滤波（kp/ki）或 Madgwick 梯度下降（beta）
  *                -> 四元数归一化
  *                -> 欧拉角 roll / pitch / yaw（度，ZYX 顺序）
  *
  *          六轴固有限制：没有磁力计，yaw 是陀螺积分出来的**相对**角度，会漂；
  *          roll / pitch 有重力校正，长期稳定（只要不在持续加速）。
  *
  *          两种算法怎么选：
  *              马希尼(Mahony)  默认。计算量小、结构简单、对振动和零偏更皮实；
  *                              调 kp 控制"跟加速度计的速度"，ki 默认 0
  *                              （零偏用显式标定，见下文）。
  *              马格威克(Madgwick) 收敛快、没有积分项，参数只有 beta；
  *                              振动大时比 Mahony 更容易把噪声积进去。
  *
  *          用法（100Hz）：
  *
  *              Att_Config_t cfg;
  *              Att_t att;
  *
  *              Att_DefaultConfig(&cfg);
  *              Att_Init(&att, &cfg);
  *
  *              // 每 10ms 一次（dt 用实测值，不要写死）
  *              Att_Update(&att, gyro_dps, accel_g, 0.010f);
  *
  *              float euler[3];        // roll / pitch / yaw，度
  *              Att_GetEuler(&att, euler);
  *
  *          陀螺零偏标定（标定时板子必须静止）：
  *
  *              Att_CalBegin(&att);
  *              for (i = 0; i < 200; i++) { Att_CalFeed(&att, gyro_dps); }
  *              if (Att_CalEnd(&att)) { ok = 1; }   // 标定可信，零偏已生效
  ******************************************************************************
  */

#ifndef __ATTITUDE_H
#define __ATTITUDE_H

#include <stdint.h>

/*==============================================================================
 * 默认参数（都可以在 Att_Config_t 里改）
 *============================================================================*/

/** @brief Mahony 比例增益(1/s)：越大越快跟加速度计，越大也越容易被振动带跑 */
#ifndef ATT_DEFAULT_KP
#define ATT_DEFAULT_KP              5.0f
#endif

/**
  * @brief Mahony 积分增益(1/s^2)
  * @note  默认 **0**（关掉）：零偏交给 Att_CalBegin/Feed/End 显式标定更准，
  *        也不会在大角度机动时积分饱和、松手后自己慢慢转。
  *        想让它自己学温漂可以设 0.01~0.05，代价是"标记定后长时间漂"会变小、
  *        但剧烈运动时可能引入额外转动。
  */
#ifndef ATT_DEFAULT_KI
#define ATT_DEFAULT_KI              0.0f
#endif

/** @brief Madgwick 增益：0.05~0.1 稳，0.15~0.3 收敛快但抖 */
#ifndef ATT_DEFAULT_BETA
#define ATT_DEFAULT_BETA            0.10f
#endif

/** @brief 加速度计低通时间常数(s)，0 = 不滤波 */
#ifndef ATT_DEFAULT_ACC_TAU
#define ATT_DEFAULT_ACC_TAU         0.020f
#endif

/** @brief 陀螺仪低通时间常数(s)，0 = 不滤波（陀螺本身噪声小，别滤太狠） */
#ifndef ATT_DEFAULT_GYRO_TAU
#define ATT_DEFAULT_GYRO_TAU        0.004f
#endif

/**
  * @brief 加速度计"可用"判据：| |a| - 1g | <= 这个比例
  * @note  0.20 = ±20%（0.8g~1.2g）。超出就认为有外力/撞击，只信陀螺。
  *        太严 -> 走两步就丢重力校正；太松 -> 加速时姿态被拉偏。
  */
#ifndef ATT_DEFAULT_ACC_REJECT
#define ATT_DEFAULT_ACC_REJECT      0.20f
#endif

/** @brief 零偏标定可接受的极差(dps)：超过它说明标定期间板子在动，结果不采用 */
#ifndef ATT_DEFAULT_CAL_SPREAD_MAX
#define ATT_DEFAULT_CAL_SPREAD_MAX  2.0f
#endif

/** @brief 零偏标定最少样本数 */
#define ATT_CAL_MIN_SAMPLES         10U

/*==============================================================================
 * 类型
 *============================================================================*/

/** @brief 欧拉角（单位：度） */
typedef struct
{
    float roll;                     /* 横滚 ±180 */
    float pitch;                    /* 俯仰 ±90  */
    float yaw;                      /* 航向（六轴 -> 相对值，会漂） */
} Att_Euler_t;

/** @brief 融合算法 */
typedef enum
{
    ATT_ALGO_MAHONY = 0,            /* 互补滤波（默认） */
    ATT_ALGO_MADGWICK = 1           /* 梯度下降 */
} Att_Algo_t;

/**
  * @brief 配置（Att_DefaultConfig() 会填好一套能直接用的参数）
  * @note  改完配置要重新 Att_Init()，本库不做运行中热更新检查
  */
typedef struct
{
    Att_Algo_t algo;                /* 用哪种融合算法 */
    float      kp;                  /* Mahony 比例增益(1/s) */
    float      ki;                  /* Mahony 积分增益(1/s^2) */
    float      beta;                /* Madgwick 增益 */
    float      acc_tau;             /* 加速度计低通(s) */
    float      gyro_tau;            /* 陀螺仪低通(s) */
    float      acc_reject;          /* | |a|-1g | 允许比例，见 ATT_DEFAULT_ACC_REJECT */
    float      bias[3];             /* 初始陀螺零偏(dps)，标定后会被覆盖 */
    float      cal_spread_max;      /* 标定可信的最大极差(dps) */
} Att_Config_t;

/**
  * @brief 解算器实例（无全局变量：一份 Att_t 就是一个传感器）
  * @note  内部字段是算法状态，别在外部改；要改参数请用 Att_SetXxx()
  */
typedef struct
{
    Att_Config_t cfg;               /* 参数副本 */

    float  q[4];                    /* 四元数 w,x,y,z */
    float  euler[3];                /* 最近一次欧拉角(度) */
    float  bias[3];                 /* 当前陀螺零偏(dps) */
    float  integral[3];             /* Mahony 积分项(rad/s) */
    float  gyro_lpf[3];             /* 低通后的角速度(dps) */
    float  acc_lpf[3];              /* 低通后的加速度(g) */
    float  last_dt;                 /* 上次用的积分步长(s) */

    uint32_t updates;               /* 累计更新次数 */
    uint32_t rejected;              /* 加速度被拒绝的次数（振动/加速时正常） */
    uint8_t  filt_init;             /* 低通是否已经用第一帧初始化过 */
    uint8_t  valid;                 /* 1 = 至少算过一次 */

    /* 调零（相对姿态输出） */
    float    q_ref[4];              /* 调零时的四元数 = 参考姿态 */
    uint8_t  zeroed;                /* 1 = 欧拉角/四元数按参考姿态输出 */

    /* 零偏标定 */
    float    cal_sum[3];
    float    cal_min[3];
    float    cal_max[3];
    float    cal_spread;            /* 上一次标定的最大极差(dps)，-1 = 样本不足 */
    uint32_t cal_n;
    uint8_t  cal_active;
} Att_t;

/*==============================================================================
 * 初始化 / 参数
 *============================================================================*/

/** @brief 把 cfg 填成默认参数（Mahony + 100Hz 场景） */
void Att_DefaultConfig(Att_Config_t *cfg);

/**
  * @brief  初始化解算器
  * @param  att 解算器
  * @param  cfg 参数；传 0 表示用默认参数
  * @note   会复位四元数、滤波器、标定状态；零偏取 cfg->bias
  */
void Att_Init(Att_t *att, const Att_Config_t *cfg);

/** @brief 复位姿态到水平（roll=pitch=yaw=0），保留零偏 */
void Att_Reset(Att_t *att);

/**
  * @brief  用一次加速度读数直接对齐 roll/pitch
  * @param  accel_g 加速度(g)
  * @note   上电时调用可以省掉"等一两秒才收敛到水平"；yaw 仍为 0
  */
void Att_ResetToAccel(Att_t *att, const float accel_g[3]);

/*--------------------------- 调零（相对姿态） -----------------------------*/

/**
  * @brief  把**当前姿态**记为参考（调零）
  * @note   之后 Att_GetEuler() / Att_GetQuat() 返回的都是"相对这个姿态"的量，
  *         调零瞬间读数正好是 0,0,0。
  *
  *         实现上只是一个参考四元数 q_ref，滤波器内部仍然按绝对姿态运行，
  *         所以不会影响零偏、标定或下次上电；再按一次调零只是换一个参考。
  *         常用于：装车时把机械安装的倾斜/初始朝向一次消掉。
  */
void Att_Zero(Att_t *att);

/** @brief 取消调零，恢复绝对姿态输出（roll/pitch 对重力，yaw 对积分起点） */
void Att_ClearZero(Att_t *att);

/** @brief 当前是否处于调零状态 */
uint8_t Att_IsZeroed(const Att_t *att);

/** @brief 切换融合算法（会清掉积分项） */
void Att_SetAlgo(Att_t *att, Att_Algo_t algo);

/** @brief 设置增益（Mahony 用 kp/ki，Madgwick 用 beta） */
void Att_SetGains(Att_t *att, float Kp, float Ki, float Beta);

/** @brief 设置低通时间常数(s)，传 0 表示不滤波 */
void Att_SetFilters(Att_t *att, float AccTau, float GyroTau);

/** @brief 设置加速度"可用"判据（比例，0~0.9） */
void Att_SetAccReject(Att_t *att, float Ratio);

/*==============================================================================
 * 解算
 *============================================================================*/

/**
  * @brief  主更新：喂一组角速度和加速度
  * @param  att       解算器（必须先 Att_Init）
  * @param  gyro_dps  角速度，单位 °/s，**不需要**自己减零偏（库内部会减）
  * @param  accel_g   加速度，单位 g
  * @param  dt_s      距上一次调用的时间(s)，用实测值
  * @note   不按固定周期调用也行：dt 是参数，滤波和积分都按实际 dt 算。
  *         但如果 dt 抖动很大（比如 3ms / 30ms 交替），滤波效果会变差，
  *         所以工程上还是用定时任务喂固定周期。
  */
void Att_Update(Att_t *att, const float gyro_dps[3], const float accel_g[3], float dt_s);

/**
  * @brief  取欧拉角（度）
  * @param  euler_deg 输出 3 个 float：roll / pitch / yaw
  * @note   如果调过零（Att_Zero），这里返回的是**相对调零姿态**的角度，
  *         调零瞬间为 0,0,0；Att_ClearZero() 之后恢复绝对角。
  */
void Att_GetEuler(const Att_t *att, float euler_deg[3]);

/**
  * @brief 取四元数 w,x,y,z
  * @note  调过零时返回"相对调零姿态"的四元数，调零瞬间为单位四元数
  */
void Att_GetQuat(const Att_t *att, float q[4]);

/** @brief 1 = 已经算过至少一次（数据可信）；0 = 还没喂过数据 */
uint8_t Att_IsValid(const Att_t *att);

/** @brief 累计更新次数 */
uint32_t Att_GetUpdates(const Att_t *att);

/** @brief 加速度被拒绝的次数（|a| 不在 1g 附近） */
uint32_t Att_GetRejected(const Att_t *att);

/** @brief 上一次用的积分步长(s) */
float Att_GetLastDt(const Att_t *att);

/*==============================================================================
 * 陀螺零偏标定
 *   标定期间板子必须**完全静止**，否则算出来的是"手的转速"。
 *   典型用法：100Hz 采 200 个样本（2 秒）。
 *============================================================================*/

/** @brief 开始标定（清空累加器，不改变当前零偏） */
void Att_CalBegin(Att_t *att);

/** @brief 喂一个静止样本（dps，未减零偏） */
void Att_CalFeed(Att_t *att, const float gyro_dps[3]);

/**
  * @brief  结束标定并决定是否采用
  * @retval 1 = 可信，零偏已更新；0 = 样本不足或板子在动，**保留原零偏**
  * @note   判据是三个轴各自 (max-min) 的最大值 <= cfg.cal_spread_max。
  *         手拿着标定几乎必然失败，这是故意的。
  */
uint8_t Att_CalEnd(Att_t *att);

/** @brief 是否正在标定 */
uint8_t Att_CalIsActive(const Att_t *att);

/** @brief 标定样本数 */
uint32_t Att_CalGetCount(const Att_t *att);

/** @brief 上一次标定的最大极差(dps)；-1 表示样本不足、没有结果 */
float Att_CalGetSpread(const Att_t *att);

/** @brief 取当前零偏(dps) */
void Att_GetBias(const Att_t *att, float bias_dps[3]);

/** @brief 直接设置零偏(dps)（比如从 Flash 里读回上次标定值） */
void Att_SetBias(Att_t *att, const float bias_dps[3]);

#endif /* __ATTITUDE_H */

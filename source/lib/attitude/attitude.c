/**
  ******************************************************************************
  * @file    lib/attitude/attitude.c
  * @brief   姿态解算库实现：一阶低通 + 陀螺零偏 + Mahony / Madgwick 六轴融合
  *
  *          算法出处：
  *            - R. Mahony, T. Hamel, J.-M. Pflimlin, "Nonlinear Complementary
  *              Filters on the Special Orthogonal Group" (2008)
  *            - S. Madgwick, "An efficient orientation filter for inertial and
  *              inertial/magnetic sensor arrays" (2010)，这里只实现 6 轴版本
  *
  *          浮点开销（F401 单精度 FPU @84MHz，粗略）：
  *            Mahony    约 45 次乘加 + 1 次 sqrtf + 2 次 atan2f + 1 次 asinf
  *            Madgwick  约 70 次乘加 + 2 次 sqrtf + 2 次 atan2f + 1 次 asinf
  *          100Hz 下都在 1% CPU 以内，F4 不开 FPU（软件浮点）也够用。
  *
  *          本文件不包含任何 STM32 头文件 —— 这是"独立于 BMI088"的关键。
  ******************************************************************************
  */

#include "attitude.h"

#include <math.h>

/*==============================================================================
 * 内部常量
 *============================================================================*/

#define ATT_DEG2RAD             0.0174532925199433f
#define ATT_RAD2DEG             57.2957795130823f

#define ATT_DT_MIN              0.0005f     /* 2kHz，再快也没意义 */
#define ATT_DT_MAX              0.100f      /* 10Hz，再慢积分误差就大了 */

#define ATT_GYRO_LIMIT          8000.0f     /* dps，超过当坏样本 */
#define ATT_ACC_LIMIT           32.0f       /* g，超过当坏样本 */

#define ATT_ACC_NORM_MIN2       0.0625f     /* 0.25g 平方：基本是自由落体 */
#define ATT_ACC_NORM_MAX2       6.2500f     /* 2.5g 平方 */

#define ATT_INTEGRAL_MAX        0.5f        /* Mahony 积分项限幅(rad/s) */

/*==============================================================================
 * 小工具
 *============================================================================*/

/** @brief 限幅 */
static float Att_Clamp(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

/**
  * @brief  输入体检：NaN / Inf / 明显离谱的值一律当 0
  * @note   用"取反比较"来抓 NaN —— NaN 和任何数比较都是 false，
  *         所以 (v > -lim) && (v < lim) 为 false 时直接归零。
  *         一个坏样本混进四元数会让姿态直接飞掉，这一步很便宜但很值。
  */
static float Att_Sane(float v, float lim)
{
    if ((v > -lim) && (v < lim))
    {
        return v;
    }
    return 0.0f;
}

/** @brief 四元数归一化；退化时回到单位四元数 */
static void Att_QuatNormalize(float q[4])
{
    float n2;
    float recip;

    n2 = (q[0] * q[0]) + (q[1] * q[1]) + (q[2] * q[2]) + (q[3] * q[3]);
    if ((n2 > 1.0e-12f) && (n2 < 1.0e12f))
    {
        recip = 1.0f / sqrtf(n2);
        q[0] *= recip;
        q[1] *= recip;
        q[2] *= recip;
        q[3] *= recip;
    }
    else
    {
        q[0] = 1.0f;
        q[1] = 0.0f;
        q[2] = 0.0f;
        q[3] = 0.0f;
    }
}

/** @brief 四元数乘法 out = a ⊗ b（允许 out 和 a/b 是同一块内存） */
static void Att_QuatMul(const float a[4], const float b[4], float out[4])
{
    float a0 = a[0];
    float a1 = a[1];
    float a2 = a[2];
    float a3 = a[3];
    float b0 = b[0];
    float b1 = b[1];
    float b2 = b[2];
    float b3 = b[3];

    out[0] = (a0 * b0) - (a1 * b1) - (a2 * b2) - (a3 * b3);
    out[1] = (a0 * b1) + (a1 * b0) + (a2 * b3) - (a3 * b2);
    out[2] = (a0 * b2) - (a1 * b3) + (a2 * b0) + (a3 * b1);
    out[3] = (a0 * b3) + (a1 * b2) - (a2 * b1) + (a3 * b0);
}

/** @brief 四元数 -> 欧拉角（ZYX 顺序，度） */
static void Att_QuatToEuler(const float q[4], float euler[3])
{
    float q0 = q[0];
    float q1 = q[1];
    float q2 = q[2];
    float q3 = q[3];
    float sp;

    euler[0] = atan2f(2.0f * ((q0 * q1) + (q2 * q3)),
                      1.0f - 2.0f * ((q1 * q1) + (q2 * q2))) * ATT_RAD2DEG;

    /* pitch = asin(...)，浮点误差可能让参数越界 -> NaN，先夹一下 */
    sp = 2.0f * ((q0 * q2) - (q3 * q1));
    sp = Att_Clamp(sp, -1.0f, 1.0f);
    euler[1] = asinf(sp) * ATT_RAD2DEG;

    euler[2] = atan2f(2.0f * ((q0 * q3) + (q1 * q2)),
                      1.0f - 2.0f * ((q2 * q2) + (q3 * q3))) * ATT_RAD2DEG;
}

/** @brief 由重力方向算 roll / pitch（度），用于上电快速对齐 */
static void Att_AccelToRollPitch(const float accel_g[3], float *roll, float *pitch)
{
    float ax = accel_g[0];
    float ay = accel_g[1];
    float az = accel_g[2];

    *roll  = atan2f(ay, az) * ATT_RAD2DEG;
    *pitch = atan2f(-ax, sqrtf((ay * ay) + (az * az))) * ATT_RAD2DEG;
}

/*==============================================================================
 * 初始化 / 参数
 *============================================================================*/

void Att_DefaultConfig(Att_Config_t *cfg)
{
    uint8_t i;

    if (cfg == 0)
    {
        return;
    }

    cfg->algo = ATT_ALGO_MAHONY;
    cfg->kp = ATT_DEFAULT_KP;
    cfg->ki = ATT_DEFAULT_KI;
    cfg->beta = ATT_DEFAULT_BETA;
    cfg->acc_tau = ATT_DEFAULT_ACC_TAU;
    cfg->gyro_tau = ATT_DEFAULT_GYRO_TAU;
    cfg->acc_reject = ATT_DEFAULT_ACC_REJECT;
    cfg->cal_spread_max = ATT_DEFAULT_CAL_SPREAD_MAX;

    for (i = 0U; i < 3U; i++)
    {
        cfg->bias[i] = 0.0f;
    }
}

void Att_Init(Att_t *att, const Att_Config_t *cfg)
{
    uint8_t i;

    if (att == 0)
    {
        return;
    }

    if (cfg != 0)
    {
        att->cfg = *cfg;
    }
    else
    {
        Att_DefaultConfig(&att->cfg);
    }

    /* 参数兜底：非法值一律拉回可用范围，避免一上电就出 NaN */
    if (att->cfg.algo != ATT_ALGO_MADGWICK)
    {
        att->cfg.algo = ATT_ALGO_MAHONY;
    }
    att->cfg.kp        = Att_Clamp(att->cfg.kp, 0.0f, 100.0f);
    att->cfg.ki        = Att_Clamp(att->cfg.ki, 0.0f, 10.0f);
    att->cfg.beta      = Att_Clamp(att->cfg.beta, 0.0f, 10.0f);
    att->cfg.acc_tau   = Att_Clamp(att->cfg.acc_tau, 0.0f, 5.0f);
    att->cfg.gyro_tau  = Att_Clamp(att->cfg.gyro_tau, 0.0f, 5.0f);
    att->cfg.acc_reject = Att_Clamp(att->cfg.acc_reject, 0.0f, 0.9f);

    if (!(att->cfg.cal_spread_max > 0.0f))
    {
        att->cfg.cal_spread_max = ATT_DEFAULT_CAL_SPREAD_MAX;
    }

    att->q[0] = 1.0f;
    att->q[1] = 0.0f;
    att->q[2] = 0.0f;
    att->q[3] = 0.0f;

    att->q_ref[0] = 1.0f;
    att->q_ref[1] = 0.0f;
    att->q_ref[2] = 0.0f;
    att->q_ref[3] = 0.0f;
    att->zeroed = 0U;

    att->euler[0] = 0.0f;
    att->euler[1] = 0.0f;
    att->euler[2] = 0.0f;

    att->integral[0] = 0.0f;
    att->integral[1] = 0.0f;
    att->integral[2] = 0.0f;

    att->gyro_lpf[0] = 0.0f;
    att->gyro_lpf[1] = 0.0f;
    att->gyro_lpf[2] = 0.0f;

    att->acc_lpf[0] = 0.0f;
    att->acc_lpf[1] = 0.0f;
    att->acc_lpf[2] = 0.0f;

    att->last_dt = 0.0f;
    att->updates = 0U;
    att->rejected = 0U;
    att->filt_init = 0U;
    att->valid = 0U;

    att->cal_spread = 0.0f;
    att->cal_n = 0U;
    att->cal_active = 0U;

    for (i = 0U; i < 3U; i++)
    {
        att->bias[i] = Att_Sane(att->cfg.bias[i], ATT_GYRO_LIMIT);

        att->cal_sum[i] = 0.0f;
        att->cal_min[i] = 1.0e9f;
        att->cal_max[i] = -1.0e9f;
    }
}

void Att_Reset(Att_t *att)
{
    uint8_t i;

    if (att == 0)
    {
        return;
    }

    att->q[0] = 1.0f;
    att->q[1] = 0.0f;
    att->q[2] = 0.0f;
    att->q[3] = 0.0f;

    att->q_ref[0] = 1.0f;
    att->q_ref[1] = 0.0f;
    att->q_ref[2] = 0.0f;
    att->q_ref[3] = 0.0f;
    att->zeroed = 0U;

    att->euler[0] = 0.0f;
    att->euler[1] = 0.0f;
    att->euler[2] = 0.0f;

    for (i = 0U; i < 3U; i++)
    {
        att->integral[i] = 0.0f;
    }

    att->last_dt = 0.0f;
    att->filt_init = 0U;
    att->valid = 0U;
}

void Att_ResetToAccel(Att_t *att, const float accel_g[3])
{
    float roll_deg;
    float pitch_deg;
    float roll;
    float pitch;
    float cr;
    float sr;
    float cp;
    float sp;

    if ((att == 0) || (accel_g == 0))
    {
        return;
    }

    /* 重力方向太弱（自由落体/没数据）就别硬对齐 */
    if (((accel_g[0] * accel_g[0]) + (accel_g[1] * accel_g[1]) +
         (accel_g[2] * accel_g[2])) < 0.0625f)
    {
        Att_Reset(att);
        return;
    }

    Att_AccelToRollPitch(accel_g, &roll_deg, &pitch_deg);

    roll = roll_deg * ATT_DEG2RAD;
    pitch = pitch_deg * ATT_DEG2RAD;
    cr = cosf(roll * 0.5f);
    sr = sinf(roll * 0.5f);
    cp = cosf(pitch * 0.5f);
    sp = sinf(pitch * 0.5f);

    /* 对应 ZYX 顺序、yaw = 0 的四元数 */
    att->q[0] = cr * cp;
    att->q[1] = sr * cp;
    att->q[2] = cr * sp;
    att->q[3] = -sr * sp;
    Att_QuatNormalize(att->q);

    att->q_ref[0] = 1.0f;
    att->q_ref[1] = 0.0f;
    att->q_ref[2] = 0.0f;
    att->q_ref[3] = 0.0f;
    att->zeroed = 0U;

    att->euler[0] = roll_deg;
    att->euler[1] = pitch_deg;
    att->euler[2] = 0.0f;

    att->integral[0] = 0.0f;
    att->integral[1] = 0.0f;
    att->integral[2] = 0.0f;

    att->filt_init = 0U;
    att->valid = 1U;
}

void Att_Zero(Att_t *att)
{
    if (att == 0)
    {
        return;
    }

    att->q_ref[0] = att->q[0];
    att->q_ref[1] = att->q[1];
    att->q_ref[2] = att->q[2];
    att->q_ref[3] = att->q[3];

    Att_QuatNormalize(att->q_ref);

    att->zeroed = 1U;
}

void Att_ClearZero(Att_t *att)
{
    if (att == 0)
    {
        return;
    }

    att->q_ref[0] = 1.0f;
    att->q_ref[1] = 0.0f;
    att->q_ref[2] = 0.0f;
    att->q_ref[3] = 0.0f;

    att->zeroed = 0U;
}

uint8_t Att_IsZeroed(const Att_t *att)
{
    return ((att != 0) && (att->zeroed != 0U)) ? 1U : 0U;
}

void Att_SetAlgo(Att_t *att, Att_Algo_t algo)
{
    if (att == 0)
    {
        return;
    }

    att->cfg.algo = (algo == ATT_ALGO_MADGWICK) ? ATT_ALGO_MADGWICK : ATT_ALGO_MAHONY;

    /* 两种算法的积分状态含义不同，切换时清掉，免得带入历史 */
    att->integral[0] = 0.0f;
    att->integral[1] = 0.0f;
    att->integral[2] = 0.0f;
}

void Att_SetGains(Att_t *att, float Kp, float Ki, float Beta)
{
    if (att == 0)
    {
        return;
    }

    att->cfg.kp = Att_Clamp(Kp, 0.0f, 100.0f);
    att->cfg.ki = Att_Clamp(Ki, 0.0f, 10.0f);
    att->cfg.beta = Att_Clamp(Beta, 0.0f, 10.0f);
}

void Att_SetFilters(Att_t *att, float AccTau, float GyroTau)
{
    if (att == 0)
    {
        return;
    }

    att->cfg.acc_tau = Att_Clamp(AccTau, 0.0f, 5.0f);
    att->cfg.gyro_tau = Att_Clamp(GyroTau, 0.0f, 5.0f);

    /* 时间常数变了，旧的低通状态就不再对应新滤波器的"历史"，丢掉重来 */
    att->filt_init = 0U;
}

void Att_SetAccReject(Att_t *att, float Ratio)
{
    if (att == 0)
    {
        return;
    }

    att->cfg.acc_reject = Att_Clamp(Ratio, 0.0f, 0.9f);
}

/*==============================================================================
 * 主更新
 *============================================================================*/

void Att_Update(Att_t *att, const float gyro_dps[3], const float accel_g[3],
                float dt_s)
{
    float g[3];
    float a[3];
    float gx;
    float gy;
    float gz;
    float ax;
    float ay;
    float az;
    float an2;
    float dt;
    float q0;
    float q1;
    float q2;
    float q3;
    uint8_t use_acc = 0U;
    uint8_t i;

    if ((att == 0) || (gyro_dps == 0) || (accel_g == 0))
    {
        return;
    }

    /* ---- 0. 积分步长 -------------------------------------------------- */
    dt = dt_s;
    if (!(dt > 0.0f))
    {
        dt = (att->last_dt > 0.0f) ? att->last_dt : 0.01f;
    }
    dt = Att_Clamp(dt, ATT_DT_MIN, ATT_DT_MAX);
    att->last_dt = dt;

    /* ---- 1. 输入体检 -------------------------------------------------- */
    for (i = 0U; i < 3U; i++)
    {
        g[i] = Att_Sane(gyro_dps[i], ATT_GYRO_LIMIT);
        a[i] = Att_Sane(accel_g[i], ATT_ACC_LIMIT);
    }

    /* ---- 2. 一阶低通 -------------------------------------------------- */
    if (att->filt_init == 0U)
    {
        for (i = 0U; i < 3U; i++)
        {
            att->gyro_lpf[i] = g[i];
            att->acc_lpf[i] = a[i];
        }
        att->filt_init = 1U;
    }
    else
    {
        float a_acc = (att->cfg.acc_tau > 0.0f) ?
                      (dt / (att->cfg.acc_tau + dt)) : 1.0f;
        float a_gyro = (att->cfg.gyro_tau > 0.0f) ?
                       (dt / (att->cfg.gyro_tau + dt)) : 1.0f;

        for (i = 0U; i < 3U; i++)
        {
            att->gyro_lpf[i] += a_gyro * (g[i] - att->gyro_lpf[i]);
            att->acc_lpf[i] += a_acc * (a[i] - att->acc_lpf[i]);
        }
    }

    /* ---- 3. 去零偏 + 单位换算 ----------------------------------------- */
    gx = (att->gyro_lpf[0] - att->bias[0]) * ATT_DEG2RAD;
    gy = (att->gyro_lpf[1] - att->bias[1]) * ATT_DEG2RAD;
    gz = (att->gyro_lpf[2] - att->bias[2]) * ATT_DEG2RAD;

    ax = att->acc_lpf[0];
    ay = att->acc_lpf[1];
    az = att->acc_lpf[2];

    /* ---- 4. 加速度能不能信 -------------------------------------------- */
    an2 = (ax * ax) + (ay * ay) + (az * az);

    if ((an2 > ATT_ACC_NORM_MIN2) && (an2 < ATT_ACC_NORM_MAX2))
    {
        float an = sqrtf(an2);

        if (fabsf(an - 1.0f) <= att->cfg.acc_reject)
        {
            float recip = 1.0f / an;

            ax *= recip;
            ay *= recip;
            az *= recip;
            use_acc = 1U;
        }
    }

    if (use_acc == 0U)
    {
        att->rejected++;
    }

    q0 = att->q[0];
    q1 = att->q[1];
    q2 = att->q[2];
    q3 = att->q[3];

    /* ---- 5. 融合：把校正项叠加到角速度（Mahony）或直接叠到变化率 -------- */
    {
        float d0;
        float d1;
        float d2;
        float d3;

        /* 陀螺积分（两种算法共用） */
        d0 = 0.5f * ((-q1 * gx) - (q2 * gy) - (q3 * gz));
        d1 = 0.5f * (( q0 * gx) + (q2 * gz) - (q3 * gy));
        d2 = 0.5f * (( q0 * gy) - (q1 * gz) + (q3 * gx));
        d3 = 0.5f * (( q0 * gz) + (q1 * gy) - (q2 * gx));

        if (att->cfg.algo == ATT_ALGO_MAHONY)
        {
            if (use_acc != 0U)
            {
                /* 估计出来的重力方向（单位四元数下正好是它的一半） */
                float halfvx = (q1 * q3) - (q0 * q2);
                float halfvy = (q0 * q1) + (q2 * q3);
                float halfvz = (q0 * q0) - 0.5f + (q3 * q3);

                /* 误差 = 实测重力 x 估计重力 */
                float halfex = (ay * halfvz) - (az * halfvy);
                float halfey = (az * halfvx) - (ax * halfvz);
                float halfez = (ax * halfvy) - (ay * halfvx);

                /* 积分项：把残余零偏慢慢学掉（限幅防积分饱和） */
                if (att->cfg.ki > 0.0f)
                {
                    att->integral[0] += att->cfg.ki * halfex * dt;
                    att->integral[1] += att->cfg.ki * halfey * dt;
                    att->integral[2] += att->cfg.ki * halfez * dt;

                    att->integral[0] = Att_Clamp(att->integral[0],
                                                 -ATT_INTEGRAL_MAX, ATT_INTEGRAL_MAX);
                    att->integral[1] = Att_Clamp(att->integral[1],
                                                 -ATT_INTEGRAL_MAX, ATT_INTEGRAL_MAX);
                    att->integral[2] = Att_Clamp(att->integral[2],
                                                 -ATT_INTEGRAL_MAX, ATT_INTEGRAL_MAX);
                }

                gx += (att->cfg.kp * halfex) + att->integral[0];
                gy += (att->cfg.kp * halfey) + att->integral[1];
                gz += (att->cfg.kp * halfez) + att->integral[2];

                /* 校正后的角速度重新算变化率 */
                d0 = 0.5f * ((-q1 * gx) - (q2 * gy) - (q3 * gz));
                d1 = 0.5f * (( q0 * gx) + (q2 * gz) - (q3 * gy));
                d2 = 0.5f * (( q0 * gy) - (q1 * gz) + (q3 * gx));
                d3 = 0.5f * (( q0 * gz) + (q1 * gy) - (q2 * gx));
            }
        }
        else
        {
            if (use_acc != 0U)
            {
                float _2q0 = 2.0f * q0;
                float _2q1 = 2.0f * q1;
                float _2q2 = 2.0f * q2;
                float _2q3 = 2.0f * q3;
                float _4q0 = 4.0f * q0;
                float _4q1 = 4.0f * q1;
                float _4q2 = 4.0f * q2;
                float _8q1 = 8.0f * q1;
                float _8q2 = 8.0f * q2;
                float q0q0 = q0 * q0;
                float q1q1 = q1 * q1;
                float q2q2 = q2 * q2;
                float q3q3 = q3 * q3;
                float s0;
                float s1;
                float s2;
                float s3;
                float recip;

                /* 目标函数梯度（重力方向） */
                s0 = (_4q0 * q2q2) + (_2q2 * ax) + (_4q0 * q1q1) - (_2q1 * ay);
                s1 = (_4q1 * q3q3) - (_2q3 * ax) + (4.0f * q0q0 * q1) - (_2q0 * ay)
                     - _4q1 + (_8q1 * q1q1) + (_8q1 * q2q2) + (_4q1 * az);
                s2 = (4.0f * q0q0 * q2) + (_2q0 * ax) + (_4q2 * q3q3) - (_2q3 * ay)
                     - _4q2 + (_8q2 * q1q1) + (_8q2 * q2q2) + (_4q2 * az);
                s3 = (4.0f * q1q1 * q3) - (_2q1 * ax) + (4.0f * q2q2 * q3) - (_2q2 * ay);

                recip = (s0 * s0) + (s1 * s1) + (s2 * s2) + (s3 * s3);
                if (recip > 1.0e-12f)
                {
                    recip = 1.0f / sqrtf(recip);
                }
                else
                {
                    recip = 0.0f;
                }

                d0 -= att->cfg.beta * s0 * recip;
                d1 -= att->cfg.beta * s1 * recip;
                d2 -= att->cfg.beta * s2 * recip;
                d3 -= att->cfg.beta * s3 * recip;
            }
        }

        /* ---- 6. 积分 + 归一化 ----------------------------------------- */
        q0 += d0 * dt;
        q1 += d1 * dt;
        q2 += d2 * dt;
        q3 += d3 * dt;

        att->q[0] = q0;
        att->q[1] = q1;
        att->q[2] = q2;
        att->q[3] = q3;
    }

    Att_QuatNormalize(att->q);
    Att_QuatToEuler(att->q, att->euler);

    att->updates++;
    att->valid = 1U;
}

/*==============================================================================
 * 输出
 *============================================================================*/

void Att_GetEuler(const Att_t *att, float euler_deg[3])
{
    if ((att == 0) || (euler_deg == 0))
    {
        return;
    }

    if (att->zeroed != 0U)
    {
        /* 相对调零姿态：q_rel = conj(q_ref) ⊗ q */
        float inv[4];
        float rel[4];

        inv[0] = att->q_ref[0];
        inv[1] = -att->q_ref[1];
        inv[2] = -att->q_ref[2];
        inv[3] = -att->q_ref[3];

        Att_QuatMul(inv, att->q, rel);
        Att_QuatNormalize(rel);
        Att_QuatToEuler(rel, euler_deg);

        return;
    }

    euler_deg[0] = att->euler[0];
    euler_deg[1] = att->euler[1];
    euler_deg[2] = att->euler[2];
}

void Att_GetQuat(const Att_t *att, float q[4])
{
    if ((att == 0) || (q == 0))
    {
        return;
    }

    if (att->zeroed != 0U)
    {
        float inv[4];

        inv[0] = att->q_ref[0];
        inv[1] = -att->q_ref[1];
        inv[2] = -att->q_ref[2];
        inv[3] = -att->q_ref[3];

        Att_QuatMul(inv, att->q, q);
        Att_QuatNormalize(q);

        return;
    }

    q[0] = att->q[0];
    q[1] = att->q[1];
    q[2] = att->q[2];
    q[3] = att->q[3];
}

uint8_t Att_IsValid(const Att_t *att)
{
    return ((att != 0) && (att->valid != 0U)) ? 1U : 0U;
}

uint32_t Att_GetUpdates(const Att_t *att)
{
    return (att != 0) ? att->updates : 0U;
}

uint32_t Att_GetRejected(const Att_t *att)
{
    return (att != 0) ? att->rejected : 0U;
}

float Att_GetLastDt(const Att_t *att)
{
    return (att != 0) ? att->last_dt : 0.0f;
}

/*==============================================================================
 * 零偏标定
 *============================================================================*/

void Att_CalBegin(Att_t *att)
{
    uint8_t i;

    if (att == 0)
    {
        return;
    }

    for (i = 0U; i < 3U; i++)
    {
        att->cal_sum[i] = 0.0f;
        att->cal_min[i] = 1.0e9f;
        att->cal_max[i] = -1.0e9f;
    }

    att->cal_n = 0U;
    att->cal_spread = 0.0f;
    att->cal_active = 1U;
}

void Att_CalFeed(Att_t *att, const float gyro_dps[3])
{
    float v[3];
    uint8_t i;

    if ((att == 0) || (gyro_dps == 0) || (att->cal_active == 0U))
    {
        return;
    }

    for (i = 0U; i < 3U; i++)
    {
        v[i] = Att_Sane(gyro_dps[i], ATT_GYRO_LIMIT);

        att->cal_sum[i] += v[i];

        if (v[i] < att->cal_min[i]) { att->cal_min[i] = v[i]; }
        if (v[i] > att->cal_max[i]) { att->cal_max[i] = v[i]; }
    }

    if (att->cal_n < 0xFFFFFFFFUL)
    {
        att->cal_n++;
    }
}

uint8_t Att_CalEnd(Att_t *att)
{
    float n;
    float spread;
    float max_spread = 0.0f;
    uint8_t i;
    uint8_t ok = 1U;

    if ((att == 0) || (att->cal_active == 0U))
    {
        return 0U;
    }

    att->cal_active = 0U;

    if (att->cal_n < ATT_CAL_MIN_SAMPLES)
    {
        att->cal_spread = -1.0f;        /* 样本不足，没有可信结果 */
        return 0U;
    }

    n = (float)att->cal_n;

    /* 1. 先看抖动：极差太大说明标定期间板子在动 */
    for (i = 0U; i < 3U; i++)
    {
        spread = att->cal_max[i] - att->cal_min[i];

        if (spread > max_spread)
        {
            max_spread = spread;
        }

        if (spread > att->cfg.cal_spread_max)
        {
            ok = 0U;
        }
    }

    att->cal_spread = max_spread;

    if (ok == 0U)
    {
        return 0U;                      /* 保留原零偏，不采用这次的结果 */
    }

    /* 2. 抖动达标才取平均作为零偏 */
    for (i = 0U; i < 3U; i++)
    {
        att->bias[i] = att->cal_sum[i] / n;
    }

    return 1U;
}

uint8_t Att_CalIsActive(const Att_t *att)
{
    return ((att != 0) && (att->cal_active != 0U)) ? 1U : 0U;
}

uint32_t Att_CalGetCount(const Att_t *att)
{
    return (att != 0) ? att->cal_n : 0U;
}

float Att_CalGetSpread(const Att_t *att)
{
    return (att != 0) ? att->cal_spread : 0.0f;
}

void Att_GetBias(const Att_t *att, float bias_dps[3])
{
    if ((att == 0) || (bias_dps == 0))
    {
        return;
    }

    bias_dps[0] = att->bias[0];
    bias_dps[1] = att->bias[1];
    bias_dps[2] = att->bias[2];
}

void Att_SetBias(Att_t *att, const float bias_dps[3])
{
    uint8_t i;

    if ((att == 0) || (bias_dps == 0))
    {
        return;
    }

    for (i = 0U; i < 3U; i++)
    {
        att->bias[i] = Att_Sane(bias_dps[i], ATT_GYRO_LIMIT);
    }
}

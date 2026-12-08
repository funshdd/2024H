/**
  ******************************************************************************
  * @file    lib/pid/pid.c
  * @brief   位置式 / 增量式 PID 实现
  *
  *          实现要点（每一处都是踩过的坑）：
  *
  *          1) **输入体检**：误差可能是 NaN（目标/测量里有一路坏了）或者离谱大值
  *             （编码器被干扰、菜单里手滑输错）。NaN 一旦进到积分项就再也出不来，
  *             所以先按 ±PID_SANE_LIMIT 判定，不合法就当 0。
  *
  *          2) **增量限幅 DeltaMax**：增量式天然的"斜率限制"。写在这里而不是
  *             上层，是因为要跟 u(k-1) 一起更新才不会有积分残留。
  *
  *          3) **饱和不积分**：位置式的积分项只在下述情况累加 ——
  *             输出没顶到限幅，或者误差正在把输出往回拉。
  *             否则"输出已经 100% 了误差还在涨"，积分会一直涨到几十万，
  *             等误差反过来时要有好几秒才退饱和，看起来就是"电机停不下来"。
  *
  *          4) **不新建全局变量**：所有状态都在调用者的结构体里，
  *             同一份代码可以同时带好几个 PID（本工程：M1/M2 速度环 + 位置环）。
  ******************************************************************************
  */

#include "pid.h"

/**
  * @brief 输入体检用的上限：|误差| 超过它一律当 0
  * @note  位置环误差是"计数"，速度环误差是"counts/s"，两者都在万以内；
  *        1e6 只用来挡住 Inf / 明显乱掉的数，不会误伤正常工作点。
  */
#define PID_SANE_LIMIT      1.0e6f

/*==============================================================================
 * 内部工具
 *============================================================================*/

/** @brief 限幅 */
static float Pid_Clamp(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

/**
  * @brief  误差体检：NaN / Inf / 离谱值一律当 0
  * @note   用"取反比较"抓 NaN（NaN 与任何数比较都是 false），
  *         和 lib/attitude 里 Att_Sane() 是同一招。
  */
static float Pid_Sane(float v)
{
    if ((v > -PID_SANE_LIMIT) && (v < PID_SANE_LIMIT))
    {
        return v;
    }
    return 0.0f;
}

/** @brief 增益体检：负数/NaN 一律当 0（菜单里可以随便输，不能让它把系统搞炸） */
static float Pid_SaneGain(float g)
{
    if ((g >= 0.0f) && (g < PID_SANE_LIMIT))
    {
        return g;
    }
    return 0.0f;
}

/** @brief 限幅区间体检：上下限反了就交换，NaN 当 0 */
static void Pid_SaneRange(float *Lo, float *Hi)
{
    float lo = Pid_Sane(*Lo);
    float hi = Pid_Sane(*Hi);

    if (lo > hi)
    {
        float tmp = lo;
        lo = hi;
        hi = tmp;
    }

    *Lo = lo;
    *Hi = hi;
}

/*==============================================================================
 * 增量式（速度环）
 *============================================================================*/

/**
  * @brief  初始化增量式 PID
  */
void PidInc_Init(PidInc_t *Pid, float Kp, float Ki, float Kd,
                 float OutMin, float OutMax)
{
    if (Pid == 0)
    {
        return;
    }

    Pid_SaneRange(&OutMin, &OutMax);

    Pid->Kp       = Pid_SaneGain(Kp);
    Pid->Ki       = Pid_SaneGain(Ki);
    Pid->Kd       = Pid_SaneGain(Kd);
    Pid->OutMin   = OutMin;
    Pid->OutMax   = OutMax;
    Pid->DeltaMax = 0.0f;
    Pid->e1       = 0.0f;
    Pid->e2       = 0.0f;
    Pid->Out      = 0.0f;
    Pid->Inited   = 0U;
}

/**
  * @brief  只改增益，保留历史与输出
  */
void PidInc_SetGains(PidInc_t *Pid, float Kp, float Ki, float Kd)
{
    if (Pid == 0)
    {
        return;
    }

    Pid->Kp = Pid_SaneGain(Kp);
    Pid->Ki = Pid_SaneGain(Ki);
    Pid->Kd = Pid_SaneGain(Kd);
}

/**
  * @brief  单拍输出增量限幅
  */
void PidInc_SetDeltaMax(PidInc_t *Pid, float DeltaMax)
{
    if (Pid == 0)
    {
        return;
    }

    Pid->DeltaMax = Pid_SaneGain(DeltaMax);
}

/**
  * @brief  直接设定累计输出
  */
void PidInc_SetOut(PidInc_t *Pid, float Out)
{
    if (Pid == 0)
    {
        return;
    }

    Pid->Out = Pid_Clamp(Pid_Sane(Out), Pid->OutMin, Pid->OutMax);
}

/**
  * @brief  清空历史
  */
void PidInc_Reset(PidInc_t *Pid)
{
    if (Pid == 0)
    {
        return;
    }

    Pid->e1     = 0.0f;
    Pid->e2     = 0.0f;
    Pid->Out    = 0.0f;
    Pid->Inited = 0U;
}

/**
  * @brief  跑一拍
  * @note   Δu = Kp*(e0-e1) + Ki*e0 + Kd*(e0-2e1+e2)
  */
float PidInc_Update(PidInc_t *Pid, float Err)
{
    float e0;
    float du;

    if (Pid == 0)
    {
        return 0.0f;
    }

    e0 = Pid_Sane(Err);

    if (Pid->Inited == 0U)
    {
        /* 第一拍：把 e(k-1)/e(k-2) 也设成本拍误差，
         * 这样 (e0-e1) 和 (e0-2e1+e2) 都是 0，只有 Ki 那项起作用 ——
         * 不会因为"历史从 0 开始"打出一个莫名其妙的冲击。 */
        Pid->e1     = e0;
        Pid->e2     = e0;
        Pid->Out    = 0.0f;
        Pid->Inited = 1U;
    }

    du = (Pid->Kp * (e0 - Pid->e1))
       + (Pid->Ki * e0)
       + (Pid->Kd * ((e0 - Pid->e1) - (Pid->e1 - Pid->e2)));

    /* 斜率限制（= 执行机构的响应速度） */
    if (Pid->DeltaMax > 0.0f)
    {
        du = Pid_Clamp(du, -Pid->DeltaMax, Pid->DeltaMax);
    }

    Pid->Out += du;
    Pid->Out  = Pid_Clamp(Pid->Out, Pid->OutMin, Pid->OutMax);

    Pid->e2 = Pid->e1;
    Pid->e1 = e0;

    return Pid->Out;
}

/*==============================================================================
 * 位置式（位置环）
 *============================================================================*/

/**
  * @brief  初始化位置式 PID
  */
void PidPos_Init(PidPos_t *Pid, float Kp, float Ki, float Kd,
                 float OutMin, float OutMax)
{
    if (Pid == 0)
    {
        return;
    }

    Pid_SaneRange(&OutMin, &OutMax);

    Pid->Kp       = Pid_SaneGain(Kp);
    Pid->Ki       = Pid_SaneGain(Ki);
    Pid->Kd       = Pid_SaneGain(Kd);
    Pid->OutMin   = OutMin;
    Pid->OutMax   = OutMax;
    Pid->IntMin   = 0.0f;           /* 0/0 = 不单独限幅 */
    Pid->IntMax   = 0.0f;
    Pid->Integral = 0.0f;
    Pid->e1       = 0.0f;
    Pid->Out      = 0.0f;
    Pid->Inited   = 0U;
}

/**
  * @brief  只改增益
  */
void PidPos_SetGains(PidPos_t *Pid, float Kp, float Ki, float Kd)
{
    if (Pid == 0)
    {
        return;
    }

    Pid->Kp = Pid_SaneGain(Kp);
    Pid->Ki = Pid_SaneGain(Ki);
    Pid->Kd = Pid_SaneGain(Kd);
}

/**
  * @brief  积分项限幅（0,0 = 不限）
  * @note   上限取绝对值再限制：传 -800/800 或 800/-800 效果一样。
  */
void PidPos_SetIntLimit(PidPos_t *Pid, float IntMin, float IntMax)
{
    float lo;
    float hi;

    if (Pid == 0)
    {
        return;
    }

    lo = Pid_Sane(IntMin);
    hi = Pid_Sane(IntMax);

    if (lo > 0.0f)
    {
        lo = 0.0f;
    }
    if (hi < 0.0f)
    {
        hi = 0.0f;
    }

    Pid->IntMin = lo;
    Pid->IntMax = hi;
}

/**
  * @brief  清空历史
  */
void PidPos_Reset(PidPos_t *Pid)
{
    if (Pid == 0)
    {
        return;
    }

    Pid->Integral = 0.0f;
    Pid->e1       = 0.0f;
    Pid->Out      = 0.0f;
    Pid->Inited   = 0U;
}

/**
  * @brief  跑一拍
  * @note   u(k) = Kp*e(k) + Ki*Σe + Kd*(e(k)-e(k-1))
  */
float PidPos_Update(PidPos_t *Pid, float Err)
{
    float e0;
    float up;
    float ui;
    float ud;
    float out;

    if (Pid == 0)
    {
        return 0.0f;
    }

    e0 = Pid_Sane(Err);

    if (Pid->Inited == 0U)
    {
        Pid->e1       = e0;         /* 第一拍微分为 0 */
        Pid->Integral = 0.0f;
        Pid->Out      = 0.0f;
        Pid->Inited   = 1U;
    }

    /* ---- 积分：已饱和且误差还在往同方向推，就不再累加 ---- */
    if (((Pid->Out < Pid->OutMax) || (e0 < 0.0f)) &&
        ((Pid->Out > Pid->OutMin) || (e0 > 0.0f)))
    {
        Pid->Integral += e0;

        if ((Pid->IntMin < 0.0f) && (Pid->Integral < Pid->IntMin))
        {
            Pid->Integral = Pid->IntMin;
        }
        if ((Pid->IntMax > 0.0f) && (Pid->Integral > Pid->IntMax))
        {
            Pid->Integral = Pid->IntMax;
        }
    }

    up = Pid->Kp * e0;
    ui = Pid->Ki * Pid->Integral;
    ud = Pid->Kd * (e0 - Pid->e1);

    out = Pid_Clamp(up + ui + ud, Pid->OutMin, Pid->OutMax);

    Pid->e1  = e0;
    Pid->Out = out;

    return out;
}

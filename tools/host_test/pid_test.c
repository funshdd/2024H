/**
  ******************************************************************************
  * @file    tools/host_test/pid_test.c
  * @brief   PID 库 + 电机应用层（motor_app.c）的 PC 回归测试
  *
  *          ★ 这里测的不是"另写一份算法"，而是仓库里**真实的两份代码**：
  *              source/lib/pid/pid.c        （位置式 / 增量式 PID）
  *              source/user/motor_app.c     （速度环 + 跟随模式 + 堵转保护）
  *            硬件那层（bsp_motor.c）用下面这个假电机替掉：
  *
  *              1 阶机械模型 + 静摩擦死区 + 编码器量化 + 速度低通
  *
  *            于是"手转 M1、M2 跟随"这件事可以在 PC 上原样跑一遍，
  *            换增益以后先在这里看曲线（最大误差 / 是否震荡），再上板。
  *
  *          编译运行（在仓库根目录）：
  *              gcc -std=c99 -Wall -Wextra -O2 \
  *                  -Isource/bsp -Isource/user -Isource/lib/pid \
  *                  -include tools/host_test/stub_motor.h \
  *                  tools/host_test/pid_test.c \
  *                  source/user/motor_app.c \
  *                  source/lib/pid/pid.c \
  *                  -lm -o tools/host_test/pid_test
  *              tools/host_test/pid_test
  ******************************************************************************
  */

#include <stdio.h>
#include <math.h>

#include "motor_app.h"
#include "pid.h"

/*==============================================================================
 * 假电机（模型参数按"13 线编码器 + 1:30 减速箱"估的）
 *============================================================================*/
#define PLANT_MAX_SPEED     2600.0f     /* 100% 占空比时的稳态速度(counts/s) */
#define PLANT_TAU_S         0.040f      /* 机械时间常数(s) */
#define PLANT_DEAD_DUTY     0.060f      /* 静摩擦死区：±6% 以下转不动 */
#define PLANT_DT            0.001f      /* 仿真步长 = 控制周期 */

static float   s_w[MOTOR_NUM];          /* 真实转速(counts/s) */
static float   s_ang[MOTOR_NUM];        /* 连续角度(counts) */
static int32_t s_cnt[MOTOR_NUM];        /* 量化后的计数（编码器输出） */
static int32_t s_last[MOTOR_NUM];       /* 上次计数（算增量） */
static float   s_spd[MOTOR_NUM];        /* 速度估计（和驱动里同样的低通） */
static int16_t s_pwm[MOTOR_NUM];        /* 当前占空比(‰) */
static float   s_dist[MOTOR_NUM];       /* 外加负载造成的速度偏移(counts/s) */
static uint8_t s_enc_dead[MOTOR_NUM];   /* 1 = 编码器不计数（模拟没接线） */
static uint8_t s_enc_inv[MOTOR_NUM];    /* 1 = 编码器方向接反（模拟 A/B 反了） */
static uint8_t s_hand_on;               /* 1 = 手正在带 M1 */
static float   s_hand_speed;            /* 手给的速度(counts/s) */

void Fake_ResetPlant(void)
{
    uint8_t i;

    for (i = 0U; i < MOTOR_NUM; i++)
    {
        s_w[i]        = 0.0f;
        s_ang[i]      = 0.0f;
        s_cnt[i]      = 0;
        s_last[i]     = 0;
        s_spd[i]      = 0.0f;
        s_pwm[i]      = 0;
        s_dist[i]     = 0.0f;
        s_enc_dead[i] = 0U;
        s_enc_inv[i]  = 0U;
    }

    s_hand_on    = 0U;
    s_hand_speed = 0.0f;
}

void Fake_SetDisturbance(uint8_t Id, float CountsPerSec)
{
    if (Id < MOTOR_NUM)
    {
        s_dist[Id] = CountsPerSec;
    }
}

void Fake_SetHandSpeed(float CountsPerSec)
{
    s_hand_on    = 1U;
    s_hand_speed = CountsPerSec;
}

void Fake_StopHand(void)
{
    s_hand_on    = 0U;
    s_hand_speed = 0.0f;
}

void Fake_SetEncoderDead(uint8_t Id, uint8_t Dead)
{
    if (Id < MOTOR_NUM)
    {
        s_enc_dead[Id] = Dead;
    }
}

void Fake_SetEncoderInvert(uint8_t Id, uint8_t Inv)
{
    if (Id < MOTOR_NUM)
    {
        s_enc_inv[Id] = Inv;
    }
}

/* ---- bsp_motor.h 的假实现 ---- */

void Motor_Init(void)
{
    Fake_ResetPlant();
}


void Motor_SetPwm(uint8_t Id, int16_t Permille)
{
    if (Id < MOTOR_NUM)
    {
        s_pwm[Id] = Permille;
    }
}

int16_t Motor_GetPwm(uint8_t Id)
{
    return (Id < MOTOR_NUM) ? s_pwm[Id] : 0;
}

void Motor_Coast(uint8_t Id)
{
    Motor_SetPwm(Id, 0);
}

int32_t Motor_GetCount(uint8_t Id)
{
    return (Id < MOTOR_NUM) ? s_cnt[Id] : 0;
}

float Motor_GetSpeed(uint8_t Id)
{
    return (Id < MOTOR_NUM) ? s_spd[Id] : 0.0f;
}

void Motor_SetSpeedTau(float TauMs)
{
    (void)TauMs;    /* 假电机的滤波系数固定，这里不需要 */
}

void Motor_ZeroCount(uint8_t Id)
{
    if (Id < MOTOR_NUM)
    {
        s_cnt[Id]  = 0;
        s_last[Id] = 0;
        s_spd[Id]  = 0.0f;
    }
}

/**
  * @brief  推进一步物理 + 采样（等价于驱动里 1kHz 干的活）
  */
void Motor_Poll1ms(void)
{
    uint8_t i;

    for (i = 0U; i < MOTOR_NUM; i++)
    {
        float u = (float)s_pwm[i] / (float)MOTOR_PWM_MAX;   /* -1 ~ +1 */
        float target;

        if ((i == MOTOR_A) && (s_hand_on != 0U))
        {
            /* 手带着转：速度由手决定，PWM 不起作用（滑行） */
            s_w[i] = s_hand_speed;
        }
        else
        {
            if ((u > -PLANT_DEAD_DUTY) && (u < PLANT_DEAD_DUTY))
            {
                target = 0.0f;              /* 静摩擦：占空比太小，转不动 */
            }
            else
            {
                target = u * PLANT_MAX_SPEED;
            }

            target += s_dist[i];            /* 外加负载：把稳态速度拖偏 */

            s_w[i] += (target - s_w[i]) * (PLANT_DT / PLANT_TAU_S);
        }

        s_ang[i] += s_w[i] * PLANT_DT;

        if (s_enc_dead[i] == 0U)
        {
            int32_t c = (int32_t)floor((double)s_ang[i]);

            s_cnt[i] = (s_enc_inv[i] != 0U) ? (-c) : c;
        }

        /* 速度估计：和 bsp_motor.c 一样（量化增量 + 一阶低通，1ms/20ms = 0.05） */
        {
            int32_t d = s_cnt[i] - s_last[i];

            s_last[i] = s_cnt[i];
            s_spd[i] += 0.05f * (((float)d * 1000.0f) - s_spd[i]);
        }
    }
}

/*==============================================================================
 * 测试框架
 *============================================================================*/
static int g_pass = 0;
static int g_fail = 0;

static void Check(int Cond, const char *Name, double Got, double Want)
{
    if (Cond != 0)
    {
        g_pass++;
        printf("  [PASS] %-44s got=%10.3f want=%10.3f\n", Name, Got, Want);
    }
    else
    {
        g_fail++;
        printf("  [FAIL] %-44s got=%10.3f want=%10.3f\n", Name, Got, Want);
    }
}

#define CHECK_NEAR(Name, Got, Want, Tol)                            \
    do                                                              \
    {                                                               \
        double g_ = (double)(Got);                                  \
        double w_ = (double)(Want);                                 \
        Check(fabs(g_ - w_) <= (double)(Tol), Name, g_, w_);        \
    } while (0)

#define CHECK_TRUE(Name, Cond)                                      \
    do                                                              \
    {                                                               \
        int c_ = ((Cond) != 0) ? 1 : 0;                             \
        Check(c_, Name, (double)c_, 1.0);                           \
    } while (0)

/** @brief 跑 ms 毫秒（每毫秒一次控制中断） */
static void RunMs(int Ms)
{
    int i;

    for (i = 0; i < Ms; i++)
    {
        MotApp_ControlIsr();
    }
}

/** @brief 把一切恢复到"刚上电"：停、清零、假电机归零 */
static void ResetAll(void)
{
    MotApp_Stop();
    MotApp_Zero();
    Fake_ResetPlant();
}

/*==============================================================================
 * 1. PID 库本身
 *============================================================================*/

static void TestPidPositional(void)
{
    PidPos_t p;
    float    out;
    int      i;

    printf("\n[1] 位置式 PID\n");

    /* 纯 P：误差 3，Kp 2 -> 输出 6 */
    PidPos_Init(&p, 2.0f, 0.0f, 0.0f, -100.0f, 100.0f);
    out = PidPos_Update(&p, 3.0f);
    CHECK_NEAR("P only: Kp=2, e=3", out, 6.0, 1e-4);

    /* 输出限幅 */
    PidPos_Init(&p, 50.0f, 0.0f, 0.0f, -10.0f, 10.0f);
    out = PidPos_Update(&p, 3.0f);
    CHECK_NEAR("output clamp", out, 10.0, 1e-4);

    /* 纯 I：Ki=1，误差 1 走 10 拍 -> 积分项 10 */
    PidPos_Init(&p, 0.0f, 1.0f, 0.0f, -1000.0f, 1000.0f);
    for (i = 0; i < 10; i++)
    {
        out = PidPos_Update(&p, 1.0f);
    }
    CHECK_NEAR("I only: 10 steps of e=1", out, 10.0, 1e-4);

    /* 积分限幅：误差 100 一直推，Σe 被卡在 5 */
    PidPos_Init(&p, 0.0f, 1.0f, 0.0f, -1000.0f, 1000.0f);
    PidPos_SetIntLimit(&p, -5.0f, 5.0f);
    for (i = 0; i < 100; i++)
    {
        out = PidPos_Update(&p, 100.0f);
    }
    CHECK_NEAR("integral clamp", out, 5.0, 1e-4);

    /* 饱和不积分：输出已经顶到 10，误差还在同方向 -> 退饱和要快（一拍就下来） */
    PidPos_Init(&p, 1.0f, 1.0f, 0.0f, -10.0f, 10.0f);
    for (i = 0; i < 50; i++)
    {
        out = PidPos_Update(&p, 100.0f);
    }
    out = PidPos_Update(&p, -100.0f);       /* 误差反向：这一拍应该立刻变负 */
    CHECK_TRUE("anti-windup: reverses in 1 step", out < -10.0f + 1e-3f);

    /* 纯 D：误差从 0 跳到 1，Kd=2 -> 输出 2；下一拍误差不变 -> 0 */
    PidPos_Init(&p, 0.0f, 0.0f, 2.0f, -100.0f, 100.0f);
    (void)PidPos_Update(&p, 0.0f);
    out = PidPos_Update(&p, 1.0f);
    CHECK_NEAR("D only: step 0->1", out, 2.0, 1e-4);
    out = PidPos_Update(&p, 1.0f);
    CHECK_NEAR("D only: hold", out, 0.0, 1e-4);
}

static void TestPidIncremental(void)
{
    PidInc_t p;
    float    out;
    int      i;

    printf("\n[2] 增量式 PID\n");

    /* 纯 I：Ki=1，误差 1 走 5 拍 -> 累计 5 */
    PidInc_Init(&p, 0.0f, 1.0f, 0.0f, -1000.0f, 1000.0f);
    for (i = 0; i < 5; i++)
    {
        out = PidInc_Update(&p, 1.0f);
    }
    CHECK_NEAR("I only: 5 steps of e=1", out, 5.0, 1e-4);

    /* 纯 P：误差 0 -> 1，Kp=2 -> Δu=2（增量式是"变化量"起作用） */
    PidInc_Init(&p, 2.0f, 0.0f, 0.0f, -1000.0f, 1000.0f);
    (void)PidInc_Update(&p, 0.0f);
    out = PidInc_Update(&p, 1.0f);
    CHECK_NEAR("P only: e 0->1", out, 2.0, 1e-4);
    out = PidInc_Update(&p, 1.0f);          /* 误差不变 -> 增量 0 */
    CHECK_NEAR("P only: hold", out, 2.0, 1e-4);

    /* 斜率限制：DeltaMax=1，误差从 0 跳到 100 也只加 1 */
    PidInc_Init(&p, 10.0f, 0.0f, 0.0f, -1000.0f, 1000.0f);
    PidInc_SetDeltaMax(&p, 1.0f);
    (void)PidInc_Update(&p, 0.0f);
    out = PidInc_Update(&p, 100.0f);
    CHECK_NEAR("delta limit", out, 1.0, 1e-4);

    /* 输出限幅 */
    PidInc_Init(&p, 0.0f, 10.0f, 0.0f, -3.0f, 3.0f);
    for (i = 0; i < 50; i++)
    {
        out = PidInc_Update(&p, 1.0f);
    }
    CHECK_NEAR("output clamp", out, 3.0, 1e-4);

    /* NaN 输入不能污染状态 */
    PidInc_Init(&p, 1.0f, 0.1f, 0.0f, -1000.0f, 1000.0f);
    (void)PidInc_Update(&p, NAN);
    out = PidInc_Update(&p, 1.0f);
    CHECK_TRUE("NaN rejected", out == out);
}

/*==============================================================================
 * 2. M1 速度环（增量式 PID + 假电机）
 *============================================================================*/

static void TestSpeedLoop(void)
{
    const MotApp_Status_t *st;
    float spd_200;
    float spd_1000;
    float peak = 0.0f;
    int   i;

    printf("\n[3] 实验一：M1 速度环（MOT_APP_SPEED，M2 设 0）\n");

    ResetAll();
    MotApp_CfgM1Vel = 1200;
    MotApp_CfgM2Vel = 0;
    MotApp_StartSpeed();

    spd_200 = 0.0f;
    for (i = 0; i < 2000; i++)
    {
        MotApp_ControlIsr();

        if (fabsf((float)s_w[MOTOR_A]) > fabsf(peak))
        {
            peak = (float)s_w[MOTOR_A];
        }
        if (i == 199)
        {
            spd_200 = Motor_GetSpeed(MOTOR_A);
        }
    }
    spd_1000 = Motor_GetSpeed(MOTOR_A);
    st = MotApp_GetStatus();

    printf("      200ms 速度 = %8.1f，2000ms 速度 = %8.1f，峰值 = %8.1f，占空比 = %d‰\n",
           (double)spd_200, (double)spd_1000, (double)peak, (int)st->pwm1);

    CHECK_NEAR("steady speed (2s)", spd_1000, 1200.0, 24.0);     /* 2% 以内（速度估计本身有 ~1% 量化偏差） */
    CHECK_TRUE("reaches 80% within 200ms", spd_200 > 960.0f);
    CHECK_TRUE("overshoot < 25%", peak < 1500.0f);
    CHECK_TRUE("no fault", st->fault == 0U);
    CHECK_TRUE("PWM settled, not railed", (st->pwm1 > 350) && (st->pwm1 < 650));

    /* 反向：目标 -1200，应该稳定在 -1200 附近 */
    MotApp_CfgM1Vel = -1200;
    RunMs(1500);
    CHECK_NEAR("reverse speed", Motor_GetSpeed(MOTOR_A), -1200.0, 20.0);
}

/*==============================================================================
 * 3. M2 跟随 M1（位置式 PID 外环 + 增量式内环）
 *============================================================================*/

typedef struct
{
    float max_err;          /* 过程中最大误差(计数) */
    float rms_err;          /* 均方根误差(计数) */
    float final_err;        /* 结束时的误差 */
    int   big_swings;       /* |err| 超过 6 个计数还来回换号的次数（震荡指标） */
} FollowStat_t;

/**
  * @brief  跑一段"手转 M1"的曲线
  * @param  SpeedCountsPerSec 手给的目标转速
  * @param  HoldMs            匀速保持多久
  */
static FollowStat_t RunHandProfile(float SpeedCountsPerSec, int HoldMs)
{
    const MotApp_Status_t *st = MotApp_GetStatus();
    FollowStat_t stat;
    float sum2 = 0.0f;
    int   n = 0;
    int   i;
    int   last_sign = 0;

    stat.max_err    = 0.0f;
    stat.rms_err    = 0.0f;
    stat.final_err  = 0.0f;
    stat.big_swings = 0;

    /* 手加速（100ms 内线性升到目标转速） */
    for (i = 0; i < 100; i++)
    {
        float v = SpeedCountsPerSec * ((float)(i + 1) / 100.0f);
        float e;

        Fake_SetHandSpeed(v);
        MotApp_ControlIsr();

        e = (float)st->err2;
        if (fabsf(e) > stat.max_err) { stat.max_err = fabsf(e); }
        sum2 += e * e;
        n++;
    }

    /* 匀速保持：这里才统计"跟得准不准/震不震" */
    for (i = 0; i < HoldMs; i++)
    {
        float e;
        int   sgn;

        MotApp_ControlIsr();

        e = (float)st->err2;
        if (fabsf(e) > stat.max_err) { stat.max_err = fabsf(e); }
        sum2 += e * e;
        n++;

        sgn = (e > 6.0f) ? 1 : ((e < -6.0f) ? -1 : 0);
        if ((sgn != 0) && (last_sign != 0) && (sgn != last_sign))
        {
            stat.big_swings++;
        }
        if (sgn != 0)
        {
            last_sign = sgn;
        }
    }

    /* 停手：M1 停住，M2 应该稳稳停在同一角度 */
    Fake_StopHand();
    RunMs(800);

    stat.rms_err   = sqrtf(sum2 / (float)((n > 0) ? n : 1));
    stat.final_err = (float)(st->tgt2 - st->cnt2);

    return stat;
}

static void TestFollow(void)
{
    FollowStat_t s;
    const MotApp_Status_t *st;
    float hand_deg_per_sec;

    printf("\n[4] M2 跟随 M1（MOT_APP_FOLLOW）\n");

    ResetAll();
    MotApp_StartFollow();

    /* 260 counts/s ≈ 60°/s（1560 计数一圈） */
    hand_deg_per_sec = (260.0f * 360.0f) / 1560.0f;
    printf("      手转速度 %.0f counts/s ≈ %.0f°/s，保持 1.5s（约 90°）\n",
           (double)260.0, (double)hand_deg_per_sec);

    s = RunHandProfile(260.0f, 1500);

    st = MotApp_GetStatus();
    printf("      最大误差 %.1f 计数，RMS %.1f，结束时 %.1f，大摆动 %d 次\n",
           (double)s.max_err, (double)s.rms_err, (double)s.final_err, s.big_swings);

    CHECK_TRUE("max error < 25 counts (~5.8deg)", s.max_err < 25.0f);
    CHECK_TRUE("rms error < 12 counts", s.rms_err < 12.0f);
    CHECK_TRUE("settles within +-2 counts", fabsf(s.final_err) <= 2.0f);
    CHECK_TRUE("no big oscillation", s.big_swings <= 4);
    CHECK_TRUE("mode still FOLLOW", st->mode == MOT_APP_FOLLOW);
    CHECK_TRUE("no fault", st->fault == 0U);

    /* 反向再来一次：用手往回转，M2 也得跟回去 */
    s = RunHandProfile(-260.0f, 1200);
    printf("      反向：最大误差 %.1f，RMS %.1f，结束 %.1f\n",
           (double)s.max_err, (double)s.rms_err, (double)s.final_err);

    CHECK_TRUE("reverse: max error < 30 counts", s.max_err < 30.0f);
    CHECK_TRUE("reverse: settles within +-2 counts", fabsf(s.final_err) <= 2.0f);
}

/**
  * @brief  静态定位精度：手把 M1 一格一格地拨，最后两个轮子应该对齐
  */
static void TestFollowStatic(void)
{
    const MotApp_Status_t *st = MotApp_GetStatus();
    int k;

    printf("\n[5] 跟随的静态精度（一轮一圈，分 8 段拨）\n");

    ResetAll();
    MotApp_StartFollow();

    for (k = 0; k < 8; k++)
    {
        /* 手拨 45° ≈ 195 个计数，拨完停住 */
        Fake_SetHandSpeed(300.0f);
        RunMs(195 * 1000 / 300);
        Fake_StopHand();
        RunMs(400);
    }

    st = MotApp_GetStatus();
    printf("      M1=%ld 计数, M2=%ld 计数, 误差=%ld\n",
           (long)st->cnt1, (long)st->cnt2, (long)(st->tgt2 - st->cnt2));

    CHECK_TRUE("both tracks turned", st->cnt2 > 1400);
    CHECK_TRUE("static error <= 2 counts", (st->tgt2 - st->cnt2) <= 2 &&
                                          (st->tgt2 - st->cnt2) >= -2);
}

/*==============================================================================
 * 4. 慢速跟随 / 抗负载 / 增益鲁棒性
 *============================================================================*/

static void TestFollowSlow(void)
{
    FollowStat_t s;

    printf("\n[6] 慢速跟随（60 counts/s ≈ 14°/s，容易卡在齿隙/静摩擦里）\n");

    ResetAll();
    MotApp_StartFollow();

    s = RunHandProfile(60.0f, 2000);
    printf("      最大误差 %.1f，RMS %.1f，结束 %.1f，大摆动 %d 次\n",
           (double)s.max_err, (double)s.rms_err, (double)s.final_err, s.big_swings);

    CHECK_TRUE("slow: max error < 12 counts (~2.8deg)", s.max_err < 12.0f);
    CHECK_TRUE("slow: no stick-slip (swings <= 4)", s.big_swings <= 4);
    CHECK_TRUE("slow: settles within +-2 counts", fabsf(s.final_err) <= 2.0f);
}

static void TestDisturbance(void)
{
    const MotApp_Status_t *st = MotApp_GetStatus();
    float max_err = 0.0f;
    int   i;

    printf("\n[7] 抗负载：M2 被外加 200 counts/s 拖着走，看能不能回到目标\n");

    ResetAll();
    MotApp_StartFollow();
    RunMs(300);                         /* 先稳住 */

    Fake_SetDisturbance(MOTOR_B, -200.0f);   /* 相当于有人拽着 M2 往后转 */

    for (i = 0; i < 800; i++)
    {
        float e;

        MotApp_ControlIsr();
        e = (float)(st->tgt2 - st->cnt2);
        if (fabsf(e) > max_err)
        {
            max_err = fabsf(e);
        }
    }

    printf("      带负载时最大误差 %.1f 计数，占空比 %d‰\n",
           (double)max_err, (int)st->pwm2);

    CHECK_TRUE("disturbance: error < 20 counts", max_err < 20.0f);
    CHECK_TRUE("disturbance: PWM fights back", st->pwm2 > 30);

    Fake_SetDisturbance(MOTOR_B, 0.0f);      /* 松手 */
    RunMs(600);

    printf("      去掉负载后误差 = %ld 计数\n", (long)(st->tgt2 - st->cnt2));
    CHECK_TRUE("disturbance: recovers to +-2 counts",
               ((st->tgt2 - st->cnt2) <= 2) && ((st->tgt2 - st->cnt2) >= -2));
}

/**
  * @brief  跟随到位后必须真的"松掉"（残压 -> 抖 的回归测试）
  * @note   增量式速度环会保持上一次的占空比。如果位置环到位后只把指令给 0、
  *         不把内环输出清零，那点残压会一直推着轮子，一动就越界、再反向刹，
  *         现场表现就是"只在 Follow 模式里抖"。
  */
static void TestFollowStandstill(void)
{
    const MotApp_Status_t *st = MotApp_GetStatus();
    int  max_pwm = 0;
    long max_err = 0;
    int  i;

    printf("\n[13] 到位后松掉电机（Follow 抖动的回归）\n");

    ResetAll();
    MotApp_StartFollow();

    Fake_SetHandSpeed(300.0f);      /* 手转一段 */
    RunMs(800);
    Fake_StopHand();
    RunMs(1500);                    /* 等它收敛 */

    for (i = 0; i < 2000; i++)      /* 再盯 2 秒 */
    {
        int  p;
        long e;

        MotApp_ControlIsr();

        p = Motor_GetPwm(MOTOR_B);
        if (p < 0) { p = -p; }
        if (p > max_pwm) { max_pwm = p; }

        e = (long)(st->tgt2 - st->cnt2);
        if (e < 0) { e = -e; }
        if (e > max_err) { max_err = e; }
    }

    printf("      到位后 2s 内：max|M2 占空比| = %d‰，max|Err| = %ld 计数\n",
           max_pwm, max_err);

    CHECK_TRUE("no residual drive after settling", max_pwm <= 5);
    CHECK_TRUE("stays inside the deadband", max_err <= (long)MOT_APP_DEADBAND + 1);
}

/**
  * @brief  镜像跟随：Mirror=1 时 M2 计数应该跟着 -M1 走
  * @note   两个电机机械镜像安装、又想让两个标志"视觉上同向"转的时候用这个。
  *         假电机两边一样，所以这里只验证"目标取反"这件事本身对不对。
  */
static void TestFollowMirror(void)
{
    const MotApp_Status_t *st = MotApp_GetStatus();

    printf("\n[12] 镜像跟随（Mirror=1，M2 目标 = -M1 计数）\n");

    ResetAll();
    MotApp_CfgMirror = 1;
    MotApp_StartFollow();

    Fake_SetHandSpeed(300.0f);          /* 手转 M1 正向 */
    RunMs(1200);
    Fake_StopHand();
    RunMs(800);

    printf("      M1Cnt=%ld  M2Cnt=%ld  Err=%ld\n",
           (long)st->cnt1, (long)st->cnt2, (long)(st->tgt2 - st->cnt2));

    CHECK_TRUE("M1 turned positive", st->cnt1 > 200);
    CHECK_TRUE("M2 tracked the mirror (-M1)",
               ((st->cnt2 + st->cnt1) <= 3) && ((st->cnt2 + st->cnt1) >= -3));
    CHECK_TRUE("mirror: error small",
               ((st->tgt2 - st->cnt2) <= 2) && ((st->tgt2 - st->cnt2) >= -2));

    MotApp_CfgMirror = 0;               /* 还原，别影响后面的用例 */
}

/**
  * @brief  实验一：两路同时跑不同速度（新菜单的核心功能）
  * @note   这是"给 M1/M2 各设一个速度"的直接验证：两路目标不同、方向也可不同，
  *         各自的速度环不能互相干扰。
  */
static void TestSpeedBoth(void)
{
    const MotApp_Status_t *st = MotApp_GetStatus();

    printf("\n[11] 实验一：M1/M2 各设速度（+1200 / -800）\n");

    ResetAll();
    MotApp_CfgM1Vel = 1200;
    MotApp_CfgM2Vel = -800;
    MotApp_StartSpeed();
    RunMs(2000);

    printf("      M1Spd=%.1f (占空比 %d)   M2Spd=%.1f (占空比 %d)\n",
           (double)Motor_GetSpeed(MOTOR_A), (int)st->pwm1,
           (double)Motor_GetSpeed(MOTOR_B), (int)st->pwm2);

    CHECK_NEAR("M1 tracks +1200", Motor_GetSpeed(MOTOR_A), 1200.0, 40.0);
    CHECK_NEAR("M2 tracks -800", Motor_GetSpeed(MOTOR_B), -800.0, 40.0);
    CHECK_TRUE("both outputs in range",
               (st->pwm1 > 200) && (st->pwm1 < 800) &&
               (st->pwm2 < -100) && (st->pwm2 > -700));
    CHECK_TRUE("M2 really turns backwards", s_w[MOTOR_B] < -100.0f);
    CHECK_TRUE("no fault", st->fault == MOT_APP_FAULT_NONE);

    /* 只跑 M2（M1Set = 0），验证"另一路设 0 就基本刹住" */
    MotApp_CfgM1Vel = 0;
    MotApp_CfgM2Vel = 1200;
    RunMs(1500);

    printf("      改目标后：M1Spd=%.1f  M2Spd=%.1f\n",
           (double)Motor_GetSpeed(MOTOR_A), (double)Motor_GetSpeed(MOTOR_B));

    CHECK_NEAR("M1 held at 0", Motor_GetSpeed(MOTOR_A), 0.0, 60.0);
    CHECK_NEAR("M2 still at 1200", Motor_GetSpeed(MOTOR_B), 1200.0, 40.0);

    /* 方向反接：M2 会"越追越负" -> 方向保护停机 */
    ResetAll();
    Fake_SetEncoderInvert(MOTOR_B, 1U);
    MotApp_CfgM1Vel = 0;
    MotApp_CfgM2Vel = 1200;
    MotApp_StartSpeed();
    RunMs(800);

    printf("      反接：M2Spd=%.1f，占空比=%d，fault=%u\n",
           (double)Motor_GetSpeed(MOTOR_B), (int)st->pwm2, (unsigned)st->fault);

    CHECK_TRUE("inverted encoder caught (LOST)", st->fault == MOT_APP_FAULT_LOST);
    CHECK_TRUE("M2 output cut", st->pwm2 == 0);
}

/**
  * @brief  跑飞保护：M2 的"命令方向"和"编码器方向"接反时必须停机，不能飞车
  * @note   这正是上板最容易遇到的坑：一动 M1，M2 就疯转。没有这层保护的话，
  *         现象是轮子全速旋转、菜单还在正常刷新，很难判断是谁的错。
  */
static void TestRunawayProtection(void)
{
    const MotApp_Status_t *st = MotApp_GetStatus();
    FollowStat_t fs;

    printf("\n[10] 跑飞保护（把 M2 编码器方向反接，模拟接反）\n");

    ResetAll();
    Fake_SetEncoderInvert(MOTOR_B, 1U);     /* 模拟 M2 的 A/B 相或电机线接反 */
    MotApp_StartFollow();

    Fake_SetHandSpeed(200.0f);              /* 手转 M1：正反馈应该立刻放大误差 */
    RunMs(1500);
    Fake_StopHand();
    RunMs(200);

    printf("      mode=%u fault=%u pwm2=%d\n",
           (unsigned)st->mode, (unsigned)st->fault, (int)st->pwm2);

    CHECK_TRUE("runaway detected (LOST)", st->fault == MOT_APP_FAULT_LOST);
    CHECK_TRUE("mode forced to OFF", st->mode == MOT_APP_OFF);
    CHECK_NEAR("M2 output cut to 0", (double)st->pwm2, 0.0, 1.0);

    /* 把方向修好以后，应该又能正常跟随 */
    Fake_SetEncoderInvert(MOTOR_B, 0U);
    ResetAll();
    MotApp_StartFollow();

    fs = RunHandProfile(200.0f, 800);
    printf("      修好以后：最大误差 %.1f，结束 %.1f\n",
           (double)fs.max_err, (double)fs.final_err);

    CHECK_TRUE("recovers after fixing sign", fs.max_err < 25.0f);
}

/**
  * @brief  扫一遍位置环 Kp：默认值不能是"刚好卡在稳定边缘"的那种
  */
static void TestGainSweep(void)
{
    static const float kp_list[] = { 5.0f, 10.0f, 15.0f, 20.0f, 25.0f, 30.0f, 40.0f };
    float kp_save = MotApp_CfgPoKp;
    uint8_t ok = 0U;
    uint8_t i;

    printf("\n[8] 位置环 Kp 鲁棒性扫描（Ki=%.2f, FF=%.2f）\n",
           (double)MotApp_CfgPoKi, (double)MotApp_CfgFF);
    printf("      Kp      最大误差   RMS误差   大摆动\n");

    for (i = 0U; i < (uint8_t)(sizeof(kp_list) / sizeof(kp_list[0])); i++)
    {
        FollowStat_t s;

        ResetAll();
        MotApp_CfgPoKp = kp_list[i];
        MotApp_StartFollow();

        s = RunHandProfile(260.0f, 1500);

        printf("      %-6.1f  %8.1f  %8.1f  %6d\n",
               (double)kp_list[i], (double)s.max_err, (double)s.rms_err, s.big_swings);

        /* 稳定判据：误差有界、不来回震 */
        if ((s.max_err < 40.0f) && (s.big_swings <= 6))
        {
            ok++;
        }
    }

    MotApp_CfgPoKp = kp_save;

    /* 5 ~ 30 这一段（默认 25 在中间）必须都能用：
     * 实机上电机的转速常数和这套模型不完全一样，
     * 默认值只有在"前后都能调"的时候才敢用。 */
    CHECK_TRUE("Kp 5~30 all stay stable", ok >= 6U);
}

/**
  * @brief  前馈到底有没有用：同样的手转曲线，FF=0 和 FF=1 各跑一次
  */
static void TestFeedForward(void)
{
    float ff_save = MotApp_CfgFF;
    FollowStat_t with_ff;
    FollowStat_t without_ff;

    printf("\n[9] 速度前馈的作用（FF=0 vs FF=1）\n");

    MotApp_CfgFF = 0.0f;
    ResetAll();
    MotApp_StartFollow();
    without_ff = RunHandProfile(260.0f, 1500);

    MotApp_CfgFF = 1.0f;
    ResetAll();
    MotApp_StartFollow();
    with_ff = RunHandProfile(260.0f, 1500);

    printf("      FF=0: 最大误差 %.1f  RMS %.1f\n",
           (double)without_ff.max_err, (double)without_ff.rms_err);
    printf("      FF=1: 最大误差 %.1f  RMS %.1f\n",
           (double)with_ff.max_err, (double)with_ff.rms_err);

    CHECK_TRUE("feedforward reduces rms error", with_ff.rms_err < without_ff.rms_err);

    MotApp_CfgFF = ff_save;
}

/*==============================================================================
 * 5. 堵转保护
 *============================================================================*/

static void TestStall(void)
{
    const MotApp_Status_t *st;

    printf("\n[6] 堵转保护（编码器不计数 -> 200ms 内停机）\n");

    ResetAll();
    MotApp_CfgM1Vel = 1200;
    MotApp_StartSpeed();

    /* 编码器"坏了"：电机在转，但计数一直是 0 */
    Fake_SetEncoderDead(MOTOR_A, 1U);

    RunMs(600);

    st = MotApp_GetStatus();
    printf("      mode=%u fault=%u\n", (unsigned)st->mode, (unsigned)st->fault);

    CHECK_TRUE("fault raised", st->fault != 0U);
    CHECK_TRUE("mode forced to OFF", st->mode == MOT_APP_OFF);
    CHECK_NEAR("PWM back to 0", (double)st->pwm1, 0.0, 1.0);
}

/*==============================================================================
 * main
 *============================================================================*/
int main(void)
{
    printf("==== PID / motor_app 回归测试 ====\n");

    MotApp_Init();

    TestPidPositional();
    TestPidIncremental();
    TestSpeedLoop();
    TestFollow();
    TestFollowStatic();
    TestFollowSlow();
    TestDisturbance();
    TestGainSweep();
    TestFeedForward();
    TestFollowStandstill();
    TestFollowMirror();
    TestSpeedBoth();
    TestRunawayProtection();
    TestStall();

    printf("\n==== 结果：%d 通过，%d 失败 ====\n", g_pass, g_fail);

    return (g_fail == 0) ? 0 : 1;
}

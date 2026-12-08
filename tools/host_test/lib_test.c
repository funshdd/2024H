/**
  ******************************************************************************
  * @file    tools/host_test/lib_test.c
  * @brief   姿态解算库 / FireWater 组帧库的 PC 回归测试
  *
  *          这两个库**不依赖 STM32**，所以可以在 PC 上直接编译运行：
  *          用假数据验证"静态收敛 / 倾斜角 / 纯陀螺积分 / 坏数据拒绝 /
  *          零偏标定 / 组帧格式"，改算法后先跑这个，再上板。
  *
  *          编译运行（在仓库根目录）：
  *              gcc -std=c99 -Wall -Wextra -O2 \
  *                  -Isource/lib/attitude -Isource/lib/firewater \
  *                  tools/host_test/lib_test.c \
  *                  source/lib/attitude/attitude.c \
  *                  source/lib/firewater/firewater.c \
  *                  -lm -o tools/host_test/lib_test
  *              tools/host_test/lib_test
  ******************************************************************************
  */

#include <stdio.h>
#include <math.h>
#include <string.h>

#include "attitude.h"
#include "firewater.h"

#define PI_F            3.14159265358979f

/* 测试用采样率 */
#define TEST_HZ         100.0f
#define TEST_DT         (1.0f / TEST_HZ)

static int g_fail = 0;
static int g_pass = 0;

static void Check(int Cond, const char *Name, double Got, double Want)
{
    if (Cond != 0)
    {
        g_pass++;
        printf("  [PASS] %-40s got=%9.3f want=%9.3f\n", Name, Got, Want);
    }
    else
    {
        g_fail++;
        printf("  [FAIL] %-40s got=%9.3f want=%9.3f\n", Name, Got, Want);
    }
}

#define CHECK_NEAR(Name, Got, Want, Tol)                        \
    do                                                          \
    {                                                           \
        double g_ = (double)(Got);                              \
        double w_ = (double)(Want);                             \
        Check(fabs(g_ - w_) <= (double)(Tol), Name, g_, w_);    \
    } while (0)

#define CHECK_TRUE(Name, Cond)                                  \
    do                                                          \
    {                                                           \
        int c_ = ((Cond) != 0) ? 1 : 0;                         \
        Check(c_, Name, (double)c_, 1.0);                       \
    } while (0)

/** @brief 由 roll / pitch 生成"静止时加速度计应该读到"的重力方向(g) */
static void AccelFromRollPitch(float RollDeg, float PitchDeg, float a[3])
{
    float r = RollDeg * PI_F / 180.0f;
    float p = PitchDeg * PI_F / 180.0f;

    a[0] = -sinf(p);
    a[1] = sinf(r) * cosf(p);
    a[2] = cosf(r) * cosf(p);
}

/** @brief 跑若干步"静止在某个倾角" */
static void RunStatic(Att_t *Att, float RollDeg, float PitchDeg, float Seconds)
{
    float a[3];
    float g[3];
    int n = (int)(Seconds * TEST_HZ);
    int i;

    AccelFromRollPitch(RollDeg, PitchDeg, a);

    g[0] = 0.0f;
    g[1] = 0.0f;
    g[2] = 0.0f;

    for (i = 0; i < n; i++)
    {
        Att_Update(Att, g, a, TEST_DT);
    }
}

/** @brief 确定性伪随机（不依赖 rand()，每次结果一致） */
static uint32_t s_seed = 12345U;

static float Noise(float Amp)
{
    s_seed = (s_seed * 1103515245U) + 12345U;

    return ((((float)((s_seed >> 16) & 0x7FFFU) / 32767.0f) * 2.0f) - 1.0f) * Amp;
}

/*==============================================================================
 * 1. 初始状态
 *============================================================================*/
static void Test_Init(void)
{
    Att_t att;
    float e[3];
    float q[4];

    printf("\n[1] 初始化 / 复位\n");

    Att_Init(&att, 0);

    Att_GetEuler(&att, e);
    Att_GetQuat(&att, q);

    CHECK_NEAR("init roll",  e[0], 0.0f, 1e-6);
    CHECK_NEAR("init pitch", e[1], 0.0f, 1e-6);
    CHECK_NEAR("init yaw",   e[2], 0.0f, 1e-6);
    CHECK_NEAR("init q0",    q[0], 1.0f, 1e-6);
    CHECK_TRUE("init not valid (还没喂数据)", Att_IsValid(&att) == 0U);
}

/*==============================================================================
 * 2. 静止水平：角度必须一直是 0
 *============================================================================*/
static void Test_Level(void)
{
    Att_t att;
    float e[3];

    printf("\n[2] 静止水平 5s\n");

    Att_Init(&att, 0);
    RunStatic(&att, 0.0f, 0.0f, 5.0f);

    Att_GetEuler(&att, e);

    CHECK_NEAR("level roll",  e[0], 0.0f, 0.01f);
    CHECK_NEAR("level pitch", e[1], 0.0f, 0.01f);
    CHECK_NEAR("level yaw",   e[2], 0.0f, 0.01f);
    CHECK_TRUE("level valid", Att_IsValid(&att) != 0U);
    CHECK_TRUE("level 没有拒绝加速度", Att_GetRejected(&att) == 0U);
}

/*==============================================================================
 * 3. 倾斜收敛（Mahony / Madgwick 各一遍）
 *============================================================================*/
static void Test_Tilt(Att_Algo_t Algo, const char *Name)
{
    Att_t att;
    Att_Config_t cfg;
    float e[3];

    printf("\n[3] 倾斜收敛（%s）roll=30 pitch=-20\n", Name);

    Att_DefaultConfig(&cfg);
    cfg.algo = Algo;
    Att_Init(&att, &cfg);

    RunStatic(&att, 30.0f, -20.0f, 4.0f);
    Att_GetEuler(&att, e);

    CHECK_NEAR("tilt roll",  e[0],  30.0f, 0.5f);
    CHECK_NEAR("tilt pitch", e[1], -20.0f, 0.5f);
}

/*==============================================================================
 * 4. 纯陀螺积分：绕 Z 转 90°/s 一秒 -> yaw 90°
 *============================================================================*/
static void Test_YawIntegration(Att_Algo_t Algo, const char *Name, uint8_t UseAccel)
{
    Att_t att;
    Att_Config_t cfg;
    float a[3];
    float g[3];
    float e[3];
    int i;

    printf("\n[4] 纯陀螺积分（%s，%s）\n", Name,
           (UseAccel != 0U) ? "有加速度" : "无加速度");

    Att_DefaultConfig(&cfg);
    cfg.algo = Algo;
    Att_Init(&att, &cfg);

    AccelFromRollPitch(0.0f, 0.0f, a);

    if (UseAccel == 0U)
    {
        a[0] = 0.0f;
        a[1] = 0.0f;
        a[2] = 0.0f;
    }

    g[0] = 0.0f;
    g[1] = 0.0f;
    g[2] = 90.0f;

    for (i = 0; i < 100; i++)
    {
        Att_Update(&att, g, a, TEST_DT);
    }

    Att_GetEuler(&att, e);

    CHECK_NEAR("yaw after 90dps*1s", e[2], 90.0f, 1.0f);
    CHECK_NEAR("roll 保持 0", e[0], 0.0f, 0.5f);
    CHECK_NEAR("pitch 保持 0", e[1], 0.0f, 0.5f);
}

/*==============================================================================
 * 5. 加速度计拒绝：撞一下（3g）不能把姿态拉飞
 *============================================================================*/
static void Test_AccelReject(void)
{
    Att_t att;
    float a[3];
    float g[3];
    float e[3];
    uint32_t rejected_before;
    int i;

    printf("\n[5] 加速度计坏数据拒绝（3g 持续 1s）\n");

    Att_Init(&att, 0);
    RunStatic(&att, 30.0f, -20.0f, 8.0f);

    rejected_before = Att_GetRejected(&att);

    a[0] = 0.0f;
    a[1] = 0.0f;
    a[2] = 3.0f;                        /* 3g，明显不是重力 */
    g[0] = 0.0f;
    g[1] = 0.0f;
    g[2] = 0.0f;

    for (i = 0; i < 100; i++)
    {
        Att_Update(&att, g, a, TEST_DT);
    }

    Att_GetEuler(&att, e);

    CHECK_NEAR("roll 没被 3g 拉走",  e[0], 30.0f, 0.2f);
    CHECK_NEAR("pitch 没被 3g 拉走", e[1], -20.0f, 0.2f);
    CHECK_TRUE("拒绝计数增加", (Att_GetRejected(&att) - rejected_before) >= 99U);
}

/*==============================================================================
 * 6. 零偏标定
 *============================================================================*/
static void Test_Calibration(void)
{
    Att_t att;
    float g[3];
    float bias[3];
    uint8_t ok;
    int i;

    printf("\n[6] 陀螺零偏标定\n");

    Att_Init(&att, 0);

    /* 静止，但陀螺本身有 1 / -2 / 0.5 dps 的零偏 + 少量噪声 */
    Att_CalBegin(&att);

    for (i = 0; i < 200; i++)
    {
        g[0] = 1.0f + Noise(0.2f);
        g[1] = -2.0f + Noise(0.2f);
        g[2] = 0.5f + Noise(0.2f);
        Att_CalFeed(&att, g);
    }

    ok = Att_CalEnd(&att);
    Att_GetBias(&att, bias);

    CHECK_TRUE("标定成功", ok != 0U);
    CHECK_NEAR("bias x", bias[0], 1.0f, 0.1f);
    CHECK_NEAR("bias y", bias[1], -2.0f, 0.1f);
    CHECK_NEAR("bias z", bias[2], 0.5f, 0.1f);

    /* 板子在动（±30dps 晃）-> 必须拒绝，且不能改掉原来的零偏 */
    Att_CalBegin(&att);

    for (i = 0; i < 200; i++)
    {
        g[0] = 30.0f + Noise(5.0f);
        g[1] = 0.0f;
        g[2] = 0.0f;
        Att_CalFeed(&att, g);
    }

    ok = Att_CalEnd(&att);
    Att_GetBias(&att, bias);

    CHECK_TRUE("晃动时标定被拒绝", ok == 0U);
    CHECK_NEAR("被拒绝后 bias x 不变", bias[0], 1.0f, 0.1f);
    CHECK_TRUE("标定极差有记录", Att_CalGetSpread(&att) > 5.0f);
}

/*==============================================================================
 * 7. 输入体检：NaN 不能污染四元数
 *============================================================================*/
static void Test_NaN(void)
{
    Att_t att;
    float a[3];
    float e[3];
    float q[4];
    float g[3];
    float nan_value = (float)NAN;
    int i;
    int finite = 1;

    printf("\n[7] NAN / 离谱输入\n");

    Att_Init(&att, 0);

    a[0] = 0.0f;
    a[1] = 0.0f;
    a[2] = 1.0f;
    g[0] = 0.0f;
    g[1] = 0.0f;
    g[2] = 0.0f;

    Att_Update(&att, g, a, TEST_DT);

    /* 一次 NaN + 一次 1e9 dps */
    g[0] = nan_value;
    Att_Update(&att, g, a, TEST_DT);

    g[0] = 1.0e9f;
    Att_Update(&att, g, a, TEST_DT);

    g[0] = 0.0f;
    for (i = 0; i < 100; i++)
    {
        Att_Update(&att, g, a, TEST_DT);
    }

    Att_GetEuler(&att, e);
    Att_GetQuat(&att, q);

    finite = (int)(isfinite(e[0]) && isfinite(e[1]) && isfinite(e[2]) &&
                   isfinite(q[0]) && isfinite(q[1]) &&
                   isfinite(q[2]) && isfinite(q[3]));

    CHECK_TRUE("输出没有 NaN/Inf", finite != 0);
    CHECK_NEAR("roll 仍然水平", e[0], 0.0f, 0.5f);
    CHECK_NEAR("pitch 仍然水平", e[1], 0.0f, 0.5f);
    CHECK_NEAR("四元数模长 1", sqrtf((q[0] * q[0]) + (q[1] * q[1]) +
                                     (q[2] * q[2]) + (q[3] * q[3])), 1.0f, 1e-4);
}

/*==============================================================================
 * 8. 用加速度直接对齐
 *============================================================================*/
static void Test_ResetToAccel(void)
{
    Att_t att;
    float a[3];
    float e[3];

    printf("\n[8] 用加速度直接对齐 roll/pitch\n");

    Att_Init(&att, 0);
    AccelFromRollPitch(45.0f, 10.0f, a);
    Att_ResetToAccel(&att, a);
    Att_GetEuler(&att, e);

    CHECK_NEAR("立即 roll",  e[0], 45.0f, 0.01f);
    CHECK_NEAR("立即 pitch", e[1], 10.0f, 0.01f);
    CHECK_NEAR("立即 yaw",   e[2], 0.0f, 0.01f);
}

/*==============================================================================
 * 9. dt 变化：50Hz 喂 1 秒，yaw 还应该是 90°
 *============================================================================*/
static void Test_DtVaries(void)
{
    Att_t att;
    float a[3];
    float g[3];
    float e[3];
    int i;

    printf("\n[9] dt = 20ms（50Hz）积分\n");

    Att_Init(&att, 0);
    AccelFromRollPitch(0.0f, 0.0f, a);

    g[0] = 0.0f;
    g[1] = 0.0f;
    g[2] = 90.0f;

    for (i = 0; i < 50; i++)
    {
        Att_Update(&att, g, a, 0.02f);
    }

    Att_GetEuler(&att, e);
    CHECK_NEAR("yaw @50Hz", e[2], 90.0f, 1.0f);
}

/*==============================================================================
 * 10. 转动中跟随：陀螺积分 + 重力校正方向一致（不会互相打架）
 *============================================================================*/
static void Test_DynamicTilt(void)
{
    Att_t att;
    float a[3];
    float g[3];
    float e[3];
    int i;

    printf("\n[10] 转动中跟随（roll 90dps，加速度同步变化）\n");

    Att_Init(&att, 0);

    g[0] = 90.0f;
    g[1] = 0.0f;
    g[2] = 0.0f;

    for (i = 0; i < 100; i++)
    {
        AccelFromRollPitch((float)i * 0.9f, 0.0f, a);
        Att_Update(&att, g, a, TEST_DT);
    }

    Att_GetEuler(&att, e);

    /* 陀螺积分和重力校正同向 -> 1 秒转过 90°，误差只来自离散步进 */
    CHECK_NEAR("动态 roll", e[0], 90.0f, 3.0f);
    CHECK_NEAR("动态 pitch 不跑偏", e[1], 0.0f, 1.0f);
}

/*==============================================================================
 * 11. 调零（相对姿态）
 *============================================================================*/
static void Test_Zero(void)
{
    Att_t att;
    float a[3];
    float g[3];
    float e[3];
    float q[4];
    int i;

    printf("\n[11] 调零：当前姿态变 0,0,0，之后输出相对角\n");

    Att_Init(&att, 0);
    AccelFromRollPitch(0.0f, 0.0f, a);

    /* 先转 30° yaw（绝对 30°） */
    g[0] = 0.0f;
    g[1] = 0.0f;
    g[2] = 30.0f;

    for (i = 0; i < 100; i++)
    {
        Att_Update(&att, g, a, TEST_DT);
    }

    Att_GetEuler(&att, e);
    CHECK_NEAR("调零前 yaw 30", e[2], 30.0f, 1.0f);

    Att_Zero(&att);

    Att_GetEuler(&att, e);
    Att_GetQuat(&att, q);

    CHECK_TRUE("调零状态", Att_IsZeroed(&att) != 0U);
    CHECK_NEAR("调零后 roll 0", e[0], 0.0f, 0.01f);
    CHECK_NEAR("调零后 pitch 0", e[1], 0.0f, 0.01f);
    CHECK_NEAR("调零后 yaw 0", e[2], 0.0f, 0.01f);
    CHECK_NEAR("调零后四元数 q0", q[0], 1.0f, 1e-4);
    CHECK_NEAR("调零后四元数 q3", q[3], 0.0f, 1e-4);

    /* 相对调零再转 90° -> yaw 90 */
    g[2] = 90.0f;
    for (i = 0; i < 100; i++)
    {
        Att_Update(&att, g, a, TEST_DT);
    }

    Att_GetEuler(&att, e);
    CHECK_NEAR("相对 yaw 90", e[2], 90.0f, 1.0f);

    /* 取消调零 -> 回到绝对 120° */
    Att_ClearZero(&att);
    Att_GetEuler(&att, e);

    CHECK_TRUE("取消调零", Att_IsZeroed(&att) == 0U);
    CHECK_NEAR("恢复绝对 yaw 120", e[2], 120.0f, 2.0f);
}

/** @brief 在倾斜姿态下调零：之后绝对角继续跟重力，相对角从 0 开始 */
static void Test_ZeroTilt(void)
{
    Att_t att;
    float e[3];

    printf("\n[12] 倾斜状态下调零（纯 roll，避免六轴 yaw 不可观测的干扰）\n");

    Att_Init(&att, 0);
    RunStatic(&att, 30.0f, 0.0f, 8.0f);

    Att_GetEuler(&att, e);
    CHECK_NEAR("调零前 roll 30", e[0], 30.0f, 0.2f);
    CHECK_NEAR("调零前 pitch 0", e[1], 0.0f, 0.2f);

    Att_Zero(&att);

    Att_GetEuler(&att, e);
    CHECK_NEAR("调零后 roll 0", e[0], 0.0f, 0.01f);
    CHECK_NEAR("调零后 pitch 0", e[1], 0.0f, 0.01f);

    /* 绝对姿态再倾斜到 40°，相对角应该是 10° */
    RunStatic(&att, 40.0f, 0.0f, 3.0f);

    Att_GetEuler(&att, e);
    CHECK_NEAR("相对 roll 10", e[0], 10.0f, 0.3f);
    CHECK_NEAR("相对 pitch 0", e[1], 0.0f, 0.3f);

    Att_ClearZero(&att);
    Att_GetEuler(&att, e);
    CHECK_NEAR("恢复绝对 roll 40", e[0], 40.0f, 0.2f);
}

/*==============================================================================
 * 13. FireWater 组帧
 *============================================================================*/
static char s_sent[FW_MAX_LINE];
static int  s_sent_count = 0;

static uint8_t TestWrite(const char *Buf, uint16_t Len)
{
    if (Len >= (uint16_t)sizeof(s_sent))
    {
        return 0U;
    }

    memcpy(s_sent, Buf, Len);
    s_sent[Len] = '\0';
    s_sent_count++;

    return 1U;
}

static void Test_FireWater(void)
{
    char buf[FW_MAX_LINE];
    float v[4];
    uint16_t n;

    printf("\n[13] FireWater 组帧\n");

    v[0] = 1.234f;
    v[1] = -5.678f;
    v[2] = -0.001f;

    n = FW_FormatLine(buf, (uint16_t)sizeof(buf), v, 3U, 2U);

    CHECK_TRUE("返回长度正确", n == (uint16_t)strlen("1.23,-5.68,0.00\n"));
    CHECK_TRUE("格式 / 负零归零", strcmp(buf, "1.23,-5.68,0.00\n") == 0);

    /* 四元数：4 通道、3 位小数 */
    v[0] = 0.987f;
    v[1] = -0.123f;
    v[2] = 0.045f;
    v[3] = 0.012f;

    n = FW_FormatLine(buf, (uint16_t)sizeof(buf), v, 4U, 3U);
    CHECK_TRUE("四元数 4 通道格式",
               (n != 0U) && (strcmp(buf, "0.987,-0.123,0.045,0.012\n") == 0));

    v[0] = (float)NAN;
    v[1] = 1.0e12f;
    v[2] = 2.0f;

    n = FW_FormatLine(buf, (uint16_t)sizeof(buf), v, 3U, 2U);
    CHECK_TRUE("NaN/超范围归零", (n != 0U) && (strcmp(buf, "0.00,0.00,2.00\n") == 0));

    n = FW_FormatLine(buf, 6U, v, 3U, 2U);
    CHECK_TRUE("缓冲不够返回 0", n == 0U);

    n = FW_FormatLine(buf, (uint16_t)sizeof(buf), v, 0U, 2U);
    CHECK_TRUE("通道数 0 返回 0", n == 0U);

    v[0] = 1.0f;
    v[1] = 2.0f;
    v[2] = 3.0f;

    CHECK_TRUE("FW_SendLine 成功", FW_SendLine(TestWrite, v, 3U, 1U) != 0U);
    CHECK_TRUE("回调收到整帧", strcmp(s_sent, "1.0,2.0,3.0\n") == 0);
    CHECK_TRUE("回调只调一次", s_sent_count == 1);
    CHECK_TRUE("空回调返回 0", FW_SendLine(0, v, 3U, 1U) == 0U);
}

/*==============================================================================
 * main
 *============================================================================*/
int main(void)
{
    printf("=== lib/attitude + lib/firewater host test ===\n");

    Test_Init();
    Test_Level();
    Test_Tilt(ATT_ALGO_MAHONY, "Mahony");
    Test_Tilt(ATT_ALGO_MADGWICK, "Madgwick");
    Test_YawIntegration(ATT_ALGO_MAHONY, "Mahony", 1U);
    Test_YawIntegration(ATT_ALGO_MADGWICK, "Madgwick", 1U);
    Test_YawIntegration(ATT_ALGO_MAHONY, "Mahony", 0U);
    Test_AccelReject();
    Test_Calibration();
    Test_NaN();
    Test_ResetToAccel();
    Test_DtVaries();
    Test_DynamicTilt();
    Test_Zero();
    Test_ZeroTilt();
    Test_FireWater();

    printf("\n=== %d passed, %d failed ===\n", g_pass, g_fail);

    return (g_fail == 0) ? 0 : 1;
}

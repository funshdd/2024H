/**
  ******************************************************************************
  * @file    tools/host_test/bsp_test.c
  * @brief   bsp_attitude.c（BMI088 适配层）的 PC 测试
  *
  *          用假的 BMI088 / 假时钟驱动**真实的 bsp_attitude.c**，验证：
  *            - 100Hz 限速（同一毫秒重复调用不会多积分）
  *            - 上电第一帧加速度对齐
  *            - 只有陀螺 / 只有加速度的降级
  *            - 100Hz 下零偏标定：进度、成功、失败（板子在动）
  *
  *          编译运行（仓库根目录）：
  *              gcc -std=c99 -Wall -Wextra -O2 ^
  *                  -include tools/host_test/stub_hal.h ^
  *                  -Isource/bsp -Isource/cmsis -Isource/lib/attitude ^
  *                  tools/host_test/bsp_test.c ^
  *                  source/bsp/bsp_attitude.c ^
  *                  source/lib/attitude/attitude.c ^
  *                  -lm -o tools/host_test/bsp_test.exe
  *              tools/host_test/bsp_test.exe
  ******************************************************************************
  */

#include <stdio.h>
#include <math.h>
#include <string.h>

#include "bsp_attitude.h"

#define PI_F            3.14159265358979f

/*==============================================================================
 * 假硬件
 *============================================================================*/

static uint32_t        g_tick = 1000U;
static uint8_t         g_acc_ok = 1U;
static uint8_t         g_gyro_ok = 1U;
static BMI088_Scaled_t g_imu;

uint32_t BSP_Tick_Get(void)
{
    return g_tick;
}

void BMI088_ReadScaled(BMI088_Scaled_t *Out)
{
    if (Out != 0)
    {
        *Out = g_imu;
    }
}

uint8_t BMI088_AccelOk(void)
{
    return g_acc_ok;
}

uint8_t BMI088_GyroOk(void)
{
    return g_gyro_ok;
}

/*==============================================================================
 * 测试工具
 *============================================================================*/

static int g_pass = 0;
static int g_fail = 0;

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

#define NEAR(Name, Got, Want, Tol)                              \
    do                                                          \
    {                                                           \
        double g_ = (double)(Got);                              \
        double w_ = (double)(Want);                             \
        Check(fabs(g_ - w_) <= (double)(Tol), Name, g_, w_);    \
    } while (0)

#define TRUE_(Name, Cond)                                       \
    do                                                          \
    {                                                           \
        int c_ = ((Cond) != 0) ? 1 : 0;                         \
        Check(c_, Name, (double)c_, 1.0);                       \
    } while (0)

/** @brief 重置假硬件 + 解算器 */
static void ResetAll(void)
{
    (void)memset(&g_imu, 0, sizeof(g_imu));

    g_imu.acc_z = 1.0f;                 /* 默认水平 */
    g_acc_ok = 1U;
    g_gyro_ok = 1U;

    BSP_Att_Init();
}

/** @brief 推进 N 个采样周期（每步 10ms） */
static void RunSteps(int Count)
{
    int i;

    for (i = 0; i < Count; i++)
    {
        g_tick += BSP_ATT_SAMPLE_MS;
        BSP_Att_Task();
    }
}

/** @brief 由 roll/pitch 生成重力方向（g） */
static void SetAccelRollPitch(float RollDeg, float PitchDeg)
{
    float r = RollDeg * PI_F / 180.0f;
    float p = PitchDeg * PI_F / 180.0f;

    g_imu.acc_x = -sinf(p);
    g_imu.acc_y = sinf(r) * cosf(p);
    g_imu.acc_z = cosf(r) * cosf(p);
}

/*==============================================================================
 * 1. 100Hz 限速
 *============================================================================*/
static void Test_RateLimit(void)
{
    const BSP_Att_Status_t *st;
    float e[3];
    int i;

    printf("\n[1] 100Hz 限速（同一毫秒重复调用只算一次）\n");

    ResetAll();

    g_imu.gyro_z = 90.0f;

    g_tick += BSP_ATT_SAMPLE_MS;
    BSP_Att_Task();                     /* 第一次：dt = 10ms -> yaw 约 0.9° */

    for (i = 0; i < 5; i++)
    {
        BSP_Att_Task();                 /* 同一毫秒，应该被限速挡住 */
    }

    BSP_Att_GetEuler(e);

    NEAR("yaw 只积分了 10ms", e[2], 0.9f, 0.2f);

    st = BSP_Att_GetStatus();
    NEAR("sample_hz", st->sample_hz, 100.0f, 1.0f);
}

/*==============================================================================
 * 2. 静止水平 + 上电对齐
 *============================================================================*/
static void Test_LevelPrime(void)
{
    const BSP_Att_Status_t *st;
    float e[3];

    printf("\n[2] 静止水平 / 第一帧加速度对齐\n");

    ResetAll();
    RunSteps(200);

    BSP_Att_GetEuler(e);
    st = BSP_Att_GetStatus();

    NEAR("roll", e[0], 0.0f, 0.05f);
    NEAR("pitch", e[1], 0.0f, 0.05f);
    NEAR("yaw", e[2], 0.0f, 0.05f);

    TRUE_("valid", st->valid != 0U);
    TRUE_("acc_ok", st->acc_ok != 0U);
    TRUE_("gyro_ok", st->gyro_ok != 0U);
    NEAR("cal_result 还没标定", (double)st->cal_result, 0.0, 0.0);
}

/*==============================================================================
 * 3. 倾斜（第一帧就对齐，不用等收敛）
 *============================================================================*/
static void Test_TiltPrime(void)
{
    float e[3];

    printf("\n[3] 倾斜 30/-20：上电第一帧就对齐\n");

    ResetAll();
    SetAccelRollPitch(30.0f, -20.0f);

    RunSteps(1);                        /* 只喂一帧 */

    BSP_Att_GetEuler(e);

    NEAR("roll 立即", e[0], 30.0f, 0.5f);
    NEAR("pitch 立即", e[1], -20.0f, 0.5f);
}

/*==============================================================================
 * 4. 只有陀螺 / 只有加速度
 *============================================================================*/
static void Test_Degrade(void)
{
    const BSP_Att_Status_t *st;
    float e[3];

    printf("\n[4] 降级：只有陀螺 / 只有加速度 / 都没有\n");

    /* --- 只有陀螺：yaw 积分正常 --- */
    ResetAll();
    g_acc_ok = 0U;
    g_gyro_ok = 1U;
    g_imu.gyro_z = 90.0f;

    RunSteps(100);

    BSP_Att_GetEuler(e);
    st = BSP_Att_GetStatus();

    NEAR("只有陀螺 yaw", e[2], 90.0f, 1.0f);
    TRUE_("只有陀螺 valid", st->valid != 0U);
    TRUE_("acc_ok = 0", st->acc_ok == 0U);

    /* --- 只有加速度：倾角正确，yaw 保持 0 --- */
    ResetAll();
    g_acc_ok = 1U;
    g_gyro_ok = 0U;
    SetAccelRollPitch(25.0f, 10.0f);

    RunSteps(200);

    BSP_Att_GetEuler(e);
    st = BSP_Att_GetStatus();

    NEAR("只有加速度 roll", e[0], 25.0f, 0.5f);
    NEAR("只有加速度 pitch", e[1], 10.0f, 0.5f);
    NEAR("只有加速度 yaw", e[2], 0.0f, 0.1f);
    TRUE_("只有加速度 valid", st->valid != 0U);

    /* --- 都没有：valid 必须为 0 --- */
    ResetAll();
    g_acc_ok = 0U;
    g_gyro_ok = 0U;

    RunSteps(50);

    st = BSP_Att_GetStatus();
    TRUE_("没有 IMU 时 valid = 0", st->valid == 0U);
}

/*==============================================================================
 * 5. 零偏标定：成功 + 进度
 *============================================================================*/
static void Test_CalOk(void)
{
    const BSP_Att_Status_t *st;

    printf("\n[5] 零偏标定（静止，1/-2/0.5 dps）\n");

    ResetAll();

    g_imu.gyro_x = 1.0f;
    g_imu.gyro_y = -2.0f;
    g_imu.gyro_z = 0.5f;

    TRUE_("CalStart 返回 1", BSP_Att_CalStart() != 0U);

    RunSteps((int)BSP_ATT_CAL_SAMPLES / 2);

    st = BSP_Att_GetStatus();
    TRUE_("标定中 cal_running", st->cal_running != 0U);
    NEAR("进度约 50%", (double)st->cal_percent, 50.0, 2.0);

    RunSteps((int)BSP_ATT_CAL_SAMPLES / 2);

    st = BSP_Att_GetStatus();

    TRUE_("标定结束 cal_running = 0", st->cal_running == 0U);
    TRUE_("cal_result = 1", st->cal_result == 1U);
    NEAR("bias x", st->bias[0], 1.0f, 0.05f);
    NEAR("bias y", st->bias[1], -2.0f, 0.05f);
    NEAR("bias z", st->bias[2], 0.5f, 0.05f);
}

/*==============================================================================
 * 6. 零偏标定：板子在动 -> 拒绝，保留原零偏
 *============================================================================*/
static void Test_CalReject(void)
{
    const BSP_Att_Status_t *st;
    int i;

    printf("\n[6] 零偏标定（板子在动 -> 必须拒绝）\n");

    ResetAll();

    /* 先成功标定一次，拿到 1/-2/0.5 的零偏 */
    g_imu.gyro_x = 1.0f;
    g_imu.gyro_y = -2.0f;
    g_imu.gyro_z = 0.5f;

    (void)BSP_Att_CalStart();
    RunSteps((int)BSP_ATT_CAL_SAMPLES);

    /* 再标一次，但这次在晃 */
    (void)BSP_Att_CalStart();

    for (i = 0; i < (int)BSP_ATT_CAL_SAMPLES; i++)
    {
        /* 30 ± 5 dps 来回摆 */
        g_imu.gyro_x = 30.0f + (((i % 2) == 0) ? 5.0f : -5.0f);
        g_tick += BSP_ATT_SAMPLE_MS;
        BSP_Att_Task();
    }

    st = BSP_Att_GetStatus();

    TRUE_("晃动时 cal_result = 2", st->cal_result == 2U);
    NEAR("旧零偏保留", st->bias[0], 1.0f, 0.05f);
}

/*==============================================================================
 * 7. 没有陀螺时不允许标定
 *============================================================================*/
static void Test_CalNoGyro(void)
{
    printf("\n[7] 陀螺不通时 CalStart 必须返回 0\n");

    ResetAll();
    g_gyro_ok = 0U;

    TRUE_("CalStart 返回 0", BSP_Att_CalStart() == 0U);
}

/*==============================================================================
 * 8. 调零 / 取消调零
 *============================================================================*/
static void Test_Zero(void)
{
    const BSP_Att_Status_t *st;
    float e[3];
    float q[4];

    printf("\n[8] 调零：当前姿态变 0,0,0，ClearZero 恢复绝对角\n");

    ResetAll();
    SetAccelRollPitch(30.0f, -20.0f);

    RunSteps(200);
    BSP_Att_GetEuler(e);

    NEAR("调零前 roll 30", e[0], 30.0f, 0.2f);
    NEAR("调零前 pitch -20", e[1], -20.0f, 0.2f);

    BSP_Att_Zero();

    st = BSP_Att_GetStatus();

    NEAR("调零后 roll 0", st->euler[0], 0.0f, 0.01f);
    NEAR("调零后 pitch 0", st->euler[1], 0.0f, 0.01f);
    NEAR("调零后 yaw 0", st->euler[2], 0.0f, 0.01f);
    TRUE_("状态 zeroed = 1", st->zeroed != 0U);

    BSP_Att_GetQuat(q);
    NEAR("调零后 q0 1", q[0], 1.0f, 1e-4);
    NEAR("调零后 q1 0", q[1], 0.0f, 1e-4);
    NEAR("调零后 q2 0", q[2], 0.0f, 1e-4);
    NEAR("调零后 q3 0", q[3], 0.0f, 1e-4);

    /* 继续跑：相对角仍然是 0（绝对角也没变） */
    RunSteps(50);

    st = BSP_Att_GetStatus();
    NEAR("保持姿态时相对 roll 0", st->euler[0], 0.0f, 0.2f);
    TRUE_("zeroed 保持", st->zeroed != 0U);

    BSP_Att_ClearZero();

    st = BSP_Att_GetStatus();

    NEAR("恢复绝对 roll 30", st->euler[0], 30.0f, 0.2f);
    TRUE_("状态 zeroed = 0", st->zeroed == 0U);
}

/*==============================================================================
 * main
 *============================================================================*/
int main(void)
{
    printf("=== bsp_attitude (BMI088 adapter) host test ===\n");

    Test_RateLimit();
    Test_LevelPrime();
    Test_TiltPrime();
    Test_Degrade();
    Test_CalOk();
    Test_CalReject();
    Test_CalNoGyro();
    Test_Zero();

    printf("\n=== %d passed, %d failed ===\n", g_pass, g_fail);

    return (g_fail == 0) ? 0 : 1;
}

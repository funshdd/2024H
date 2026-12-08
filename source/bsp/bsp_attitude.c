/**
  ******************************************************************************
  * @file    bsp/bsp_attitude.c
  * @brief   姿态解算适配层：BMI088 -> lib/attitude
  *
  *          这一层只做四件事：
  *            1. 按 100Hz 读 BMI088（软件 SPI，一次约 0.5ms）；
  *            2. 把芯片轴按 BSP_ATT_MOUNT 映射到机体轴；
  *            3. 第一帧有效加速度直接对齐 roll/pitch（省掉上电等 1 秒）；
  *            4. 陀螺零偏标定的状态机（不阻塞主循环、进度可显示）。
  *
  *          算法、滤波、四元数、欧拉角全在 lib/attitude 里，
  *          那边一行 BMI088 的代码都没有 —— 换传感器只改本文件。
  ******************************************************************************
  */

#include "bsp_attitude.h"

#include "attitude.h"
#include "bsp_bmi088.h"
#include "bsp_clock.h"

#include <string.h>

/** @brief 加速度有效范围（g²）：0.5g ~ 2.5g，用来判断"这帧能不能拿去对齐" */
#define BSP_ATT_ACC_MIN2        0.25f
#define BSP_ATT_ACC_MAX2        6.25f

/** @brief 单次补算的上限(s)：主循环被卡住时不要一次补几百毫秒 */
#define BSP_ATT_DT_MAX          0.050f

/*==============================================================================
 * 内部状态
 *============================================================================*/

static Att_t               s_att;
static BSP_Att_Status_t    s_st;

static uint32_t s_last_tick = 0U;
static uint8_t  s_inited    = 0U;
static uint8_t  s_primed    = 0U;       /* 1 = 已经用加速度对齐过 roll/pitch */
static uint8_t  s_cal_run   = 0U;       /* 1 = 标定进行中 */
static uint16_t s_cal_n     = 0U;

/*==============================================================================
 * 安装方向映射
 *============================================================================*/

/**
  * @brief 芯片轴 -> 机体轴：Out = R_cb * In
  * @note  几种常见装法都是"绕某轴 ±90/180°"，所以用预设而不是 3x3 矩阵，
  *        改起来不容易写错。符号不对就把对应那行取反。
  */
static void Bsp_Att_Map(const float In[3], float Out[3])
{
#if (BSP_ATT_MOUNT == BSP_ATT_MOUNT_Z90)
    /* 绕 Z +90°：芯片 X -> 机体 Y，芯片 Y -> 机体 -X */
    Out[0] = -In[1];
    Out[1] = In[0];
    Out[2] = In[2];
#elif (BSP_ATT_MOUNT == BSP_ATT_MOUNT_FLIP_Z)
    /* 绕 X 180°：Z 朝下（倒装） */
    Out[0] = In[0];
    Out[1] = -In[1];
    Out[2] = -In[2];
#elif (BSP_ATT_MOUNT == BSP_ATT_MOUNT_X_UP)
    /* 立装：芯片 X 朝上（机体 +Z），芯片 Z 指向机体 -X */
    Out[0] = -In[2];
    Out[1] = In[1];
    Out[2] = In[0];
#else
    Out[0] = In[0];
    Out[1] = In[1];
    Out[2] = In[2];
#endif
}

/** @brief 取消正在进行的标定（传感器掉线 / 重新初始化时用） */
static void Bsp_Att_CalAbort(void)
{
    if (s_cal_run != 0U)
    {
        (void)Att_CalEnd(&s_att);       /* 清掉库里的标定状态 */

        s_cal_run = 0U;
        s_cal_n = 0U;

        s_st.cal_running = 0U;
        s_st.cal_result = 2U;           /* 当作失败：数据不完整 */
        s_st.cal_percent = 0U;
    }
}

/*==============================================================================
 * 对外接口
 *============================================================================*/

void BSP_Att_Init(void)
{
    Att_Config_t cfg;

    Att_DefaultConfig(&cfg);

#if (BSP_ATT_ALGO_MADGWICK != 0)
    cfg.algo = ATT_ALGO_MADGWICK;
#else
    cfg.algo = ATT_ALGO_MAHONY;
#endif

    Att_Init(&s_att, &cfg);

    (void)memset(&s_st, 0, sizeof(s_st));

    s_last_tick = BSP_Tick_Get();
    s_inited    = 1U;
    s_primed    = 0U;
    s_cal_run   = 0U;
    s_cal_n     = 0U;
}

void BSP_Att_Reset(void)
{
    Att_Reset(&s_att);

    s_primed = 0U;

    Bsp_Att_CalAbort();

    s_st.valid = 0U;
    s_st.zeroed = 0U;
}

void BSP_Att_Zero(void)
{
    Att_Zero(&s_att);

    /* 立即刷新输出：菜单/上位机下一帧就能看到 0,0,0，不用等 10ms */
    Att_GetEuler(&s_att, s_st.euler);
    s_st.zeroed = 1U;
}

void BSP_Att_ClearZero(void)
{
    Att_ClearZero(&s_att);

    Att_GetEuler(&s_att, s_st.euler);
    s_st.zeroed = 0U;
}

uint8_t BSP_Att_CalStart(void)
{
    if (s_inited == 0U)
    {
        return 0U;
    }

    if (BMI088_GyroOk() == 0U)
    {
        return 0U;                      /* 没有陀螺仪，没什么可标 */
    }

    if (s_cal_run != 0U)
    {
        return 1U;                      /* 已经在标了，当作成功（不重复清零） */
    }

    Att_CalBegin(&s_att);

    s_cal_run = 1U;
    s_cal_n = 0U;

    s_st.cal_running = 1U;
    s_st.cal_result = 0U;
    s_st.cal_percent = 0U;

    return 1U;
}

void BSP_Att_Task(void)
{
    BMI088_Scaled_t imu;
    float g[3];
    float a[3];
    float gm[3];
    float am[3];
    float dt;
    float hz;
    uint32_t now;
    uint32_t elapsed;
    uint8_t acc_ok;
    uint8_t gyro_ok;

    if (s_inited == 0U)
    {
        return;
    }

    now = BSP_Tick_Get();
    elapsed = (uint32_t)(now - s_last_tick);

    if (elapsed < BSP_ATT_SAMPLE_MS)
    {
        return;
    }
    s_last_tick = now;

    dt = (float)elapsed * 0.001f;
    if (dt > BSP_ATT_DT_MAX)
    {
        dt = BSP_ATT_DT_MAX;
    }

    acc_ok = BMI088_AccelOk();
    gyro_ok = BMI088_GyroOk();

    s_st.acc_ok = acc_ok;
    s_st.gyro_ok = gyro_ok;

    if ((acc_ok == 0U) && (gyro_ok == 0U))
    {
        /* 两颗都不通：没有可信输入，清掉有效标志，别让菜单显示旧值 */
        s_st.valid = 0U;
        Bsp_Att_CalAbort();
        return;
    }

    if ((gyro_ok == 0U) && (s_cal_run != 0U))
    {
        Bsp_Att_CalAbort();             /* 标定中途陀螺掉了 */
    }

    BMI088_ReadScaled(&imu);

    g[0] = imu.gyro_x;
    g[1] = imu.gyro_y;
    g[2] = imu.gyro_z;

    a[0] = imu.acc_x;
    a[1] = imu.acc_y;
    a[2] = imu.acc_z;

    Bsp_Att_Map(g, gm);
    Bsp_Att_Map(a, am);

    if (gyro_ok == 0U)
    {
        gm[0] = 0.0f;
        gm[1] = 0.0f;
        gm[2] = 0.0f;
    }

    if (acc_ok == 0U)
    {
        am[0] = 0.0f;
        am[1] = 0.0f;
        am[2] = 0.0f;
    }
    else if (s_primed == 0U)
    {
        /* 第一帧重力方向直接用：省掉"上电后要等 1 秒才收敛到水平" */
        float an2 = (am[0] * am[0]) + (am[1] * am[1]) + (am[2] * am[2]);

        if ((an2 > BSP_ATT_ACC_MIN2) && (an2 < BSP_ATT_ACC_MAX2))
        {
            Att_ResetToAccel(&s_att, am);
            s_primed = 1U;
        }
    }

    Att_Update(&s_att, gm, am, dt);

    Att_GetEuler(&s_att, s_st.euler);
    Att_GetBias(&s_att, s_st.bias);

    s_st.valid = Att_IsValid(&s_att);
    s_st.zeroed = Att_IsZeroed(&s_att);

    /* 实际频率：一阶平滑，只用于显示/诊断 */
    hz = 1.0f / dt;
    if (s_st.sample_hz <= 0.0f)
    {
        s_st.sample_hz = hz;
    }
    else
    {
        s_st.sample_hz += 0.1f * (hz - s_st.sample_hz);
    }

    /* ---- 零偏标定：喂样本、更新进度、到点判定 ---- */
    if (s_cal_run != 0U)
    {
        Att_CalFeed(&s_att, gm);

        s_cal_n++;
        s_st.cal_percent = (uint8_t)(((uint32_t)s_cal_n * 100U) /
                                     (uint32_t)BSP_ATT_CAL_SAMPLES);

        if (s_cal_n >= BSP_ATT_CAL_SAMPLES)
        {
            s_st.cal_result = (Att_CalEnd(&s_att) != 0U) ? 1U : 2U;

            s_cal_run = 0U;
            s_cal_n = 0U;

            s_st.cal_running = 0U;
            s_st.cal_percent = 100U;

            Att_GetBias(&s_att, s_st.bias);
        }
    }
}

void BSP_Att_GetEuler(float euler_deg[3])
{
    if (euler_deg == 0)
    {
        return;
    }

    euler_deg[0] = s_st.euler[0];
    euler_deg[1] = s_st.euler[1];
    euler_deg[2] = s_st.euler[2];
}

void BSP_Att_GetQuat(float q[4])
{
    Att_GetQuat(&s_att, q);
}

const BSP_Att_Status_t *BSP_Att_GetStatus(void)
{
    return &s_st;
}

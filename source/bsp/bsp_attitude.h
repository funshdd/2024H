/**
  ******************************************************************************
  * @file    bsp/bsp_attitude.h
  * @brief   姿态解算适配层：把 BMI088 的数据喂给 lib/attitude（纯算法库）
  *
  *          ★ 分层（重要）：
  *
  *              lib/attitude       纯算法，不知道 BMI088 是什么，
  *                                 输入 = 角速度(dps) + 加速度(g) + dt
  *                                 （换 MPU6050/ICM20602 也能直接用）
  *
  *              bsp_attitude.c     本文件：**唯一**知道"数据从 BMI088 来"的地方
  *                                 - 100Hz 采样（BSP_Att_Task）
  *                                 - 芯片轴 -> 机体轴的安装方向映射
  *                                 - 上电用加速度快速对齐 roll/pitch
  *                                 - 零偏标定的状态机（不阻塞主循环）
  *
  *          所以"独立于 BMI088"落在 lib/attitude 这一层；
  *          以后换传感器，只改本文件的采样部分，算法和上层菜单都不用动。
  *
  *          用法（main.c）：
  *
  *              AppDevicesInitOnce() 里：BSP_Att_Init();
  *              while (1) 里：           BSP_Att_Task();   // 内部 100Hz 限速
  *
  *              float euler[3];
  *              BSP_Att_GetEuler(euler);      // roll / pitch / yaw（度）
  *
  *              菜单"标定"动作 -> BSP_Att_CalStart()（非阻塞，2 秒后出结果）
  ******************************************************************************
  */

#ifndef __BSP_ATTITUDE_H
#define __BSP_ATTITUDE_H

#include "stm32f4xx.h"

/** @brief 解算周期(ms)：10ms = 100Hz，和 lib/attitude 的默认参数配套 */
#define BSP_ATT_SAMPLE_MS       10U

/** @brief 零偏标定样本数：100Hz 下 200 个 = 2 秒 */
#define BSP_ATT_CAL_SAMPLES     200U

/*==============================================================================
 * 安装方向：芯片轴 -> 机体轴
 *
 *   out = R_cb * in，in 是芯片读数，out 是喂给算法的机体坐标。
 *   默认 0（芯片 X/Y/Z 就是机体 X/Y/Z）。整块板子在车上转了个方向就改这里。
 *
 *   验证方法：菜单 Devices -> BMI088 看 AccX/AccY/AccZ，把车头朝上/水平摆放，
 *   看哪一个轴是 +1g，再对照下面几个预设选一个；符号不对就把对应行取反。
 *============================================================================*/
#define BSP_ATT_MOUNT_IDENTITY  0   /* 芯片轴 = 机体轴 */
#define BSP_ATT_MOUNT_Z90       1   /* 芯片绕 Z 转 +90°：X<->Y */
#define BSP_ATT_MOUNT_FLIP_Z    2   /* 芯片 Z 朝下（倒装） */
#define BSP_ATT_MOUNT_X_UP      3   /* 立装：芯片 X 轴朝上 */

#ifndef BSP_ATT_MOUNT
#define BSP_ATT_MOUNT           BSP_ATT_MOUNT_IDENTITY
#endif

/**
  * @brief 融合算法：0 = Mahony（默认），1 = Madgwick
  * @note  也可以在 Keil 的 C/C++ -> Define 里加 BSP_ATT_ALGO_MADGWICK=1 切换，
  *        不用改代码。
  */
#ifndef BSP_ATT_ALGO_MADGWICK
#define BSP_ATT_ALGO_MADGWICK   0
#endif

/** @brief 解算状态（只读，指针指向模块内部变量） */
typedef struct
{
    float    euler[3];          /* roll / pitch / yaw（度） */
    float    bias[3];           /* 当前陀螺零偏（dps） */
    float    sample_hz;         /* 实际解算频率（平滑后） */
    uint8_t  valid;             /* 1 = 已经有解算结果 */
    uint8_t  acc_ok;            /* 1 = 加速度计可用（BMI088 ID 校验通过） */
    uint8_t  gyro_ok;           /* 1 = 陀螺仪可用 */
    uint8_t  cal_running;       /* 1 = 正在标定 */
    uint8_t  cal_result;        /* 0 = 没标定过 / 1 = 上次成功 / 2 = 上次失败 */
    uint8_t  cal_percent;       /* 0~100，标定进度 */
    uint8_t  zeroed;            /* 1 = 已调零，输出的是相对角 */
} BSP_Att_Status_t;

/** @brief 初始化（清四元数、清零偏、等第一帧加速度再对齐 roll/pitch） */
void BSP_Att_Init(void);

/**
  * @brief  解算任务：主循环里一直调，内部按 BSP_ATT_SAMPLE_MS 限速
  * @note   读一次 BMI088（软件 SPI 约 0.5ms）-> 安装方向映射 -> 算法更新。
  *         加速度计或陀螺仪有一个能用就能出姿态；两个都不通时 valid = 0。
  */
void BSP_Att_Task(void);

/** @brief 姿态复位到水平（零偏保留） */
void BSP_Att_Reset(void);

/**
  * @brief  调零：把**当前姿态**当作参考，Roll/Pitch/Yaw 立刻变成 0
  * @note   用来消掉机械安装的倾斜/初始朝向；滤波器本身继续按绝对姿态运行，
  *         所以不影响零偏标定，也不会影响下次上电。
  *         再按一次调零只是换一个参考点；想恢复绝对角用 BSP_Att_ClearZero()。
  */
void BSP_Att_Zero(void);

/** @brief 取消调零，恢复绝对角（roll/pitch 对重力，yaw 对积分起点） */
void BSP_Att_ClearZero(void);

/**
  * @brief  开始陀螺零偏标定（非阻塞）
  * @retval 1 = 已开始；0 = 还没初始化或陀螺仪不通
  * @note   标定期间板子必须静止，进度看 BSP_Att_GetStatus()->cal_percent。
  *         结束后 cal_result：1 = 采用，2 = 板子在动、保留原零偏。
  */
uint8_t BSP_Att_CalStart(void);

/** @brief 取欧拉角（度） */
void BSP_Att_GetEuler(float euler_deg[3]);

/** @brief 取四元数 w,x,y,z */
void BSP_Att_GetQuat(float q[4]);

/** @brief 取状态（返回内部变量地址，不要改它） */
const BSP_Att_Status_t *BSP_Att_GetStatus(void);

#endif /* __BSP_ATTITUDE_H */

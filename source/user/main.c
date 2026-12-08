/**
  ******************************************************************************
  * @file    user/main.c
  * @brief   主程序 —— 板级 bring-up + 菜单 UI
  *
  *          结构：
  *              BSP 层   ：时钟 / 延时 / 节拍 / OLED / 按键 / 蜂鸣器 / 调试口
  *                          SPI2 / BMI088 / NRF24L01 / USART2 / BM16 / 姿态适配
  *              LIB 层   ：attitude（Mahony/Madgwick，独立于 BMI088）、
  *                          firewater（把 float 拼成上位机要的一行 CSV）
  *              UI  层   ：ui_menu（4 行菜单 + 滚动条 + 反白 + 动画 + 数据条）
  *              应用层   ：本文件，定义菜单树和各条目动作
  *
  *          操作：
  *              浏览    UP/DOWN 上下移动，OK 进入/执行/编辑，BACK 返回上级
  *              编辑    UP/DOWN 改数值，OK 保存退出，BACK 放弃退出
  *
  *          菜单树：
  *              Motor    -> Speed   （实验一：M1/M2 各设速度闭环，增量式 PID）
  *                              Status / M1Set / M2Set / Run / Stop
  *                              M1PWM / M2PWM / M1Spd / M1Out / M2Spd / M2Out
  *                              SpdKp / SpdKi / SpdKd / Zero / Loop / M1Raw / M2Raw
  *                          Follow  （实验二：位置式 PID，手转 M1 -> M2 跟随同角度）
  *                              Status / Start / Stop / Align / Mirror
  *                              Err / Tgt / M1Cnt / M2Cnt / M1Spd / M2Spd / Out
  *                              PosKp / PosKi / PosKd / FF / Zero
  *                          Stop
  *              Display  -> Contrast / TestPattern / Beep
  *              Devices  -> BMI088(Status..Temp) / NRF24 / BT(Status..Send)
  *              Attitude -> Status / Roll / Pitch / Yaw / Zero / ClearZero
  *                          / Calib / Send / SendQuat
  *              Beep / Test / Reset
  ******************************************************************************
  */

#include "stm32f4xx.h"

#include "bsp_clock.h"
#include "bsp_pinout.h"
#include "bsp_debug.h"
#include "bsp_oled.h"
#include "bsp_key.h"
#include "bsp_buzz.h"
#include "bsp_spi2.h"
#include "bsp_bmi088.h"
#include "bsp_nrf24.h"
#include "bsp_bm16.h"
#include "bsp_uart2.h"
#include "bsp_attitude.h"
#include "bsp_motor.h"          /* 只为了菜单里那个"直接读硬件计数器"的排障项 */

#include "motor_app.h"

#include "firewater.h"

#include "ui_menu.h"

#include <stdio.h>

/*------------------------------------------------------------------------------
 * 应用级开关
 *----------------------------------------------------------------------------*/

/**
  * @brief  开机是否"哔"一声
  *         0 = 不响（默认）：不响就不会接管 PA15，调试口一直可用
  *         1 = 响：上电立刻接管 PA15，之后 SWD 可能连不上（需要按复位下载）
  */
#ifndef APP_BEEP_ON_BOOT
#define APP_BEEP_ON_BOOT        0
#endif

/**
  * @brief  ★ 测试模式开关
  * @note   1 = 跑 user/main_test.c 里的"BMI088 + OLED 最小测试"
  *              （软件 SPI、扫 4 种模式，把菜单/蓝牙/NRF 全排除）
  *         0 = 正常运行本文件里的菜单程序
  *         也可以不改这里，直接在 Keil 的 C/C++ → Define 里加 APP_USE_IMU_TEST=1。
  */
#ifndef APP_USE_IMU_TEST
#define APP_USE_IMU_TEST        0
#endif

/** @brief 开机画面停留时间(ms) */
#define APP_SPLASH_MS           1200U

/*------------------------------------------------------------------------------
 * 蓝牙串口（BM16）参数
 *   发送格式：VOFA+ 的 FireWater 协议
 *       一行 ASCII、逗号分隔、'\n' 结尾，通道顺序固定：
 *           accX, accY, accZ, gyroX, gyroY, gyroZ
 *       上位机 VOFA+ 里协议选 FireWater、波特率与本文件一致，就能直接出波形。
 *----------------------------------------------------------------------------*/

/** @brief 模块波特率：BM16 出厂默认 9600；用 AT 指令改成 115200 后也改这里 */
#ifndef APP_BT_BAUD
#define APP_BT_BAUD             9600U
#endif

/**
  * @brief  FireWater 发送周期(ms)
  * @note   ★ 本板蓝牙是 **BLE**，带宽比有线串口紧得多：默认 MTU 20 字节一包、
  *         连接间隔几十 ms，实际有效吞吐大约 1~2 KB/s，而且包与包之间是"攒着发"。
  *         所以这里默认 100ms（10Hz）：一行约 40 字节 -> 400 B/s，余量足够。
  *         想更快先确认不丢包，再往 50ms 试；换回经典串口模块可以放到 50 甚至 20。
  */
#ifndef APP_BT_PERIOD_MS
#define APP_BT_PERIOD_MS        100U
#endif

/*------------------------------------------------------------------------------
 * 姿态解算 / 回传参数
 *   解算：bsp_attitude 内部固定 100Hz（BSP_ATT_SAMPLE_MS = 10ms）
 *   回传：一行 FireWater：
 *           roll,pitch,yaw\n        例： -12.34,5.67,89.01
 *   上位机 VOFA+：协议 FireWater、通道数 3、波特率与 APP_BT_BAUD 一致。
 *----------------------------------------------------------------------------*/

/**
  * @brief  姿态 FireWater 发送周期(ms)
  * @note   默认 50ms（20Hz）：3 通道一行约 25 字节 -> 500 B/s，
  *         9600 波特（960 B/s）下还留了一半余量。
  *         注意它和"IMU 原始数据流"**互斥**（见 AppAttToggleSend 的注释）。
  */
#ifndef APP_ATT_PERIOD_MS
#define APP_ATT_PERIOD_MS       50U
#endif

/** @brief 姿态流的三种状态（同一时间只能有一种） */
#define APP_ATT_OUT_NONE        0U      /* 不发 */
#define APP_ATT_OUT_EULER       1U      /* 3 通道：roll,pitch,yaw */
#define APP_ATT_OUT_QUAT        2U      /* 4 通道：q0,q1,q2,q3（w,x,y,z） */

#define COUNT_OF(a)             ((uint8_t)(sizeof(a) / sizeof((a)[0])))

/*------------------------------------------------------------------------------
 * 可编辑参数（菜单里改的就是这些变量）
 *
 *   电机参数不在这里：它们住在 motor_app.c（MotApp_Cfg*），
 *   因为 1kHz 控制中断每拍都要读，放在一起才不会出现"两份参数"。
 *----------------------------------------------------------------------------*/
static int32_t g_contrast    = 0xCF;    /* 0 ~ 255 */

/*------------------------------------------------------------------------------
 * 电机菜单的显示缓存
 *
 *   UI 的数据条只接受 int32_t* / float*，而运行状态在 motor_app 的结构体里，
 *   所以每 200ms（UI 刷新周期）抄一份过来。抄的时候数据在变没关系 —
 *   显示是给人看的，差一拍不影响判断。
 *----------------------------------------------------------------------------*/
static int32_t s_m1_cnt;                /* M1 计数 */
static int32_t s_m2_cnt;                /* M2 计数 */
static int32_t s_m_err;                 /* M2 位置误差(计数) */
static int32_t s_m_tgt;                 /* M2 目标位置(计数) */
static float   s_m1_spd;                /* M1 速度(counts/s) */
static float   s_m2_spd;                /* M2 速度(counts/s) */
static float   s_m_out;                 /* M2 占空比(%) */
static float   s_m1_out;                /* M1 占空比(%) —— 排障主要看这个 */
static int32_t s_m_loop;                /* 1kHz 中断计数/1000 = 秒 */
static int32_t s_m1_raw;                /* TIM4 硬件计数器原值（不经中断） */
static int32_t s_m2_raw;                /* TIM3 硬件计数器原值（不经中断） */

/** @brief 数据条刷新：把 motor_app 的状态抄到上面几个变量 */
static void AppMotorRefresh(void)
{
    const MotApp_Status_t *st = MotApp_GetStatus();

    s_m1_cnt  = st->cnt1;
    s_m2_cnt  = st->cnt2;
    s_m_err   = st->err2;
    s_m_tgt   = st->tgt2;
    s_m1_spd  = st->spd1;
    s_m2_spd  = st->spd2;
    s_m_out   = (float)st->pwm2 / 10.0f;    /* ‰ -> % */
    s_m1_out  = (float)st->pwm1 / 10.0f;
    s_m_loop  = (int32_t)(st->isr_cnt / 1000U);

    /* 这两个**直接读硬件计数器**，不经过 1kHz 中断、也不经过累计逻辑：
     * 手转电机时它变、上面 M1Cnt 不变 -> 中断/累计有问题；
     * 它也不变                        -> 根本没有脉冲，查编码器供电和 A/B 线。 */
    s_m1_raw = (int32_t)Motor_GetRawCounter(MOTOR_A);
    s_m2_raw = (int32_t)Motor_GetRawCounter(MOTOR_B);
}

/*------------------------------------------------------------------------------
 * 动作函数
 *----------------------------------------------------------------------------*/

/**
  * @brief 电机状态：OFF / RUN / FOLLOW / STALL / LOST
  * @note  STALL = 给力了编码器不动（堵转/没接/编码器没通）
  *        LOST  = 方向反了或跟随跑飞（保护已停机）
  */
static void AppMotorStatusText(char *Buf, uint8_t Size)
{
    const MotApp_Status_t *st = MotApp_GetStatus();

    if (st->fault == MOT_APP_FAULT_STALL)
    {
        (void)snprintf(Buf, Size, "STALL");     /* 按 Stop 清 */
    }
    else if (st->fault == MOT_APP_FAULT_LOST)
    {
        (void)snprintf(Buf, Size, "LOST");      /* 方向反了，见 M1PWM/M2PWM 自检 */
    }
    else if (st->mode == MOT_APP_SPEED)
    {
        (void)snprintf(Buf, Size, "RUN");
    }
    else if (st->mode == MOT_APP_FOLLOW)
    {
        (void)snprintf(Buf, Size, "FOLLOW");
    }
    else
    {
        (void)snprintf(Buf, Size, "OFF");
    }
}

/** @brief 实验一：两路各自按 M1Set / M2Set 闭环转（增量式 PID） */
static void AppMotorRunSpeed(void)
{
    MotApp_StartSpeed();
    Buzzer_BeepDefault(40U);
}

/** @brief M2 跟随 M1（位置式 PID + 速度内环），进入时自动对齐 */
static void AppMotorFollow(void)
{
    MotApp_StartFollow();
    Buzzer_BeepDefault(40U);
}

/** @brief 全部停止（两路滑行，M1 可以用手转；开环占空比一起清 0） */
static void AppMotorStop(void)
{
    MotApp_CfgM1Pwm = 0;
    MotApp_CfgM2Pwm = 0;
    MotApp_Stop();
    Buzzer_BeepDefault(30U);
}

/**
  * @brief  M1PWM / M2PWM 改完之后：自动切到手动（OFF）模式
  * @note   这两个开环占空比只在 OFF 模式下生效。以前在 M1Run / Follow 下改它们，
  *         电机纹丝不动、看起来就是"设置了没反应"。现在改完就自动切过去，
  *         用户不用先记得按一下 Stop。
  */
static void AppMotorPwmChanged(void)
{
    MotApp_Stop();                  /* 只停闭环，不动用户刚设的占空比 */
}

/** @brief 重新对齐：把当前相对位置定义为跟随起点 */
static void AppMotorAlign(void)
{
    MotApp_Align();
    Buzzer_BeepDefault(30U);
}

/**
  * @brief Mirror 改完：立刻重新对齐
  * @note  取反的瞬间目标会从 +cnt1 变成 -cnt1，不重新对齐的话 M2 会突然
  *        被要求转到另一边（误差一下子变成 2×cnt1）。对齐以后从"现在"
  *        重新开始，不会跳。
  */
static void AppMotorMirrorChanged(void)
{
    MotApp_Align();
}

/** @brief 编码器清零 */
static void AppMotorZero(void)
{
    MotApp_Zero();
    Buzzer_BeepDefault(30U);
}

/** @brief 对比度生效 */
static void AppContrast(void)
{
    OLED_SetContrast((uint8_t)g_contrast);
}

/** @brief 响一声 */
static void AppBeep(void)
{
    Buzzer_BeepDefault(150U);
}

/** @brief 画 OLED 自检图 */
static void AppTestPattern(void)
{
    OLED_TestPattern();
    OLED_Refresh();
}

/** @brief 参数恢复默认（电机先停，再恢复参数，最后清编码器） */
static void AppReset(void)
{
    MotApp_Stop();

    MotApp_CfgM1Pwm = 0;
    MotApp_CfgM2Pwm = 0;
    MotApp_CfgM1Vel = 1200;
    MotApp_CfgSpKp  = 0.70f;
    MotApp_CfgSpKi  = 0.020f;
    MotApp_CfgSpKd  = 0.0f;
    MotApp_CfgSpTau = 20;
    MotApp_CfgPoKp  = 25.0f;
    MotApp_CfgPoKi  = 0.80f;
    MotApp_CfgPoKd  = 0.0f;
    MotApp_CfgFF    = 1.0f;
    MotApp_CfgMirror = 0;

    MotApp_Zero();

    g_contrast = 0xCF;
    OLED_SetContrast((uint8_t)g_contrast);
    Buzzer_BeepDefault(200U);
}

/*------------------------------------------------------------------------------
 * 按键诊断（Display -> Keys / KeyCnt）
 *
 *   ★ 用来查这类怪现象："插上某个模块，菜单就自己一直往上滚"。
 *     UP 键在 PA5，M2 的编码器在 PA6/PA7，**物理上紧挨着**；
 *     插头错位 / 编码器用 5V 供电 / PCB 走线不对，都可能把 PA5 拉低或带上噪声，
 *     表现就是"有人一直在按 UP"。
 *   下面两行不猜：直接看四个脚的实时状态和累计次数。
 *----------------------------------------------------------------------------*/
static uint8_t s_key_mask;

/** @brief 按键诊断的刷新 */
static void AppKeysRefresh(void)
{
    s_key_mask = Key_GetPressedMask();
}

/**
  * @brief 实时状态：U D O B 四位，1 = 该键处于"按下"（电平为低）
  * @note  手不碰时应该四个 0。插上 M2 后如果 UP 位变成 1（而你没按），
  *        就是 PA5 被外部拉低了 —— 和电机代码无关。
  */
static void AppKeysText(char *Buf, uint8_t Size)
{
    (void)snprintf(Buf, Size, "%u%u%u%u",
                   (unsigned)((s_key_mask & (1U << KEY_ID_UP))   ? 1U : 0U),
                   (unsigned)((s_key_mask & (1U << KEY_ID_DOWN)) ? 1U : 0U),
                   (unsigned)((s_key_mask & (1U << KEY_ID_OK))   ? 1U : 0U),
                   (unsigned)((s_key_mask & (1U << KEY_ID_BACK)) ? 1U : 0U));
}

/**
  * @brief 累计按下次数：U/D/O/B
  * @note  手不碰、也没人按的时候，这串数字**应该完全不动**。
  *        一直往上加 = 那条线在被噪声/别的模块反复触发。
  */
static void AppKeyCountText(char *Buf, uint8_t Size)
{
    (void)snprintf(Buf, Size, "%u/%u/%u/%u",
                   (unsigned)Key_GetPressCount(KEY_ID_UP),
                   (unsigned)Key_GetPressCount(KEY_ID_DOWN),
                   (unsigned)Key_GetPressCount(KEY_ID_OK),
                   (unsigned)Key_GetPressCount(KEY_ID_BACK));

}

/*------------------------------------------------------------------------------
 * 传感器 / 通信模块（BMI088 + NRF24L01 + BM16）
 *   都是"第一次被用到时才初始化"，避免拖慢开机
 *----------------------------------------------------------------------------*/
static uint8_t s_spi_ready   = 0U;      /* 1 = SPI2 已初始化 */
static uint8_t s_bmi_status  = 0xFFU;   /* BMI088_Init 的返回值 */
static uint8_t s_nrf_present = 0U;      /* 1 = NRF24L01 在线 */

static BMI088_Scaled_t s_imu;           /* BMI088 最近的物理量 */
static BMI088_Raw_t    s_imu_raw;       /* BMI088 最近的原始值（诊断显示用） */
static uint32_t        s_imu_tick = 0xFFFFFFFFUL;   /* 上次读的时刻，同一毫秒只读一次 */
static uint8_t         s_imu_acc_ok  = 0U;          /* 1 = 加速度计可用 */
static uint8_t         s_imu_gyro_ok = 0U;          /* 1 = 陀螺仪可用 */

/**
  * @brief  三个外设只初始化一次
  * @note   没插模块时 BMI088_Init / BM16_Init 会各等一小会儿
  */
static void AppDevicesInitOnce(void)
{
    if (s_spi_ready != 0U)
    {
        return;
    }

    SPI2_Init(BSP_SPI2_DEFAULT_PRESCALER);

    s_bmi_status  = BMI088_Init();
    s_nrf_present = NRF24_Init();

    /* 姿态解算：只初始化算法状态，真正采样由主循环的 BSP_Att_Task() 做 */
    BSP_Att_Init();

    /* 蓝牙：USART2 + 给模块上电 + 等 STAT 就绪（没插模块也只是等 800ms，不报错） */
    (void)BM16_Init(APP_BT_BAUD);

    s_spi_ready = 1U;
}

/*------------------------- 数据显示项的取值回调 ---------------------------*/

/**
  * @brief  读一次 IMU（同一毫秒内多个数据项共用一次 SPI 读）
  */
static void AppImuRefresh(void)
{
    uint32_t now;

    AppDevicesInitOnce();

    /* 两个传感器独立：加速度计好的话，陀螺仪不通也能出加速度数据 */
    s_imu_acc_ok  = BMI088_AccelOk();
    s_imu_gyro_ok = BMI088_GyroOk();

    if ((s_imu_acc_ok == 0U) && (s_imu_gyro_ok == 0U))
    {
        return;
    }

    now = BSP_Tick_Get();
    if (now != s_imu_tick)
    {
        s_imu_tick = now;

        /* 只读一次原始值，换算在本地做 —— 原始值还能拿去做诊断显示 */
        BMI088_ReadRaw(&s_imu_raw);

        s_imu.acc_x  = (float)s_imu_raw.acc_x * BMI088_GetAccScale();
        s_imu.acc_y  = (float)s_imu_raw.acc_y * BMI088_GetAccScale();
        s_imu.acc_z  = (float)s_imu_raw.acc_z * BMI088_GetAccScale();
        s_imu.gyro_x = (float)s_imu_raw.gyro_x * BMI088_GetGyroScale();
        s_imu.gyro_y = (float)s_imu_raw.gyro_y * BMI088_GetGyroScale();
        s_imu.gyro_z = (float)s_imu_raw.gyro_z * BMI088_GetGyroScale();
        s_imu.temp_c = ((float)s_imu_raw.temp_raw * 0.125f) + 23.0f;
    }
}

/*--------------------------- 姿态解算（100Hz）-----------------------------*/

/** @brief 陀螺仪三轴原始值：全 -1 说明读回来是 0xFFFF（MISO 没人驱动） */
static void AppImuGyroRawText(char *Buf, uint8_t Size)
{
    (void)snprintf(Buf, Size, "%d %d %d",
                   (int)s_imu_raw.gyro_x, (int)s_imu_raw.gyro_y, (int)s_imu_raw.gyro_z);
}

/** @brief 陀螺仪配置回读 + 温度原始码：LPM1/RANGE/TEMPRAW
  *        LPM1=0x80 表示还在 deep suspend；温度原始码正常约 0x001~0x040 */
static void AppImuGyroRegText(char *Buf, uint8_t Size)
{
    (void)snprintf(Buf, Size, "%02X/%02X/%03X",
                   (unsigned int)BMI088_ReadGyroReg(BMI088_GYRO_R_LPM1),
                   (unsigned int)BMI088_ReadGyroReg(BMI088_GYRO_R_RANGE),
                   (unsigned int)((uint16_t)s_imu_raw.temp_raw & 0x0FFFU));
}

static void AppImuStatusText(char *Buf, uint8_t Size)
{
    if (s_bmi_status == BMI088_OK)
    {
        (void)snprintf(Buf, Size, "OK");
    }
    else if (s_bmi_status == BMI088_ERR_ACC_ID)
    {
        (void)snprintf(Buf, Size, "ACC ERR");
    }
    else if (s_bmi_status == BMI088_ERR_GYRO_ID)
    {
        /* 加速度计通、陀螺不通：总线是好的，问题在陀螺那颗 die 或它的 CSG 一脚 */
        (void)snprintf(Buf, Size, "GYR ERR");
    }
    else if (s_bmi_status == BMI088_ERR_ACC_CONF)
    {
        (void)snprintf(Buf, Size, "ACC CFG");
    }
    else
    {
        (void)snprintf(Buf, Size, "NONE");
    }
}

/**
  * @brief  两颗芯片"实际读回来"的 CHIP_ID（正常应是 1E/0F）
  * @note   初始化失败时也照实显示，方便判断：
  *           FF/FF = MISO 没接或没供电
  *           00/00 = 芯片完全没应答
  *           1E/0F = 接线 OK
  */
static void AppImuIdText(char *Buf, uint8_t Size)
{
    uint8_t acc = 0U;
    uint8_t gyro = 0U;

    BMI088_GetIds(&acc, &gyro);
    (void)snprintf(Buf, Size, "%02X/%02X", (unsigned int)acc, (unsigned int)gyro);
}

/*------------------------- 排障：陀螺连读压测 ----------------------------*/

/**
  * @brief  陀螺仪 ID 连读 300 次的统计，显示 "读对/FF/00"
  * @note   用来把"感觉"变成数字：
  *           300/0/0   -> 完全正常
  *           1~n/…/…   -> **接触间歇**（偶尔能读对）
  *           0/300/0   -> 线上从来没人驱动
  *           0/290/10  -> 有人偶尔驱动低（芯片活着但接不稳/时序不对）
  */
static uint16_t s_gs_ok  = 0U;
static uint16_t s_gs_ff  = 0U;
static uint16_t s_gs_00  = 0U;
static uint8_t  s_gs_done = 0U;

static void AppImuGsRefresh(void)
{
    if (s_gs_done != 0U)
    {
        return;
    }

    AppDevicesInitOnce();

    BMI088_GyroStress(300U, &s_gs_ok, &s_gs_ff, &s_gs_00, 0);

    s_gs_done = 1U;
}

static void AppImuGsText(char *Buf, uint8_t Size)
{
    (void)snprintf(Buf, Size, "%u/%u/%u",
                   (unsigned int)s_gs_ok,
                   (unsigned int)s_gs_ff,
                   (unsigned int)s_gs_00);
}

/*------------------------- 排障：重新初始化 BMI088 ------------------------*/

/**
  * @brief  重新初始化 BMI088（菜单里的 Reinit）
  * @note   初始化只在开机时跑一次。万一那次没读通（ACC ERR / GYR ERR），
  *         以前只能断电重来；有这一项就可以当场重试。
  *
  *         ★ 这里**先把蓝牙模块断电**再重初始化：用来直接回答
  *         "蓝牙模块是不是和 BMI088 冲突（抢电/干扰）"这个疑问：
  *             按 Reinit 后 ChipID 变回 1E/0F  -> 就是蓝牙在抢电/干扰
  *             按 Reinit 后还是 FF/FF           -> 与蓝牙无关
  *         代价是重初始化后蓝牙处于断电状态，要用再按 BT -> Connect。
  */
static void AppImuReinit(void)
{
    AppDevicesInitOnce();               /* 保证 SPI2 已经初始化过 */

    BM16_PowerOff();                    /* 先掐掉蓝牙，排除干扰 */
    BSP_Delay_Ms(50U);

    s_bmi_status = BMI088_Init();       /* 重新走一遍 唤醒 + ID 校验 + 配置 */
    s_gs_done    = 0U;                  /* 陀螺压测也重来一次 */

    /* IMU 重新初始化后姿态也重新来：四元数、零偏、标定状态全部清掉 */
    BSP_Att_Init();
}

/** @brief NRF24L01 在线状态 */
static void AppNrfRefresh(void)
{
    AppDevicesInitOnce();
}

static void AppNrfStatusText(char *Buf, uint8_t Size)
{
    (void)snprintf(Buf, Size, "%s", (s_nrf_present != 0U) ? "OK" : "--");
}

/*------------------------------------------------------------------------------
 * 蓝牙串口（BM16）
 *   菜单：Devices -> BT -> Status / Stat / Connect / Disconnect / Send
 *   Send 是开关：按一下开始按固定周期往蓝牙发一行 FireWater，再按一下停。
 *
 *   ★ STAT 只当参考，不拿来当"能不能发"的判据：
 *     很多蓝牙模块的 STAT 是"已配对"输出（LED 在闪 = 已上电但未配对，STAT 一直是低），
 *     本板实测插着模块 STAT 也读 0。所以：
 *        能不能发 -> 看 PWRC 是否真的在给模块上电（BM16_IsPowered）
 *        就绪与否 -> 看 STAT（BM16_IsReady），只显示不拦截
 *     Stat 那一行显示的是引脚原始电平，用来判断这个脚到底接了什么。
 *----------------------------------------------------------------------------*/

static uint8_t  s_bt_stream = 0U;       /* 1 = 正在发 IMU 原始数据流 */
static uint32_t s_bt_tick   = 0U;       /* 上次发送时刻 */

/**
  * @brief 姿态 FireWater 流状态（APP_ATT_OUT_NONE / EULER / QUAT）
  * @note  和 s_bt_stream 互斥（原因见"姿态解算"一节的说明），
  *        具体实现和发送任务在下面 AppAttTask()。
  */
static uint8_t  s_att_mode = APP_ATT_OUT_NONE;

/** @brief 数据项刷新：保证外设初始化过（状态在 DataText 里现读现显示） */
static void AppBtRefresh(void)
{
    AppDevicesInitOnce();
}

static void AppBtStatusText(char *Buf, uint8_t Size)
{
    if (s_bt_stream != 0U)
    {
        (void)snprintf(Buf, Size, "SEND %uHz", (unsigned int)(1000U / APP_BT_PERIOD_MS));
    }
    else if (BM16_IsPowered() != 0U)
    {
        (void)snprintf(Buf, Size, "ON");
    }
    else
    {
        (void)snprintf(Buf, Size, "OFF");
    }
}

/**
  * @brief  引脚诊断：PWRC 输出 / STAT 输入 的原始电平
  * @note   插着模块（LED 在闪）时：
  *           STAT 一直是 0     -> 这个脚没接到模块，或模块 STAT 低有效
  *           STAT 跟着 LED 闪  -> 这脚接的是 LED 信号，不能当"就绪"用
  */
static void AppBtPinText(char *Buf, uint8_t Size)
{
    (void)snprintf(Buf, Size, "PWR%u STAT%u",
                   (unsigned int)BM16_IsPowered(),
                   (unsigned int)BM16_ReadStatLevel());
}

/** @brief 连接：给模块上电（STAT 只等一小会儿，等不到也不影响发送） */
static void AppBtConnect(void)
{
    AppDevicesInitOnce();

    BM16_PowerOn();
    (void)BM16_WaitReady(BM16_READY_TIMEOUT_MS);
    BM16_Flush();                       /* 丢掉上电过程中的垃圾字节 */
}

/** @brief 断开：先停止发送，再给模块断电 */
static void AppBtDisconnect(void)
{
    s_bt_stream = 0U;
    s_att_mode  = APP_ATT_OUT_NONE;

    BM16_PowerOff();
}

/** @brief 发送开关：只要求"模块已上电"和"IMU 有数据"，不看 STAT */
static void AppBtToggleSend(void)
{
    if (s_bt_stream != 0U)
    {
        s_bt_stream = 0U;               /* 再按一下就停 */
        return;
    }

    AppDevicesInitOnce();

    if ((BMI088_AccelOk() == 0U) && (BMI088_GyroOk() == 0U))
    {
        return;                         /* IMU 两个都没通，没东西可发 */
    }

    if (BM16_IsPowered() == 0U)
    {
        AppBtConnect();                 /* 没上电就先上电 */
    }

    s_att_mode  = APP_ATT_OUT_NONE;     /* ★ 同一时间只留一条 FireWater 流 */
    s_bt_tick   = BSP_Tick_Get();
    s_bt_stream = 1U;
}

/**
  * @brief  FireWater 发送任务（主循环里调用，开着才干活）
  * @note   非阻塞：UART2 的发送是中断缓冲，这里只负责"每周期塞一行"。
  *         缓冲放不下一整行就丢这一帧，绝不发半行 —— 否则上位机会解析出乱值。
  */
static void AppBtTask(void)
{
    BMI088_Scaled_t imu;
    char line[96];                  /* 6 通道一行约 45 字符，留足余量 */
    int  n;

    if (s_bt_stream == 0U)
    {
        return;
    }

    if ((uint32_t)(BSP_Tick_Get() - s_bt_tick) < APP_BT_PERIOD_MS)
    {
        return;
    }
    s_bt_tick = BSP_Tick_Get();

    /* IMU 掉线就自动停，别把一屏 0 刷到上位机上 */
    if ((BMI088_AccelOk() == 0U) && (BMI088_GyroOk() == 0U))
    {
        s_bt_stream = 0U;
        return;
    }

    /* 自己读一次，不依赖菜单是否停在 IMU 那一页 */
    BMI088_ReadScaled(&imu);

    /* VOFA+ FireWater：accX,accY,accZ,gyroX,gyroY,gyroZ + '\n' */
    n = snprintf(line, sizeof(line), "%.3f,%.3f,%.3f,%.2f,%.2f,%.2f\n",
                 (double)imu.acc_x, (double)imu.acc_y, (double)imu.acc_z,
                 (double)imu.gyro_x, (double)imu.gyro_y, (double)imu.gyro_z);

    if (n <= 0)
    {
        return;
    }
    if ((uint32_t)n >= (uint32_t)sizeof(line))
    {
        return;                         /* 被截断了，宁可不发 */
    }

    /* 整帧发出去；缓冲不够时 BM16_SendFrame() 会整帧丢掉，不会发半行 */
    (void)BM16_SendFrame(line, (uint16_t)n);
}

/*------------------------------------------------------------------------------
 * 姿态解算 + FireWater 回传
 *   解算：bsp_attitude（内部 100Hz；算法本体在 lib/attitude，独立于 BMI088）
 *   回传：lib/firewater 组帧，整帧塞进 USART2
 *           Send     -> "roll,pitch,yaw\n"          3 通道
 *           SendQuat -> "q0,q1,q2,q3\n" (w,x,y,z)   4 通道
 *
 *   ★ 为什么自己写 AppLinkWrite 而不直接用 BM16_SendFrame：
 *       FireWater 走的就是 USART2（PA2 TX），对面是蓝牙模块还是 USB-TTL 都行。
 *       整帧先查 UART2_TxFree()，放不下就丢这一帧，绝不发半行。
 *
 *   ★ 三条 FireWater 流必须互斥：
 *       VOFA+ 的 FireWater 是"每行固定通道数"。3 / 4 / 6 通道混在一条串口上，
 *       上位机会把它们错位接到同一组变量，波形会跳。
 *       所以 IMU 原始流、欧拉角流、四元数流三者同时只能开一个。
 *----------------------------------------------------------------------------*/

static uint32_t s_att_tick = 0U;        /* 上次发送时刻 */
static float    s_att_euler[3];         /* 菜单显示用的副本（度） */
static uint8_t  s_att_valid = 0U;       /* 1 = 已有解算结果 */

/** @brief 整帧写 USART2（缓冲不够就整帧丢弃，不发半帧） */
static uint8_t AppLinkWrite(const char *Buf, uint16_t Len)
{
    if ((Buf == 0) || (Len == 0U))
    {
        return 0U;
    }

    if (UART2_TxFree() <= Len)
    {
        return 0U;
    }

    UART2_SendArray((const uint8_t *)Buf, Len);

    return 1U;
}

/** @brief 数据项刷新：把最近一次解算结果拷到菜单变量里 */
static void AppAttRefresh(void)
{
    const BSP_Att_Status_t *st = BSP_Att_GetStatus();

    s_att_euler[0] = st->euler[0];
    s_att_euler[1] = st->euler[1];
    s_att_euler[2] = st->euler[2];

    s_att_valid = st->valid;
}

static void AppAttStatusText(char *Buf, uint8_t Size)
{
    const BSP_Att_Status_t *st = BSP_Att_GetStatus();

    if (st->cal_running != 0U)
    {
        (void)snprintf(Buf, Size, "CAL %u%%", (unsigned int)st->cal_percent);
    }
    else if ((st->acc_ok == 0U) && (st->gyro_ok == 0U))
    {
        (void)snprintf(Buf, Size, "NO IMU");
    }
    else if (s_att_mode != APP_ATT_OUT_NONE)
    {
        (void)snprintf(Buf, Size, "%s %uHz",
                       (s_att_mode == APP_ATT_OUT_QUAT) ? "SENDQ" : "SEND",
                       (unsigned int)(1000U / APP_ATT_PERIOD_MS));
    }
    else if (st->zeroed != 0U)
    {
        (void)snprintf(Buf, Size, "ZEROED");
    }
    else if (st->cal_result == 1U)
    {
        (void)snprintf(Buf, Size, "OK CAL");
    }
    else if (st->cal_result == 2U)
    {
        (void)snprintf(Buf, Size, "CAL FAIL");
    }
    else
    {
        (void)snprintf(Buf, Size, "OK");
    }
}

/**
  * @brief 标定陀螺零偏（非阻塞）
  * @note  按一下开始，板子放着别动；2 秒后 Status 显示 OK CAL / CAL FAIL。
  *        CAL FAIL 表示标定期间板子在动，原零偏保留不变。
  */
static void AppAttCal(void)
{
    if (BSP_Att_CalStart() != 0U)
    {
        Buzzer_BeepDefault(60U);
    }
}

/**
  * @brief 调零：把当前姿态当作 0,0,0
  * @note  常用于装车后消掉机械安装的倾斜/初始朝向。
  *        滤波器仍按绝对姿态运行，所以不影响零偏标定。
  */
static void AppAttZero(void)
{
    BSP_Att_Zero();
    Buzzer_BeepDefault(40U);
}

/** @brief 取消调零，恢复绝对角（roll/pitch 对重力） */
static void AppAttClearZero(void)
{
    BSP_Att_ClearZero();
    Buzzer_BeepDefault(40U);
}

/**
  * @brief  姿态流开关的公共实现
  * @param  Mode APP_ATT_OUT_EULER（3 通道）或 APP_ATT_OUT_QUAT（4 通道）
  * @note   再按同一个模式 = 停止；切到另一个模式 = 直接换格式（通道数不同，
  *         不能在同一帧里混）。打开姿态流会关掉 IMU 原始流。
  */
static void AppAttSetStream(uint8_t Mode)
{
    const BSP_Att_Status_t *st;

    if (s_att_mode == Mode)
    {
        s_att_mode = APP_ATT_OUT_NONE;  /* 再按一下就停 */
        return;
    }

    AppDevicesInitOnce();

    st = BSP_Att_GetStatus();

    if ((st->acc_ok == 0U) && (st->gyro_ok == 0U))
    {
        return;                         /* IMU 都没通，没东西可发 */
    }

    if (BM16_IsPowered() == 0U)
    {
        AppBtConnect();                 /* 没上电就先上电 */
    }

    s_bt_stream  = 0U;                  /* ★ 同一时间只留一条 FireWater 流 */
    s_att_tick   = BSP_Tick_Get();
    s_att_mode   = Mode;

    Buzzer_BeepDefault(40U);
}

/** @brief 姿态流（欧拉角）：roll,pitch,yaw，3 通道 */
static void AppAttToggleSend(void)
{
    AppAttSetStream(APP_ATT_OUT_EULER);
}

/** @brief 姿态流（四元数）：q0,q1,q2,q3（w,x,y,z），4 通道 */
static void AppAttToggleQuat(void)
{
    AppAttSetStream(APP_ATT_OUT_QUAT);
}

/**
  * @brief  姿态 FireWater 发送任务（主循环里调用，开着才干活）
  * @note   只发"已经算出来的"结果，不在这里读传感器 —— 采样和发送解耦。
  *         欧拉角 3 通道、四元数 4 通道，两种格式互斥（通道数必须固定）。
  */
static void AppAttTask(void)
{
    const BSP_Att_Status_t *st;
    float q[4];

    if (s_att_mode == APP_ATT_OUT_NONE)
    {
        return;
    }

    if ((uint32_t)(BSP_Tick_Get() - s_att_tick) < APP_ATT_PERIOD_MS)
    {
        return;
    }
    s_att_tick = BSP_Tick_Get();

    st = BSP_Att_GetStatus();

    /* IMU 掉线：自动停，别把一屏常量刷给上位机 */
    if ((st->acc_ok == 0U) && (st->gyro_ok == 0U))
    {
        s_att_mode = APP_ATT_OUT_NONE;
        return;
    }

    /* 标定中 / 还没算出结果：这一周期不发 */
    if ((st->cal_running != 0U) || (st->valid == 0U))
    {
        return;
    }

    if (s_att_mode == APP_ATT_OUT_QUAT)
    {
        /* q0,q1,q2,q3 = w,x,y,z；3 位小数够用，帧更短 */
        BSP_Att_GetQuat(q);
        (void)FW_SendLine(AppLinkWrite, q, 4U, 3U);
    }
    else
    {
        /* VOFA+ FireWater：roll,pitch,yaw + '\n'（3 通道，2 位小数） */
        (void)FW_SendLine(AppLinkWrite, st->euler, 3U, 2U);
    }
}

/*------------------------- 菜单：Devices 的子项 ---------------------------*/

static const UiItem_t menu_bmi088[] =
{
    {
        .Name     = "Status",
        .Type     = UI_ITEM_DATA,
        .Refresh  = AppImuRefresh,
        .DataText = AppImuStatusText
    },
    {
        .Name     = "ChipID",
        .Type     = UI_ITEM_DATA,
        .Refresh  = AppImuRefresh,
        .DataText = AppImuIdText
    },
    {
        .Name     = "GyroStat",         /* 连读 300 次：读对/FF/00，健康度一眼看 */
        .Type     = UI_ITEM_DATA,
        .Refresh  = AppImuGsRefresh,
        .DataText = AppImuGsText
    },
    {
        .Name   = "Reinit",             /* 初始化没通（GYR ERR）时按 OK 重试 */
        .Type   = UI_ITEM_ACTION,
        .Action = AppImuReinit
    },
    {
        .Name       = "AccX",
        .Type       = UI_ITEM_DATA,
        .FloatValue = &s_imu.acc_x,
        .Precision  = 3, .Suffix = "g",
        .Refresh    = AppImuRefresh,
        .ValidFlag  = &s_imu_acc_ok
    },
    {
        .Name       = "AccY",
        .Type       = UI_ITEM_DATA,
        .FloatValue = &s_imu.acc_y,
        .Precision  = 3, .Suffix = "g",
        .Refresh    = AppImuRefresh,
        .ValidFlag  = &s_imu_acc_ok
    },
    {
        .Name       = "AccZ",
        .Type       = UI_ITEM_DATA,
        .FloatValue = &s_imu.acc_z,
        .Precision  = 3, .Suffix = "g",
        .Refresh    = AppImuRefresh,
        .ValidFlag  = &s_imu_acc_ok
    },
    {
        .Name       = "GyroX",
        .Type       = UI_ITEM_DATA,
        .FloatValue = &s_imu.gyro_x,
        .Precision  = 1, .Suffix = "dps",
        .Refresh    = AppImuRefresh,
        .ValidFlag  = &s_imu_gyro_ok
    },
    {
        .Name       = "GyroY",
        .Type       = UI_ITEM_DATA,
        .FloatValue = &s_imu.gyro_y,
        .Precision  = 1, .Suffix = "dps",
        .Refresh    = AppImuRefresh,
        .ValidFlag  = &s_imu_gyro_ok
    },
    {
        .Name       = "GyroZ",
        .Type       = UI_ITEM_DATA,
        .FloatValue = &s_imu.gyro_z,
        .Precision  = 1, .Suffix = "dps",
        .Refresh    = AppImuRefresh,
        .ValidFlag  = &s_imu_gyro_ok
    },
    {
        .Name     = "GyroRaw",
        .Type     = UI_ITEM_DATA,
        .Refresh  = AppImuRefresh,
        .DataText = AppImuGyroRawText
    },
    {
        .Name     = "GyroReg",
        .Type     = UI_ITEM_DATA,
        .Refresh  = AppImuRefresh,
        .DataText = AppImuGyroRegText
    },
    {
        .Name       = "Temp",
        .Type       = UI_ITEM_DATA,
        .FloatValue = &s_imu.temp_c,
        .Precision  = 1, .Suffix = "C",
        .Refresh    = AppImuRefresh,
        .ValidFlag  = &s_imu_acc_ok
    }
};

/*------------------------- 菜单：蓝牙串口（BM16）--------------------------*/

static const UiItem_t menu_bt[] =
{
    {
        .Name     = "Status",           /* OFF / ON / SEND 20Hz */
        .Type     = UI_ITEM_DATA,
        .Refresh  = AppBtRefresh,
        .DataText = AppBtStatusText
    },
    {
        .Name     = "Stat",             /* 引脚诊断：PWRx STATx（原始电平） */
        .Type     = UI_ITEM_DATA,
        .Refresh  = AppBtRefresh,
        .DataText = AppBtPinText
    },
    {
        .Name   = "Connect",            /* 上电 */
        .Type   = UI_ITEM_ACTION,
        .Action = AppBtConnect
    },
    {
        .Name   = "Disconnect",         /* 停发 + 断电 */
        .Type   = UI_ITEM_ACTION,
        .Action = AppBtDisconnect
    },
    {
        .Name   = "Send",               /* 按一下开始发 FireWater，再按一下停 */
        .Type   = UI_ITEM_ACTION,
        .Action = AppBtToggleSend
    }
};

static const UiItem_t menu_devices[] =
{
    {
        .Name     = "BMI088",
        .Type     = UI_ITEM_MENU,
        .SubItems = menu_bmi088,
        .SubCount = COUNT_OF(menu_bmi088)
    },
    {
        .Name     = "NRF24",
        .Type     = UI_ITEM_DATA,
        .Refresh  = AppNrfRefresh,
        .DataText = AppNrfStatusText
    },
    {
        .Name     = "BT",               /* 蓝牙串口（BM16） */
        .Type     = UI_ITEM_MENU,
        .SubItems = menu_bt,
        .SubCount = COUNT_OF(menu_bt)
    }
};

/*------------------------- 菜单：姿态解算 --------------------------------*/

static const UiItem_t menu_attitude[] =
{
    {
        .Name     = "Status",           /* OK / ZEROED / NO IMU / CAL 45% / SEND 20Hz */
        .Type     = UI_ITEM_DATA,
        .Refresh  = AppAttRefresh,
        .DataText = AppAttStatusText
    },
    {
        .Name       = "Roll",
        .Type       = UI_ITEM_DATA,
        .FloatValue = &s_att_euler[0],
        .Precision  = 2, .Suffix = "deg",
        .Refresh    = AppAttRefresh,
        .ValidFlag  = &s_att_valid
    },
    {
        .Name       = "Pitch",
        .Type       = UI_ITEM_DATA,
        .FloatValue = &s_att_euler[1],
        .Precision  = 2, .Suffix = "deg",
        .Refresh    = AppAttRefresh,
        .ValidFlag  = &s_att_valid
    },
    {
        .Name       = "Yaw",            /* 六轴：相对航向，会慢慢漂 */
        .Type       = UI_ITEM_DATA,
        .FloatValue = &s_att_euler[2],
        .Precision  = 2, .Suffix = "deg",
        .Refresh    = AppAttRefresh,
        .ValidFlag  = &s_att_valid
    },
    {
        .Name   = "Zero",               /* 把当前姿态记为 0,0,0 */
        .Type   = UI_ITEM_ACTION,
        .Action = AppAttZero
    },
    {
        .Name   = "ClearZero",          /* 取消调零，恢复绝对角 */
        .Type   = UI_ITEM_ACTION,
        .Action = AppAttClearZero
    },
    {
        .Name   = "Calib",              /* 板子放平别动，按一下，2 秒出结果 */
        .Type   = UI_ITEM_ACTION,
        .Action = AppAttCal
    },
    {
        .Name   = "Send",               /* 欧拉角流：roll,pitch,yaw，3 通道 */
        .Type   = UI_ITEM_ACTION,
        .Action = AppAttToggleSend
    },
    {
        .Name   = "SendQuat",           /* 四元数流：q0,q1,q2,q3，4 通道 */
        .Type   = UI_ITEM_ACTION,
        .Action = AppAttToggleQuat
    }
};

/*------------------------------------------------------------------------------
 * 菜单树
 *   子菜单要先定义，父菜单才能引用（都是 static const，常驻 Flash）
 *----------------------------------------------------------------------------*/

/*------------------------------------------------------------------------------
 * 菜单：电机（Motor）—— 两个实验 + 停止
 *
 *   需求就是两个任务，菜单也按这个分：
 *
 *     Speed   实验一：给 M1 / M2 各设一个速度，让它们各自闭环转
 *                     （增量式 PID 调速）
 *     Follow  实验二：位置式 PID 传动系统 —— 两个轮胎同一位置贴标志，
 *                     手转 M1，M2 跟同样的角度
 *     Stop    两路滑行（顺便把开环占空比清零）
 *
 *   每个实验页里都带着：跑/停、参数、读数，以及"方向/编码器自检"用的
 *   开环 PWM。顺序永远是：
 *
 *     1) M1PWM / M2PWM 各给 20 -> 确认 M1Cnt / M2Cnt **都变大**
 *        （反了就去 bsp_motor.h 改 MOT_ENC_A_SIGN / MOT_ENC_B_SIGN）
 *     2) Speed -> Run：两路都能稳在设定的 counts/s，调 SpdKp/SpdKi
 *     3) 两个轮子标志转到同一位置 -> Align -> Follow
 *        手慢慢转 M1，M2 跟住；滞后就加 PosKp，静差就加 PosKi
 *
 *   ★ 方向反了会怎样：Speed 里 200ms 内报 LOST；Follow 里误差超 ±300 计数
 *     持续 200ms 也会报 LOST 并停机 —— 都是保护，不是坏。
 *---------------------------------------------------------------------------*/

/*------------------------- 实验一：M1 / M2 速度 -------------------------*/

static const UiItem_t menu_motor_speed[] =
{
    {
        .Name     = "Status",           /* OFF / RUN / LOST / STALL */
        .Type     = UI_ITEM_DATA,
        .Refresh  = AppMotorRefresh,
        .DataText = AppMotorStatusText
    },
    {
        .Name     = "M1Set",            /* M1 目标速度(counts/s)：1560 ≈ 一圈/秒 */
        .Type     = UI_ITEM_INT,
        .IntValue = &MotApp_CfgM1Vel,
        .IntMin   = -6000, .IntMax = 6000, .IntStep = 100
    },
    {
        .Name     = "M2Set",            /* M2 目标速度(counts/s)：设 0 就是"按 0 速闭环" */
        .Type     = UI_ITEM_INT,
        .IntValue = &MotApp_CfgM2Vel,
        .IntMin   = -6000, .IntMax = 6000, .IntStep = 100
    },
    {
        .Name   = "Run",                /* 两路各自跑增量式速度环 */
        .Type   = UI_ITEM_ACTION,
        .Action = AppMotorRunSpeed
    },
    {
        .Name   = "Stop",
        .Type   = UI_ITEM_ACTION,
        .Action = AppMotorStop
    },
    {
        .Name     = "M1PWM",            /* 开环：验证 M1 的转向/编码器方向 */
        .Type     = UI_ITEM_INT,
        .IntValue = &MotApp_CfgM1Pwm,
        .IntMin   = -100, .IntMax = 100, .IntStep = 5,
        .Changed  = AppMotorPwmChanged
    },
    {
        .Name     = "M2PWM",            /* 开环：验证 M2 的转向/编码器方向 */
        .Type     = UI_ITEM_INT,
        .IntValue = &MotApp_CfgM2Pwm,
        .IntMin   = -100, .IntMax = 100, .IntStep = 5,
        .Changed  = AppMotorPwmChanged
    },
    {
        .Name       = "M1Spd",          /* 实际速度 counts/s */
        .Type       = UI_ITEM_DATA,
        .FloatValue = &s_m1_spd,
        .Precision  = 0,
        .Refresh    = AppMotorRefresh
    },
    {
        .Name       = "M1Out",          /* 实际占空比 % */
        .Type       = UI_ITEM_DATA,
        .FloatValue = &s_m1_out,
        .Precision  = 1, .Suffix = "%",
        .Refresh    = AppMotorRefresh
    },
    {
        .Name       = "M2Spd",
        .Type       = UI_ITEM_DATA,
        .FloatValue = &s_m2_spd,
        .Precision  = 0,
        .Refresh    = AppMotorRefresh
    },
    {
        .Name       = "M2Out",
        .Type       = UI_ITEM_DATA,
        .FloatValue = &s_m_out,
        .Precision  = 1, .Suffix = "%",
        .Refresh    = AppMotorRefresh
    },
    {
        .Name       = "SpdKp",          /* 速度环 Kp：‰ / (counts/s) */
        .Type       = UI_ITEM_FLOAT,
        .FloatValue = &MotApp_CfgSpKp,
        .FloatMin   = 0.0f, .FloatMax = 2.0f, .FloatStep = 0.01f,
        .Precision  = 2
    },
    {
        .Name       = "SpdKi",          /* 速度环 Ki：消负载下的稳态误差 */
        .Type       = UI_ITEM_FLOAT,
        .FloatValue = &MotApp_CfgSpKi,
        .FloatMin   = 0.0f, .FloatMax = 0.200f, .FloatStep = 0.005f,
        .Precision  = 3
    },
    {
        .Name       = "SpdKd",          /* 速度环 Kd：一般留 0 */
        .Type       = UI_ITEM_FLOAT,
        .FloatValue = &MotApp_CfgSpKd,
        .FloatMin   = 0.0f, .FloatMax = 2.0f, .FloatStep = 0.01f,
        .Precision  = 2
    },
    {
        .Name     = "SpdFltr",          /* 测速低通(ms)：抖就调大，反应慢就调小 */
        .Type     = UI_ITEM_INT,
        .IntValue = &MotApp_CfgSpTau,
        .IntMin   = 2, .IntMax = 100, .IntStep = 5
    },
    {
        .Name     = "Zero",             /* 编码器清零：想看"一圈 = 1560"就用它 */
        .Type     = UI_ITEM_ACTION,
        .Action   = AppMotorZero
    },
    {
        .Name     = "Loop",             /* 1kHz 中断跑了多少秒：不涨 = 控制中断没跑 */
        .Type     = UI_ITEM_DATA,
        .IntValue = &s_m_loop,
        .Suffix   = "s",
        .Refresh  = AppMotorRefresh
    },
    {
        .Name     = "M1Raw",            /* 定时器原值：手转 M1 时应该乱跳 */
        .Type     = UI_ITEM_DATA,
        .IntValue = &s_m1_raw,
        .Refresh  = AppMotorRefresh
    },
    {
        .Name     = "M2Raw",
        .Type     = UI_ITEM_DATA,
        .IntValue = &s_m2_raw,
        .Refresh  = AppMotorRefresh
    }
};

/*------------------------- 实验二：M2 跟随 M1 -------------------------*/

static const UiItem_t menu_motor_follow[] =
{
    {
        .Name     = "Status",           /* OFF / FOLLOW / LOST / STALL */
        .Type     = UI_ITEM_DATA,
        .Refresh  = AppMotorRefresh,
        .DataText = AppMotorStatusText
    },
    {
        .Name   = "Start",              /* 开始跟随（自动对齐，不会跳） */
        .Type   = UI_ITEM_ACTION,
        .Action = AppMotorFollow
    },
    {
        .Name   = "Stop",
        .Type   = UI_ITEM_ACTION,
        .Action = AppMotorStop
    },
    {
        .Name   = "Align",              /* 以当前位置为基准：两个标志对齐后按一下 */
        .Type   = UI_ITEM_ACTION,
        .Action = AppMotorAlign
    },
    {
        .Name     = "Mirror",           /* 0 = 同向计数, 1 = 镜像（M2 目标 = -M1） */
        .Type     = UI_ITEM_INT,
        .IntValue = &MotApp_CfgMirror,
        .IntMin   = 0, .IntMax = 1, .IntStep = 1,
        .Changed  = AppMotorMirrorChanged
    },
    {
        .Name     = "Err",              /* 位置误差：跟随好不好一眼看这个 */
        .Type     = UI_ITEM_DATA,
        .IntValue = &s_m_err,
        .Refresh  = AppMotorRefresh
    },
    {
        .Name     = "Tgt",              /* M2 目标位置(计数) */
        .Type     = UI_ITEM_DATA,
        .IntValue = &s_m_tgt,
        .Refresh  = AppMotorRefresh
    },
    {
        .Name     = "M1Cnt",
        .Type     = UI_ITEM_DATA,
        .IntValue = &s_m1_cnt,
        .Refresh  = AppMotorRefresh
    },
    {
        .Name     = "M2Cnt",
        .Type     = UI_ITEM_DATA,
        .IntValue = &s_m2_cnt,
        .Refresh  = AppMotorRefresh
    },
    {
        .Name       = "M1Spd",
        .Type       = UI_ITEM_DATA,
        .FloatValue = &s_m1_spd,
        .Precision  = 0,
        .Refresh    = AppMotorRefresh
    },
    {
        .Name       = "M2Spd",
        .Type       = UI_ITEM_DATA,
        .FloatValue = &s_m2_spd,
        .Precision  = 0,
        .Refresh    = AppMotorRefresh
    },
    {
        .Name       = "Out",            /* M2 实际占空比 %：一直顶 100 = 堵/增益不够 */
        .Type       = UI_ITEM_DATA,
        .FloatValue = &s_m_out,
        .Precision  = 1, .Suffix = "%",
        .Refresh    = AppMotorRefresh
    },
    {
        .Name       = "PosKp",          /* 位置环 Kp：(counts/s) / count */
        .Type       = UI_ITEM_FLOAT,
        .FloatValue = &MotApp_CfgPoKp,
        .FloatMin   = 0.0f, .FloatMax = 200.0f, .FloatStep = 1.0f,
        .Precision  = 1
    },
    {
        .Name       = "PosKi",          /* 位置环 Ki：消摩擦/齿隙的静差 */
        .Type       = UI_ITEM_FLOAT,
        .FloatValue = &MotApp_CfgPoKi,
        .FloatMin   = 0.0f, .FloatMax = 20.0f, .FloatStep = 0.2f,
        .Precision  = 2
    },
    {
        .Name       = "PosKd",          /* 位置环 Kd：一般留 0（内环已有阻尼） */
        .Type       = UI_ITEM_FLOAT,
        .FloatValue = &MotApp_CfgPoKd,
        .FloatMin   = 0.0f, .FloatMax = 20.0f, .FloatStep = 0.2f,
        .Precision  = 2
    },
    {
        .Name       = "FF",             /* 速度前馈：跟随正在转的 M1 几乎不滞后 */
        .Type       = UI_ITEM_FLOAT,
        .FloatValue = &MotApp_CfgFF,
        .FloatMin   = 0.0f, .FloatMax = 2.0f, .FloatStep = 0.05f,
        .Precision  = 2
    },
    {
        .Name   = "Zero",               /* 编码器清零（目标和偏移一起归零） */
        .Type   = UI_ITEM_ACTION,
        .Action = AppMotorZero
    }
};

/*------------------------- Motor 根菜单 -------------------------*/

static const UiItem_t menu_motor[] =
{
    {
        .Name     = "Speed",            /* 实验一：M1/M2 各自设速闭环 */
        .Type     = UI_ITEM_MENU,
        .SubItems = menu_motor_speed,
        .SubCount = COUNT_OF(menu_motor_speed)
    },
    {
        .Name     = "Follow",           /* 实验二：位置式 PID 跟随 */
        .Type     = UI_ITEM_MENU,
        .SubItems = menu_motor_follow,
        .SubCount = COUNT_OF(menu_motor_follow)
    },
    {
        .Name   = "Stop",               /* 一键全停（含开环占空比清零） */
        .Type   = UI_ITEM_ACTION,
        .Action = AppMotorStop
    }
};

static const UiItem_t menu_display[] =
{
    {
        .Name     = "Contrast",
        .Type     = UI_ITEM_INT,
        .IntValue = &g_contrast,
        .IntMin   = 0, .IntMax = 255, .IntStep = 16,
        .Changed  = AppContrast
    },
    {
        .Name   = "TestPattern",
        .Type   = UI_ITEM_SCREEN,       /* 全屏画面：执行后保留画面，任意键回菜单 */
        .Action = AppTestPattern
    },
    {
        .Name   = "Beep",
        .Type   = UI_ITEM_ACTION,
        .Action = AppBeep
    },
    {
        .Name     = "Keys",             /* 四个按键的实时状态：排"插上东西就乱滚"用 */
        .Type     = UI_ITEM_DATA,
        .Refresh  = AppKeysRefresh,
        .DataText = AppKeysText
    },
    {
        .Name     = "Key#",             /* 各键按下的累计次数（排按键抖动/误触发） */
        .Type     = UI_ITEM_DATA,
        .Refresh  = AppKeysRefresh,
        .DataText = AppKeyCountText
    }
};

static const UiItem_t menu_root[] =
{
    {
        .Name     = "Motor",
        .Type     = UI_ITEM_MENU,
        .SubItems = menu_motor,
        .SubCount = COUNT_OF(menu_motor)
    },
    {
        .Name     = "Display",
        .Type     = UI_ITEM_MENU,
        .SubItems = menu_display,
        .SubCount = COUNT_OF(menu_display)
    },
    {
        .Name     = "Devices",
        .Type     = UI_ITEM_MENU,       /* 传感器 / 模块子菜单 */
        .SubItems = menu_devices,
        .SubCount = COUNT_OF(menu_devices)
    },
    {
        .Name     = "Attitude",
        .Type     = UI_ITEM_MENU,       /* 姿态：Roll/Pitch/Yaw + 标定 + 回传 */
        .SubItems = menu_attitude,
        .SubCount = COUNT_OF(menu_attitude)
    },
    {
        .Name   = "Beep",
        .Type   = UI_ITEM_ACTION,
        .Action = AppBeep
    },
    {
        .Name   = "Test",
        .Type   = UI_ITEM_SCREEN,       /* 全屏画面，任意键回菜单 */
        .Action = AppTestPattern
    },
    {
        .Name   = "Reset",
        .Type   = UI_ITEM_ACTION,
        .Action = AppReset
    }
};

/*------------------------------------------------------------------------------
 * 开机画面
 *----------------------------------------------------------------------------*/
/**
  * @brief  开机画面 + 顺带把外设初始化掉
  * @note   ★ 两个要点：
  *
  *         1）为什么在这里初始化：以前是"第一次进 Devices 菜单时才初始化"，
  *            而那是跑在 UI 的**绘制回调**里，BMI088 唤醒重试 + NRF24 + BM16
  *            要 1~3 秒，于是刚进子菜单那一下屏幕是空的。
  *
  *         2）为什么先把 LOGO 停满 APP_SPLASH_MS 再初始化：实测**初始化太早会失败** ——
  *            上电后 ~200ms 就去读 BMI088，两颗芯片全部不应答、ChipID 读回 FF/FF；
  *            等 1 秒以后再读就正常。3.3V 上电、模块内部的复位/上电时序都需要时间。
  *            所以顺序是"画 LOGO -> 等满开机时间 -> 再初始化"，
  *            屏幕一直是 LOGO，不会看到黑屏，进菜单也依然是秒开。
  */
static void AppSplash(uint8_t OledOk)
{
    OLED_Clear();
    OLED_ShowString(1, 1, "HWH ROBOT BOARD");
    OLED_Printf(2, 1, "SYS %uMHz %s",
                (unsigned int)(BSP_Clock_GetSysClk() / 1000000U),
                (OledOk != 0U) ? "OK" : "ERR");
    /* 版本号后面带上 IMU 的关键配置，方便确认"烧进去的到底是不是这一版"：
     *   M0 = 软件 SPI 的模式 0（CPOL=0/CPHA=0）
     *   BB = 软件 bit-bang（不是硬件 SPI2；NRF24 仍然走硬件 SPI2）
     *   v1.6 = 加入电机驱动 + 1kHz 闭环（Motor 菜单） */
    OLED_ShowString(3, 1, "UI v1.6 M0/BB");
    OLED_Refresh();

    /* 让电源和模块先稳下来（这一步不能省，省了就 FF/FF） */
    BSP_Delay_Ms(APP_SPLASH_MS);

    /* LOGO 还在屏上，这里阻塞看不到黑屏 */
    AppDevicesInitOnce();
}

/*------------------------------------------------------------------------------
 * main
 *----------------------------------------------------------------------------*/
int main(void)
{
    uint8_t oled_ok;

#if (APP_USE_IMU_TEST != 0)
    /* ---- 测试模式：只跑 BMI088 + OLED，见 user/main_test.c ---- */
    {
        extern int imu_test_main(void);

        return imu_test_main();
    }
#endif

    /* ---------------- 1. 启动：蜂鸣器静音 + 调试口 + 时钟 ---------------- */
    /* 这两句都不驱动 PA15、也不碰 SWD 引脚：
     *   Buzzer_EarlyOff()  只把 PA15 配成"输入 + 下拉"（高阻、静音）；
     *   BSP_Debug_Init()   钉住 SWD、释放 JTAG、写 DBGMCU 冻结位。 */
    Buzzer_EarlyOff();
    BSP_Debug_Init();
    BSP_Clock_Init();       /* 84MHz */
    BSP_Delay_Init();       /* DWT 微秒延时 */
    BSP_Tick_Init();        /* 1ms 节拍 */

    /* ---------------- 2. 外设 ---------------- */
    Key_Init();
    Buzzer_Init();
    MotApp_Init();          /* 电机 + 编码器（1kHz 闭环挂 SysTick，默认 OFF） */

    oled_ok = (OLED_Init() == OLED_OK) ? 1U : 0U;

    /* ---------------- 3. 开机画面 + 菜单 ---------------- */
    AppSplash(oled_ok);

#if (APP_BEEP_ON_BOOT != 0)
    /* 开机会"哔"一声 —— 但一响就会接管 PA15，SWD 可能当场断掉。
     * 想保留调试口就保持 APP_BEEP_ON_BOOT = 0（默认）。 */
    Buzzer_BeepDefault(60U);
#endif

    UI_Init(menu_root, COUNT_OF(menu_root));

    /* ---------------- 4. 主循环 ---------------- */
    while (1)
    {
        Key_Scan();         /* 按键扫描（内部 10ms 限速） */
        Buzzer_Task();      /* 处理 Beep 自动停止 */

        BSP_Att_Task();     /* 姿态解算（内部 100Hz 限速，读 BMI088 + 算法更新） */

        /* ★ 电机闭环**不在这里**：它挂在 SysTick 的 1kHz 中断里（见 stm32f4xx_it.c），
         *   这样 OLED 整屏刷新（20ms 级）不会把控制周期撑成 20ms。
         *   主循环只负责菜单显示，和电机是解耦的。 */

        AppBtTask();        /* IMU 原始数据 FireWater（Devices -> BT -> Send） */
        AppAttTask();       /* 姿态 FireWater（Attitude -> Send） */

        UI_Task();          /* 菜单：取按键事件 + 编辑闪烁 + 数据刷新 */
    }
}

/**
  ******************************************************************************
  * @file    bsp/bsp_bmi088.c
  * @brief   BMI088 六轴 IMU 驱动实现
  *
  *          移植自 drivers/bmi088_driver（STM32F1 标准库版本），改动：
  *            1. 引脚全部取自 bsp_pinout.h；
  *            2. 去掉姿态解算/滤波（应用层的事），只留寄存器读写和换算；
  *            3. 加速度换算系数按 Bosch 手册 32768/量程 修正；
  *            4. **加速度计和陀螺仪独立初始化**：一个坏不影响另一个出数；
  *            5. ID 读取带重试（上电首次 SPI 事务经常被吞）；
  *            6. 配置写完回读校验，写不进去直接报错，不会"看着正常但数据是 0"；
  *            7. **SPI 改成软件 bit-bang**（和官方驱动同一套路）：这颗模块的
  *               SDO 在硬件 SPI 的字节间隙里余量不够，突发读会错位；软件 SPI
  *               每 bit 有微秒级间隔就稳了。引脚不变，NRF24 仍用硬件 SPI2。
  ******************************************************************************
  */

#include "bsp_bmi088.h"
#include "bsp_pinout.h"
#include "bsp_spi2.h"
#include "bsp_clock.h"

/*==============================================================================
 * 寄存器
 *============================================================================*/
#define BMI_REG_CHIP_ID         0x00U

/* 加速度计 */
#define BMI_ACC_X_LSB           0x12U
#define BMI_ACC_TEMP_LSB        0x22U
#define BMI_ACC_CONF            0x40U
#define BMI_ACC_RANGE           0x41U
#define BMI_ACC_PWR_CONF        0x7CU
#define BMI_ACC_PWR_CTRL        0x7DU
#define BMI_ACC_SOFTRESET       0x7EU

/* 陀螺仪 */
#define BMI_GYRO_RATE_X_LSB     0x02U
#define BMI_GYRO_RATE_Y_LSB     0x04U
#define BMI_GYRO_RATE_Z_LSB     0x06U
#define BMI_GYRO_RANGE          0x0FU
#define BMI_GYRO_BANDWIDTH      0x10U
#define BMI_GYRO_LPM1           0x11U
#define BMI_GYRO_SOFTRESET      0x14U

/* 期望的 CHIP_ID */
#define BMI_ACC_ID_VALUE        0x1EU
#define BMI_GYRO_ID_VALUE       0x0FU

/* 配置值：100Hz 输出 + 正常滤波；陀螺 100Hz/12Hz */
#define BMI_ACC_CONF_VALUE      0xA8U
#define BMI_ACC_PWR_ACTIVE      0x00U
#define BMI_ACC_ENABLE          0x04U
#define BMI_GYRO_NORMAL         0x00U
#define BMI_GYRO_BW_100HZ       0x05U
#define BMI_SOFTRESET_CMD       0xB6U

/*==============================================================================
 * 片选
 *   正常：CSA = 加速度计，CSG = 陀螺仪
 *   BMI088_SWAP_CS = 1 时把陀螺仪改用 CSA，用于诊断 CSG 是否通到芯片
 *============================================================================*/
#if (BMI088_SWAP_CS != 0)
#define BMI_GYRO_CS_PORT        BMI_CSA_PORT
#define BMI_GYRO_CS_PIN         BMI_CSA_PIN
#else
#define BMI_GYRO_CS_PORT        BMI_CSG_PORT
#define BMI_GYRO_CS_PIN         BMI_CSG_PIN
#endif

/*==============================================================================
 * 内部状态
 *============================================================================*/
static uint8_t s_acc_range  = BMI088_ACC_RANGE_6G;
static uint8_t s_gyro_range = BMI088_GYRO_RANGE_2000;
static float   s_acc_scale  = 0.0f;     /* g/LSB */
static float   s_gyro_scale = 0.0f;     /* dps/LSB */

static uint8_t s_inited     = 0U;
static uint8_t s_acc_ok     = 0U;       /* 1 = 加速度计可用 */
static uint8_t s_gyro_ok    = 0U;       /* 1 = 陀螺仪可用 */
static uint8_t s_acc_id     = 0xFFU;    /* 最近一次读到的 ID */
static uint8_t s_gyro_id    = 0xFFU;
static uint8_t s_gyro_dummy = 0U;       /* 1 = 这个批次的陀螺读取也要哑字节（自动识别） */

/*==============================================================================
 * 底层
 *============================================================================*/

static void Bmi_CsInit(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB1PeriphClockCmd(BMI_CSG_GPIO_CLK | BMI_CSA_GPIO_CLK, ENABLE);

    /* 先置成不选中，再切成输出，避免上电瞬间拉低选错芯片 */
    GPIO_SetBits(BMI_CSG_PORT, BMI_CSG_PIN);
    GPIO_SetBits(BMI_CSA_PORT, BMI_CSA_PIN);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_High_Speed;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;

    gpio.GPIO_Pin = BMI_CSG_PIN;
    GPIO_Init(BMI_CSG_PORT, &gpio);

    gpio.GPIO_Pin = BMI_CSA_PIN;
    GPIO_Init(BMI_CSA_PORT, &gpio);

    GPIO_SetBits(BMI_CSG_PORT, BMI_CSG_PIN);
    GPIO_SetBits(BMI_CSA_PORT, BMI_CSA_PIN);
}

/**
  * @brief  两次事务之间的间隔
  * @note   CS 拉高后至少 1us 才能再拉低，否则读到错位数据
  */
static void Bmi_Gap(void)
{
    BSP_Delay_Us(2U);
}

/*==============================================================================
 * 软件 SPI（bit-bang）—— 严格照官方驱动 drivers/bmi088_driver 的写法
 *
 * 官方 _MySPI_.c 的做法：
 *   - 引脚：SCK/MOSI 推挽输出，MISO 上拉输入，CS 空闲高；
 *   - 收发：模式 0（CPOL=0/CPHA=0），MSB 先行，
 *           MOSI 置位 -> SCK 拉高 -> 读 MISO -> SCK 拉低，**不加任何延时**
 *           （官方 `My_SPI_Delay_us()` 就是空的 `;`，靠 GPIO 操作本身的耗时）；
 *   - CS：由调用方在事务外包一层（拉低 -> 收发 -> 拉高）。
 *
 * ★ 为什么不用硬件 SPI2：
 *   这颗模块的 SDO（尤其陀螺那颗 die）在"字节与字节之间"余量很小，
 *   硬件 SPI 两个字节只隔几十 ns，从机来不及准备 → 读出来是错位数据。
 *   官方驱动用纯软件 SPI，所以从来没这个问题。
 *
 *   引脚仍是 PC2/PC3/PB10，NRF24L01 继续用硬件 SPI2，靠 SPI2_AttachBus() 分时切换。
 *============================================================================*/

/**
  * @brief 每个半位额外延时(us)
  * @note  0 = 和官方驱动完全一致（不加延时，约 1~2MHz）；
  *        如果发现读不稳（偶尔 FF），可以改成 1（约 500kHz）再试。
  *        注意：这是唯一的"偏离官方"的地方，默认值必须是 0。
  */
#ifndef BMI_BB_HALF_US
#define BMI_BB_HALF_US      0U
#endif

static void Bmi_BbSck(uint8_t Level)
{
    if (Level != 0U) { GPIO_SetBits(SPI2_SCK_PORT, SPI2_SCK_PIN); }
    else             { GPIO_ResetBits(SPI2_SCK_PORT, SPI2_SCK_PIN); }
}

static void Bmi_BbMosi(uint8_t Level)
{
    if (Level != 0U) { GPIO_SetBits(SPI2_MOSI_PORT, SPI2_MOSI_PIN); }
    else             { GPIO_ResetBits(SPI2_MOSI_PORT, SPI2_MOSI_PIN); }
}

static uint8_t Bmi_BbMiso(void)
{
    return (GPIO_ReadInputDataBit(SPI2_MISO_PORT, SPI2_MISO_PIN) != 0U) ? 1U : 0U;
}

/** @brief 确保总线挂在 GPIO 上（软件 SPI 用），并把 SCK 置于模式 0 的空闲电平 */
static void Bmi_BusAcquire(void)
{
    SPI2_AttachBus(0U);
    Bmi_BbSck(0U);
}

/**
  * @brief  软件 SPI 收发一个字节（模式 0，MSB 先行）—— 对应官方 My_SPI_ReadWriteByte
  */
static uint8_t Bmi_BbXfer(uint8_t Data)
{
    uint8_t i;
    uint8_t r = 0U;

    for (i = 0U; i < 8U; i++)
    {
        /* 1. 输出 MOSI（高位先行） */
        Bmi_BbMosi((uint8_t)(((Data & (uint8_t)(0x80U >> i)) != 0U) ? 1U : 0U));
#if (BMI_BB_HALF_US > 0)
        BSP_Delay_Us(BMI_BB_HALF_US);
#endif

        /* 2. SCK 上升沿（第 1 个边沿），采样 MISO */
        Bmi_BbSck(1U);
#if (BMI_BB_HALF_US > 0)
        BSP_Delay_Us(BMI_BB_HALF_US);
#endif

        if (Bmi_BbMiso() != 0U)
        {
            r = (uint8_t)(r | (uint8_t)(0x80U >> i));
        }

        /* 3. SCK 回到空闲低电平 */
        Bmi_BbSck(0U);
#if (BMI_BB_HALF_US > 0)
        BSP_Delay_Us(BMI_BB_HALF_US);
#endif
    }

    return r;
}

/** @brief 软件 SPI 连续读（发空字节产生时钟） */
static void Bmi_BbRead(uint8_t *Buf, uint8_t Len)
{
    uint8_t i;

    for (i = 0U; i < Len; i++)
    {
        Buf[i] = Bmi_BbXfer(0x00U);
    }
}

/**
  * @brief  开始一次事务：拉低 CS
  * @note   官方驱动也是直接拉低、不做额外延时。
  */
static void Bmi_CsAssert(GPIO_TypeDef *Port, uint16_t Pin)
{
    GPIO_ResetBits(Port, Pin);
}

/**
  * @brief  结束一次事务：拉高 CS
  * @note   软件 SPI 不需要等 BSY（时钟是自己打出来的，最后一位打完就发完了）。
  */
static void Bmi_CsRelease(GPIO_TypeDef *Port, uint16_t Pin)
{
    GPIO_SetBits(Port, Pin);
    Bmi_Gap();
}

/**
  * @brief  把某颗片的接口从 I2C 拽回 SPI
  * @note   BMI088 上电默认 I2C 模式，此时 SDO 是 SA0 输入（高阻），读什么都是浮空值；
  *         而且**软复位会把接口状态一起复位回 I2C**，复位之后还得再拉低一次 CS 才回到 SPI。
  *         所以初始化要显式做一次 CS 脉冲，不能指望"第一次事务顺便切过来"。
  */
static void Bmi_Wake(GPIO_TypeDef *Port, uint16_t Pin)
{
    GPIO_ResetBits(Port, Pin);
    BSP_Delay_Us(5U);
    GPIO_SetBits(Port, Pin);
    BSP_Delay_Ms(2U);
}

static void Bmi_WriteAcc(uint8_t Reg, uint8_t Data)
{
    Bmi_BusAcquire();
    Bmi_CsAssert(BMI_CSA_PORT, BMI_CSA_PIN);
    (void)Bmi_BbXfer((uint8_t)(Reg & 0x7FU));
    (void)Bmi_BbXfer(Data);
    Bmi_CsRelease(BMI_CSA_PORT, BMI_CSA_PIN);
}

/**
  * @brief  加速度计读寄存器
  * @note   命令字节之后要丢掉一个哑字节，真正的数据从第 3 个字节开始
  */
static void Bmi_ReadAcc(uint8_t Reg, uint8_t *Buf, uint8_t Len)
{
    Bmi_BusAcquire();
    Bmi_CsAssert(BMI_CSA_PORT, BMI_CSA_PIN);
    (void)Bmi_BbXfer((uint8_t)(Reg | 0x80U));
    (void)Bmi_BbXfer(0x00U);                        /* 哑字节 */
    Bmi_BbRead(Buf, Len);
    Bmi_CsRelease(BMI_CSA_PORT, BMI_CSA_PIN);
}

static void Bmi_WriteGyro(uint8_t Reg, uint8_t Data)
{
    Bmi_BusAcquire();
    Bmi_CsAssert(BMI_GYRO_CS_PORT, BMI_GYRO_CS_PIN);
    (void)Bmi_BbXfer((uint8_t)(Reg & 0x7FU));
    (void)Bmi_BbXfer(Data);
    Bmi_CsRelease(BMI_GYRO_CS_PORT, BMI_GYRO_CS_PIN);
}

/**
  * @brief  陀螺仪读寄存器（标准协议：没有哑字节）
  * @note   `s_gyro_dummy` 为 1 时多塞一个哑字节（自动识别出的少数批次用）。
  */
static void Bmi_ReadGyro(uint8_t Reg, uint8_t *Buf, uint8_t Len)
{
    Bmi_BusAcquire();
    Bmi_CsAssert(BMI_GYRO_CS_PORT, BMI_GYRO_CS_PIN);
    (void)Bmi_BbXfer((uint8_t)(Reg | 0x80U));

    if (s_gyro_dummy != 0U)
    {
        (void)Bmi_BbXfer(0x00U);
    }

    Bmi_BbRead(Buf, Len);
    Bmi_CsRelease(BMI_GYRO_CS_PORT, BMI_GYRO_CS_PIN);
}

/**
  * @brief  读陀螺仪三轴原始值（**不减零偏**，校准和补偿的公共底层）
  * @note   6 字节突发读（LSB..MSB 连续 6 个字节，一帧读完）。
  *         之所以一帧读完而不是拆成多帧：同一帧内不会出现"LSB 是新的、MSB 是旧的"
  *         这种撕裂，三轴也来自同一次采样。
  */
static void Bmi_ReadGyroXYZ(int16_t Out[3])
{
    uint8_t buf[6];

    Bmi_ReadGyro(BMI_GYRO_RATE_X_LSB, buf, 6U);
    Out[0] = (int16_t)(((uint16_t)buf[1] << 8) | buf[0]);
    Out[1] = (int16_t)(((uint16_t)buf[3] << 8) | buf[2]);
    Out[2] = (int16_t)(((uint16_t)buf[5] << 8) | buf[4]);
}

/*==============================================================================
 * 换算系数
 *============================================================================*/

static float Bmi_AccScale(uint8_t Range)
{
    switch (Range)
    {
        case BMI088_ACC_RANGE_3G:  return 3.0f  / 32768.0f;
        case BMI088_ACC_RANGE_6G:  return 6.0f  / 32768.0f;
        case BMI088_ACC_RANGE_12G: return 12.0f / 32768.0f;
        case BMI088_ACC_RANGE_24G: return 24.0f / 32768.0f;
        default:                   return 6.0f  / 32768.0f;
    }
}

static float Bmi_GyroScale(uint8_t Range)
{
    switch (Range)
    {
        case BMI088_GYRO_RANGE_125:  return 125.0f  / 32768.0f;
        case BMI088_GYRO_RANGE_250:  return 250.0f  / 32768.0f;
        case BMI088_GYRO_RANGE_500:  return 500.0f  / 32768.0f;
        case BMI088_GYRO_RANGE_1000: return 1000.0f / 32768.0f;
        case BMI088_GYRO_RANGE_2000: return 2000.0f / 32768.0f;
        default:                     return 2000.0f / 32768.0f;
    }
}

/*==============================================================================
 * 对外接口：状态查询
 *============================================================================*/

uint8_t BMI088_ReadAccId(void)
{
    uint8_t id = 0U;

    Bmi_ReadAcc(BMI_REG_CHIP_ID, &id, 1U);

    s_acc_id = id;
    return id;
}

uint8_t BMI088_ReadGyroId(void)
{
    uint8_t id = 0U;

    Bmi_ReadGyro(BMI_REG_CHIP_ID, &id, 1U);

    s_gyro_id = id;
    return id;
}

void BMI088_GetIds(uint8_t *AccId, uint8_t *GyroId)
{
    if (AccId != 0)
    {
        *AccId = s_acc_id;
    }
    if (GyroId != 0)
    {
        *GyroId = s_gyro_id;
    }
}

uint8_t BMI088_AccelOk(void)
{
    return s_acc_ok;
}

uint8_t BMI088_GyroOk(void)
{
    return s_gyro_ok;
}

float BMI088_GetAccScale(void)
{
    return s_acc_scale;
}

float BMI088_GetGyroScale(void)
{
    return s_gyro_scale;
}


/*==============================================================================
 * 调试用寄存器访问
 *============================================================================*/

uint8_t BMI088_ReadGyroReg(uint8_t Reg)
{
    uint8_t v = 0U;

    Bmi_ReadGyro(Reg, &v, 1U);

    return v;
}

uint8_t BMI088_ReadAccReg(uint8_t Reg)
{
    uint8_t v = 0U;

    Bmi_ReadAcc(Reg, &v, 1U);

    return v;
}

void BMI088_WriteGyroReg(uint8_t Reg, uint8_t Value)
{
    Bmi_WriteGyro(Reg, Value);
}

void BMI088_WriteAccReg(uint8_t Reg, uint8_t Value)
{
    Bmi_WriteAcc(Reg, Value);
}

/*==============================================================================
 * 量程
 *============================================================================*/

void BMI088_SetAccRange(uint8_t Range)
{
    if (Range > BMI088_ACC_RANGE_24G)
    {
        Range = BMI088_ACC_RANGE_6G;
    }

    s_acc_range = Range;
    s_acc_scale = Bmi_AccScale(Range);

    if (s_acc_ok != 0U)
    {
        Bmi_WriteAcc(BMI_ACC_RANGE, Range);
    }
}

void BMI088_SetGyroRange(uint8_t Range)
{
    if (Range > BMI088_GYRO_RANGE_125)
    {
        Range = BMI088_GYRO_RANGE_2000;
    }

    s_gyro_range = Range;
    s_gyro_scale = Bmi_GyroScale(Range);

    if (s_gyro_ok != 0U)
    {
        Bmi_WriteGyro(BMI_GYRO_RANGE, Range);
    }
}

/*==============================================================================
 * 初始化
 *============================================================================*/

/**
  * @brief  带重试地读某个 ID
  * @note   ★ 这里**不打唤醒脉冲**：唤醒（一次干净的 CS 下降沿，不带时钟）由调用方
  *         在重试循环外面做一次就够。
  *         曾经改成"每次重读前都打一个唤醒脉冲"，结果两颗芯片变成全无应答
  *         （ChipID 读回 FF/FF）—— 连打十几个"没有时钟的 CS 脉冲"是有害的：
  *         芯片会停在"等命令"的半帧状态，紧跟其后的读可能被当成上一帧的续传。
  *         所以恢复成"外面唤醒一次、里面只重读"。
  */
static uint8_t Bmi_ReadIdRetry(uint8_t IsAccel, uint8_t Expect)
{
    uint8_t id = 0U;
    uint8_t try;

    for (try = 0U; try < BMI088_ID_RETRY; try++)
    {
        /* 陀螺仪：偶数次按"标准协议"（无哑字节），奇数次按"加速度计协议"
         * （多一个哑字节）试一下 —— 极少数批次/克隆芯片的陀螺也要哑字节，
         * 这一步能把它自动识别出来，不影响正常芯片（正常芯片第一次就命中）。 */
        if (IsAccel == 0U)
        {
            s_gyro_dummy = (uint8_t)(try & 0x01U);
        }

        id = (IsAccel != 0U) ? BMI088_ReadAccId() : BMI088_ReadGyroId();

        if (id == Expect)
        {
            break;
        }
        BSP_Delay_Ms(20U);
    }

    if ((IsAccel == 0U) && (id != Expect))
    {
        s_gyro_dummy = 0U;                      /* 都没通，恢复标准协议 */
    }

    return id;
}

/**
  * @brief  写加速度计配置（**和官方 bmi088_register_init 完全一致**）
  * @note   官方顺序：SOFTRESET -> 10ms -> CONF -> 1ms -> RANGE -> 1ms
  *                    -> PWR_CONF(0x00) -> 1ms -> PWR_CTRL(0x04) -> 50ms
  *         注意：**不要在写 CONF/RANGE 之前把 PWR_CTRL 写成 0**（关了写不进配置）。
  */
static void Bmi_WriteAccCfg(void)
{
#if (BMI088_SKIP_SOFTRESET == 0)
    Bmi_WriteAcc(BMI_ACC_SOFTRESET, BMI_SOFTRESET_CMD);
    BSP_Delay_Ms(10U);                          /* 官方就是 10ms */
#endif

    Bmi_WriteAcc(BMI_ACC_CONF, BMI_ACC_CONF_VALUE);
    BSP_Delay_Ms(1U);

    Bmi_WriteAcc(BMI_ACC_RANGE, s_acc_range);
    BSP_Delay_Ms(1U);

    Bmi_WriteAcc(BMI_ACC_PWR_CONF, BMI_ACC_PWR_ACTIVE);
    BSP_Delay_Ms(1U);

    Bmi_WriteAcc(BMI_ACC_PWR_CTRL, BMI_ACC_ENABLE);
    BSP_Delay_Ms(50U);                          /* 加速度计启动时间 */
}

/** @brief 回读 ACC_CONF，确认配置真的写进去了（写不进 = 这颗不可用） */
static uint8_t Bmi_CheckAccCfg(void)
{
    uint8_t check = 0U;

    Bmi_ReadAcc(BMI_ACC_CONF, &check, 1U);

    return (check == BMI_ACC_CONF_VALUE) ? 1U : 0U;
}

/**
  * @brief  写陀螺仪配置（**和官方 bmi088_register_init 完全一致**）
  * @note   官方顺序：SOFTRESET -> 50ms -> RANGE -> 1ms -> BANDWIDTH -> 1ms
  *                    -> LPM1(0x00) -> 50ms
  */
static void Bmi_WriteGyroCfg(void)
{
#if (BMI088_SKIP_SOFTRESET == 0)
    Bmi_WriteGyro(BMI_GYRO_SOFTRESET, BMI_SOFTRESET_CMD);
    BSP_Delay_Ms(50U);                          /* 陀螺复位后至少 30ms */
#endif

    Bmi_WriteGyro(BMI_GYRO_RANGE, s_gyro_range);
    BSP_Delay_Ms(1U);

    Bmi_WriteGyro(BMI_GYRO_BANDWIDTH, BMI_GYRO_BW_100HZ);
    BSP_Delay_Ms(1U);

    Bmi_WriteGyro(BMI_GYRO_LPM1, BMI_GYRO_NORMAL);
    BSP_Delay_Ms(50U);
}

/** @brief 回读 LPM1，确认陀螺没停在 deep suspend（0x80 = 挂了） */
static uint8_t Bmi_CheckGyroCfg(void)
{
    uint8_t check = 0xFFU;

    Bmi_ReadGyro(BMI_GYRO_LPM1, &check, 1U);

    return (check == BMI_GYRO_NORMAL) ? 1U : 0U;
}

/**
  * @brief 抢救轮数：只有两颗都没通、或某颗卡在 I2C 时才会进循环
  */
#define BMI088_REVIVE_ROUNDS    5U

/**
  * @brief  两颗一起"救活"：重新打 CS 唤醒 -> 重读，最多若干轮
  * @note   ★ 这里**不发软复位**（默认 `BMI088_SKIP_SOFTRESET=1`）：
  *         复位会把接口推回 I2C，正是"每次 RESET 结果不一样"的根源（见 7.2 坑 3）。
  *         所以这里只做"重新打 CS 唤醒 + 重读" —— 接口若停在 I2C，
  *         一个 CS 下降沿就能把它切回 SPI。
  *
  *         实测这一版（Initialize 不复位 + 这里也不复位）反复按 RESET 都稳定。
  */
static void Bmi_ReviveLoop(void)
{
    uint8_t round;
    uint8_t id;

    for (round = 0U; round < BMI088_REVIVE_ROUNDS; round++)
    {
        Bmi_Wake(BMI_CSA_PORT, BMI_CSA_PIN);
        Bmi_Wake(BMI_CSG_PORT, BMI_CSG_PIN);

        if (s_acc_ok == 0U)
        {
            id = BMI088_ReadAccId();
            if (id == BMI_ACC_ID_VALUE)
            {
                s_acc_ok = 1U;
            }
        }

        if (s_gyro_ok == 0U)
        {
            id = BMI088_ReadGyroId();
            if (id == BMI_GYRO_ID_VALUE)
            {
                s_gyro_ok = 1U;
            }
        }

        if ((s_acc_ok != 0U) && (s_gyro_ok != 0U))
        {
            break;
        }

        /* 每轮重新挂一次总线（软件 SPI，顺便把引脚模式和 SCK 空闲电平复位） */
        Bmi_BusAcquire();
        BSP_Delay_Ms(20U);
    }
}

/**
  * @brief  初始化
  * @note   两个传感器各自独立判定：加速度计好的话即使陀螺仪不通也能出数
  */
uint8_t BMI088_Init(void)
{
    uint8_t id;
    uint8_t round;

    s_inited  = 0U;
    s_acc_ok  = 0U;
    s_gyro_ok = 0U;

    /* 换算系数**先设好**：万一 ID 没读通，上层拿到的比例也是对的
     * （原始值会是 0，但那是"没数据"，不是"比例算错"）。 */
    s_acc_scale  = Bmi_AccScale(s_acc_range);
    s_gyro_scale = Bmi_GyroScale(s_gyro_range);

    Bmi_CsInit();
    Bmi_BusAcquire();                           /* 引脚挂成 GPIO（软件 SPI） */

    BSP_Delay_Ms(100U);                         /* 上电稳定 */

    /*==========================================================================
     * ★ 顺序和官方驱动 BMI088_init() 完全一致：
     *      1. MySPI_Init()              -> 引脚 + CS 全高
     *      2. bmi088_register_init()    -> 先写配置（里面带软复位）
     *      3. get_acc_id / get_gyro_id  -> 最后才校验 ID
     *
     *   为什么必须先写配置再读 ID：配置的第一笔是**写帧**（CS 低 + 8 位地址
     *   + 8 位数据），这个写帧同时完成"把接口从 I2C 切到 SPI"和"复位后重新
     *   选接口"两件事。先读 ID 的话，读帧里的 SDO 方向还没建立好，很容易吃到
     *   浮空值（FF）—— 陀螺那颗尤其明显。
     *=======================================================================*/

    /* ---- 1. 先配置（和官方 bmi088_register_init 的顺序、延时一致） ---- */
    Bmi_WriteAccCfg();
    Bmi_WriteGyroCfg();

    /* ---- 2. 再读 ID 判定 ---- */
    for (round = 0U; round < BMI088_INIT_ROUNDS; round++)
    {
        id = Bmi_ReadIdRetry(1U, BMI_ACC_ID_VALUE);
        if (id == BMI_ACC_ID_VALUE)
        {
            s_acc_ok = 1U;
        }

        id = Bmi_ReadIdRetry(0U, BMI_GYRO_ID_VALUE);
        if (id == BMI_GYRO_ID_VALUE)
        {
            s_gyro_ok = 1U;
        }

        if ((s_acc_ok != 0U) || (s_gyro_ok != 0U))
        {
            break;                              /* 至少通了一颗，不再整体重来 */
        }

        /* 两颗都没通：重新挂总线 + 补写一次配置 + 再等一会儿 */
        Bmi_BusAcquire();
        Bmi_WriteAccCfg();
        Bmi_WriteGyroCfg();
        BSP_Delay_Ms(50U);
    }

    /* 只要有一颗没通，就走"重新唤醒 + 重读"的兜底（不发软复位） */
    if ((s_acc_ok == 0U) || (s_gyro_ok == 0U))
    {
        Bmi_ReviveLoop();
    }

    /* 两个都不通：直接返回，让上层显示原因 */
    if ((s_acc_ok == 0U) && (s_gyro_ok == 0U))
    {
        return BMI088_ERR_ACC_ID;
    }

    /* ---- 3. 通了的再回读校验一次配置（写不进去 = 这颗不可用） ---- */
    if (s_acc_ok != 0U)
    {
        if (Bmi_CheckAccCfg() == 0U)
        {
            s_acc_ok = 0U;
        }
    }

    if (s_gyro_ok != 0U)
    {
        if (Bmi_CheckGyroCfg() == 0U)
        {
            s_gyro_ok = 0U;
        }
    }

    s_inited = 1U;

    if ((s_acc_ok != 0U) && (s_gyro_ok != 0U))
    {
        return BMI088_OK;
    }
    if (s_acc_ok != 0U)
    {
        return BMI088_ERR_GYRO_ID;              /* 只有陀螺仪不通 */
    }
    if (s_gyro_ok != 0U)
    {
        return BMI088_ERR_ACC_CONF;             /* 只有加速度计不通 */
    }
    return BMI088_ERR_ACC_ID;
}

/**
  * @brief  用指定 SPI 模式重新探测两颗片的 CHIP_ID（bring-up 排障用）
  * @param  Mode    0~3（软件 SPI 支持全部四种；配合 bit-bang 可以真正试模式）
  * @param  AccId   读回的加速度计 ID（可为 0）
  * @param  GyroId  读回的陀螺仪 ID（可为 0）
  * @retval 1 = 两个 ID 都对（1E / 0F）
  * @note   只读 ID，不写任何寄存器，也不改 s_acc_ok / s_gyro_ok。
  *         软件 SPI 下模式只影响 bit-bang 的边沿顺序（见 Bmi_BbXfer），
  *         这里用 0 号模式实现（本板实测模式 0 可用）。
  */
uint8_t BMI088_Probe(uint8_t Mode, uint8_t *AccId, uint8_t *GyroId)
{
    uint8_t acc  = 0U;
    uint8_t gyro = 0U;
    uint8_t pass;

    (void)Mode;                                 /* 软件 SPI 固定用模式 0 */

    Bmi_CsInit();
    Bmi_BusAcquire();

    BSP_Delay_Ms(2U);

    Bmi_Wake(BMI_CSA_PORT, BMI_CSA_PIN);
    Bmi_Wake(BMI_CSG_PORT, BMI_CSG_PIN);

    /* 刚复位完外设、刚唤醒接口时的第一笔事务最容易吃到残留状态，
     * 所以连读两遍，只认第二遍 —— 探针本身必须是稳的，否则读出来的值没意义。 */
    for (pass = 0U; pass < 2U; pass++)
    {
        Bmi_ReadAcc(BMI_REG_CHIP_ID, &acc, 1U);
        Bmi_ReadGyro(BMI_REG_CHIP_ID, &gyro, 1U);
    }

    if (AccId != 0)
    {
        *AccId = acc;
    }
    if (GyroId != 0)
    {
        *GyroId = gyro;
    }

    return ((acc == BMI_ACC_ID_VALUE) && (gyro == BMI_GYRO_ID_VALUE)) ? 1U : 0U;
}

/*==============================================================================
 * 读数
 *============================================================================*/

/*==============================================================================
 * 总线体检（bring-up 排障用，只读不写）
 *============================================================================*/

/**
  * @brief  把 MISO 切成指定上下拉，读回引脚实际电平
  * @param  PullUp 1 = 内部上拉，0 = 内部下拉
  * @note   软件 SPI 下 MISO 本来就是普通输入，直接改上下拉即可；
  *         读的时候 IDR 反映真实引脚电平。
  */
static uint8_t Bmi_MisoLevel(uint8_t PullUp)
{
    GPIO_InitTypeDef gpio;

    SPI2_AttachBus(0U);                         /* 确保 MISO 在 GPIO 输入模式 */

    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode  = GPIO_Mode_IN;
    gpio.GPIO_PuPd  = (PullUp != 0U) ? GPIO_PuPd_UP : GPIO_PuPd_DOWN;
    gpio.GPIO_Pin   = SPI2_MISO_PIN;
    GPIO_Init(SPI2_MISO_PORT, &gpio);

    BSP_Delay_Us(50U);                          /* 让线充/放电到位 */

    return (GPIO_ReadInputDataBit(SPI2_MISO_PORT, SPI2_MISO_PIN) != 0U) ? 1U : 0U;
}

/**
  * @brief  用指定片选组合读一个寄存器
  * @param  CsMask    bit0 = 拉低 CSA，bit1 = 拉低 CSG
  * @param  NeedDummy 1 = 按加速度计协议多塞一个哑字节
  */
static uint8_t Bmi_ReadWithCs(uint8_t CsMask, uint8_t Reg, uint8_t NeedDummy)
{
    uint8_t v;

    Bmi_BusAcquire();

    if ((CsMask & 0x01U) != 0U)
    {
        GPIO_ResetBits(BMI_CSA_PORT, BMI_CSA_PIN);
    }
    if ((CsMask & 0x02U) != 0U)
    {
        GPIO_ResetBits(BMI_GYRO_CS_PORT, BMI_GYRO_CS_PIN);
    }
    BSP_Delay_Us(2U);                           /* CS 建立时间 */

    (void)Bmi_BbXfer((uint8_t)(Reg | 0x80U));
    if (NeedDummy != 0U)
    {
        (void)Bmi_BbXfer(0x00U);
    }
    v = Bmi_BbXfer(0x00U);

    if ((CsMask & 0x01U) != 0U)
    {
        GPIO_SetBits(BMI_CSA_PORT, BMI_CSA_PIN);
    }
    if ((CsMask & 0x02U) != 0U)
    {
        GPIO_SetBits(BMI_GYRO_CS_PORT, BMI_GYRO_CS_PIN);
    }
    Bmi_Gap();

    return v;
}

uint8_t BMI088_BusScan(uint8_t Out[4])
{
    uint8_t pu;
    uint8_t pd;

    if (Out == 0)
    {
        return 0U;
    }

    Bmi_CsInit();
    Bmi_BusAcquire();
    BSP_Delay_Ms(5U);

    /* 先把两颗片的接口从 I2C 切到 SPI（各一个 CS 脉冲） */
    Bmi_Wake(BMI_CSA_PORT, BMI_CSA_PIN);
    Bmi_Wake(BMI_CSG_PORT, BMI_CSG_PIN);

    Out[0] = Bmi_ReadWithCs(0x01U, BMI_REG_CHIP_ID, 1U);   /* 只拉 CSA（加速度协议） */
    Out[1] = Bmi_ReadWithCs(0x02U, BMI_REG_CHIP_ID, 0U);   /* 只拉 CSG（陀螺仪协议） */
    Out[2] = Bmi_ReadWithCs(0x03U, BMI_REG_CHIP_ID, 1U);   /* 两个一起（加速度协议） */
    Out[3] = Bmi_ReadWithCs(0x03U, BMI_REG_CHIP_ID, 0U);   /* 两个一起（陀螺仪协议） */

    /* MISO 线体检：上拉读一次、下拉读一次 */
    pu = Bmi_MisoLevel(1U);
    pd = Bmi_MisoLevel(0U);
    (void)Bmi_MisoLevel(1U);                    /* 恢复上拉 */

    return (uint8_t)(((pu & 0x01U) << 1) | (pd & 0x01U));
}

void BMI088_CsHold(uint8_t IsAccel, uint32_t Ms)
{
    GPIO_TypeDef *port;
    uint16_t      pin;
    uint32_t      start;

    if (Ms == 0U)
    {
        Ms = 5000U;
    }

    Bmi_CsInit();
    Bmi_BusAcquire();
    BSP_Delay_Ms(2U);

    if (IsAccel != 0U)
    {
        port = BMI_CSA_PORT;
        pin  = BMI_CSA_PIN;
        Bmi_Wake(BMI_CSA_PORT, BMI_CSA_PIN);        /* 先把接口从 I2C 切到 SPI */
    }
    else
    {
        port = BMI_GYRO_CS_PORT;
        pin  = BMI_GYRO_CS_PIN;
        Bmi_Wake(BMI_GYRO_CS_PORT, BMI_GYRO_CS_PIN);
    }

    /* 常低 + 持续打时钟：这时候量模块上的 CS 脚应该是 0V，SDO 上有数据活动 */
    GPIO_ResetBits(port, pin);
    BSP_Delay_Us(5U);

    start = BSP_Tick_Get();
    while ((uint32_t)(BSP_Tick_Get() - start) < Ms)
    {
        (void)Bmi_BbXfer(0x00U);
    }

    GPIO_SetBits(port, pin);
    Bmi_Gap();
}

void BMI088_GyroStress(uint16_t Count, uint16_t *Ok, uint16_t *AllFF,
                       uint16_t *All00, uint16_t *Other)
{
    uint16_t i;
    uint16_t ok = 0U;
    uint16_t ff = 0U;
    uint16_t z0 = 0U;
    uint16_t ot = 0U;
    uint8_t  v;

    if (Count == 0U)
    {
        Count = 300U;
    }

    Bmi_CsInit();
    Bmi_BusAcquire();
    BSP_Delay_Ms(2U);

    /* 先把陀螺的接口从 I2C 切到 SPI（一次 CS 脉冲） */
    Bmi_Wake(BMI_GYRO_CS_PORT, BMI_GYRO_CS_PIN);

    for (i = 0U; i < Count; i++)
    {
        v = 0U;
        Bmi_ReadGyro(BMI_REG_CHIP_ID, &v, 1U);

        if (v == BMI_GYRO_ID_VALUE)
        {
            ok++;
        }
        else if (v == 0xFFU)
        {
            ff++;
        }
        else if (v == 0x00U)
        {
            z0++;
        }
        else
        {
            ot++;
        }

        BSP_Delay_Us(50U);
    }

    if (Ok != 0)
    {
        *Ok = ok;
    }
    if (AllFF != 0)
    {
        *AllFF = ff;
    }
    if (All00 != 0)
    {
        *All00 = z0;
    }
    if (Other != 0)
    {
        *Other = ot;
    }
}

void BMI088_ReadRaw(BMI088_Raw_t *Raw)
{
    uint8_t buf[6];

    if (Raw == 0)
    {
        return;
    }

    Raw->acc_x  = 0;
    Raw->acc_y  = 0;
    Raw->acc_z  = 0;
    Raw->gyro_x = 0;
    Raw->gyro_y = 0;
    Raw->gyro_z = 0;
    Raw->temp_raw = 0;

    /* 软件 SPI：每次事务自己会挂好总线（SPI2_AttachBus(0)），这里不用预置 */

    /* ---- 加速度计（LSB 在前） ---- */
    if (s_acc_ok != 0U)
    {
        Bmi_ReadAcc(BMI_ACC_X_LSB, buf, 6U);
        Raw->acc_x = (int16_t)(((uint16_t)buf[1] << 8) | buf[0]);
        Raw->acc_y = (int16_t)(((uint16_t)buf[3] << 8) | buf[2]);
        Raw->acc_z = (int16_t)(((uint16_t)buf[5] << 8) | buf[4]);

        Bmi_ReadAcc(BMI_ACC_TEMP_LSB, buf, 2U);
        Raw->temp_raw = (int16_t)(((uint16_t)buf[1] << 3) | ((uint16_t)buf[0] >> 5));
        if (Raw->temp_raw > 1023)
        {
            Raw->temp_raw = (int16_t)(Raw->temp_raw - 2048);
        }
    }

    /* ---- 陀螺仪 ---- */
    if (s_gyro_ok != 0U)
    {
        int16_t g[3];

        Bmi_ReadGyroXYZ(g);
        Raw->gyro_x = g[0];
        Raw->gyro_y = g[1];
        Raw->gyro_z = g[2];
    }
}

void BMI088_ReadScaled(BMI088_Scaled_t *Out)
{
    BMI088_Raw_t raw;

    if (Out == 0)
    {
        return;
    }

    BMI088_ReadRaw(&raw);

    Out->acc_x = (float)raw.acc_x * s_acc_scale;
    Out->acc_y = (float)raw.acc_y * s_acc_scale;
    Out->acc_z = (float)raw.acc_z * s_acc_scale;

    Out->gyro_x = (float)raw.gyro_x * s_gyro_scale;
    Out->gyro_y = (float)raw.gyro_y * s_gyro_scale;
    Out->gyro_z = (float)raw.gyro_z * s_gyro_scale;

    Out->temp_c = ((float)raw.temp_raw * 0.125f) + 23.0f;
}

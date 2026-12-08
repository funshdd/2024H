/**
  ******************************************************************************
  * @file    bsp/bsp_bmi088.h
  * @brief   BMI088 六轴 IMU（加速度计 + 陀螺仪，SPI2 + 双 CS）
  *
  *          硬件（docs/pinout.txt）：
  *              PB0  CSG   陀螺仪片选
  *              PB1  CSA   加速度计片选
  *              PC7  INT1  陀螺仪中断（本驱动默认不用，轮询读取）
  *              PC8  INT3  加速度计中断（同上）
  *              + SPI2（PC2/PC3/PB10，与 NRF24L01 共用总线）
  *
  *          ★ BMI088 的几个坑（移植时最容易踩）：
  *
  *          0. **★ 用软件 SPI（bit-bang），不要用硬件 SPI**
  *             这颗模块的 SDO（尤其陀螺那颗 die）在"字节与字节之间"余量很小，
  *             硬件 SPI 两个字节只隔几十 ns，从机来不及准备 → 读出来是**错位数据**
  *             （静止时是假常数、被零偏标定吃掉；一转动全乱）。
  *             官方驱动 (`drivers/bmi088_driver`) 就是纯软件 SPI，所以从来没这个问题。
  *             本驱动已改成软件 SPI（约 500kHz，`BMI_BB_HALF_US` 可调），
  *             引脚不变；NRF24L01 继续用硬件 SPI2，靠 `SPI2_AttachBus()` 分时切换。
  *
  *          1. **加速度计读寄存器要多一个哑字节**
  *             发完命令字节后，先收到的第一个字节是无效的，真正的数据从第 2 个字节开始。
  *             陀螺仪没有这个问题。本驱动在 Bmi_ReadAcc() 里已经吃掉那个哑字节。
  *
  *          2. **SPI 模式用 0（CPOL=0, CPHA=0）**
  *             软件 SPI 只实现了模式 0（见 Bmi_BbXfer）。
  *             历史上硬件 SPI 用模式 3 时两颗都不应答（ID 读回 FE/FE），所以本板认模式 0。
  *
  *          3. **换 SPI/I2C 之后必须断电重上电**，否则芯片的内部接口状态不会复位。
  *
  *          量程/灵敏度（本驱动按 Bosch 数据手册换算）：
  *              加速度  3g/6g/12g/24g  ->  LSB/g = 32768 / 量程
  *              陀螺仪  125~2000dps    ->  LSB/dps = 32768 / 量程
  ******************************************************************************
  */

#ifndef __BSP_BMI088_H
#define __BSP_BMI088_H

#include "stm32f4xx.h"
#include "bsp_spi2.h"

/* 返回值 */
#define BMI088_OK               0U
#define BMI088_ERR_ACC_ID       1U      /* 加速度计 ID 不对（应为 0x1E） */
#define BMI088_ERR_GYRO_ID      2U      /* 陀螺仪 ID 不对（应为 0x0F） */
#define BMI088_ERR_ACC_CONF     3U      /* 加速度计配置寄存器写不进去 */

/**
  * @brief  BMI088 使用的 SPI 模式
  * @note   ★ 必须是模式 0（CPOL=0/CPHA=0）。实测模式 3 两颗芯片都不应答，
  *         读回来的 ID 是浮空值 FE/FE。别按手册"模式 0 和 3 都支持"改回 3。
  *         若某块板子真的只能用模式 3，先用 BMI088_Probe(BSP_SPI2_MODE_3, ...)
  *         确认能读出 1E/0F 再改（菜单里已经没有探针项了）。
  */
#define BMI088_SPI_MODE         BSP_SPI2_MODE_0

/** @brief ID 读取重试次数（上电首读常常无效，需要重试） */
#define BMI088_ID_RETRY         8U

/**
  * @brief 整体初始化重试轮数
  * @note  偶发"两颗一起没握手成功"，这时单颗重读没用（芯片还停在 I2C 模式），
  *        要重新配 SPI + 重新打唤醒脉冲，所以外面再套几轮整体重来。
  */
#define BMI088_INIT_ROUNDS      2U

/**
  * @brief 初始化时是否跳过软复位（0 = 写 0xB6 复位，和官方驱动一致；1 = 跳过）
  * @note  ★ 默认已改回 **0**（照官方驱动）：官方 `bmi088_register_init()` 的
  *        第一笔就是 `SOFTRESET`，然后才是 CONF/RANGE/PWR_CTRL。
  *        实测这块模块在 103 上用官方驱动（含复位）完全正常，所以照抄它。
  *
  *        历史教训：之前把这里设成 1、并且跳过复位之后，加速度计能出数但陀螺
  *        一直读不到 ID —— 因为**配置的第一笔写帧同时还负责"把接口切到 SPI"**，
  *        跳过复位加上"先读 ID 再配置"的顺序，陀螺那颗就容易停在 I2C 状态。
  *
  *        现在的顺序已经改成官方的"先配置（含复位）→ 再校验 ID"，所以这里
  *        保持 0。只有在需要"完全不动芯片状态"的特殊排障时改成 1。
  */
#ifndef BMI088_SKIP_SOFTRESET
#define BMI088_SKIP_SOFTRESET   0
#endif

/**
  * @brief  诊断开关：把陀螺仪的片选临时改成 CSA（PB1）
  * @note   陀螺仪 ID 一直读出 0xFF 时，把它设 1 重新编译，
  *         如果 ChipID 变成 "1E/1E"，说明 PB0(CSG) 这条线根本没通到陀螺
  *         （读到的是加速度计在应答）。纯诊断用，确认完记得改回 0。
  */
#ifndef BMI088_SWAP_CS
#define BMI088_SWAP_CS          0
#endif

/* 加速度计量程 */
#define BMI088_ACC_RANGE_3G     0U
#define BMI088_ACC_RANGE_6G     1U
#define BMI088_ACC_RANGE_12G    2U
#define BMI088_ACC_RANGE_24G    3U

/* 陀螺仪量程 */
#define BMI088_GYRO_RANGE_2000  0U
#define BMI088_GYRO_RANGE_1000  1U
#define BMI088_GYRO_RANGE_500   2U
#define BMI088_GYRO_RANGE_250   3U
#define BMI088_GYRO_RANGE_125   4U

/** @brief 原始值（LSB） */
typedef struct
{
    int16_t acc_x;
    int16_t acc_y;
    int16_t acc_z;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
    int16_t temp_raw;           /* 11 位，0.125°C/LSB，偏移 23°C */
} BMI088_Raw_t;

/** @brief 换算后的物理量 */
typedef struct
{
    float acc_x;                /* g，1g = 9.80665 m/s^2 */
    float acc_y;
    float acc_z;
    float gyro_x;               /* °/s */
    float gyro_y;
    float gyro_z;
    float temp_c;               /* °C */
} BMI088_Scaled_t;

/**
  * @brief  初始化（软复位 + 配置 + 校验 CHIP_ID）
  * @retval BMI088_OK / BMI088_ERR_* 
  * @note   内部会用到毫秒延时，调用前时钟/延时必须已初始化
  */
uint8_t BMI088_Init(void);

/** @brief 读加速度计 CHIP_ID（应为 0x1E） */
uint8_t BMI088_ReadAccId(void);

/** @brief 读陀螺仪 CHIP_ID（应为 0x0F） */
uint8_t BMI088_ReadGyroId(void);

/**
  * @brief  取"最近一次实际读到的"两个 CHIP_ID
  * @note   初始化失败时用它来定位：FF = MISO 没接/没供电，00 = 芯片没应答，
  *         其它值 = 接线对了但型号/模式不对
  */
void    BMI088_GetIds(uint8_t *AccId, uint8_t *GyroId);

/**
  * @brief  用指定 SPI 模式重新探测两颗片的 CHIP_ID（bring-up 排障用）
  * @param  Mode    BSP_SPI2_MODE_0 / BSP_SPI2_MODE_3（见 bsp_spi2.h）
  * @param  AccId   读回的加速度计 ID（可为 0）
  * @param  GyroId  读回的陀螺仪 ID（可为 0）
  * @retval 1 = 两个 ID 都对（1E / 0F）
  * @note   只读 ID，不写寄存器、不改 s_acc_ok/s_gyro_ok，可以反复调用。
  *         正常应先看到 Mode3 读回 "1E/0F"（模式不对时换 Mode0 再试就能定位）。
  */
uint8_t BMI088_Probe(uint8_t Mode, uint8_t *AccId, uint8_t *GyroId);

/**
  * @brief  总线体检：判断"CS 有没有到芯片 / MISO 上有没有人驱动"
  * @param  Out 4 字节结果：
  *              [0] 只拉 CSA、加速度协议读 CHIP_ID（正常 0x1E）
  *              [1] 只拉 CSG、陀螺仪协议读 CHIP_ID（正常 0x0F）
  *              [2] 两个 CS 一起拉低、加速度协议读（正常 0x1E）
  *              [3] 两个 CS 一起拉低、陀螺仪协议读（正常 0x0F）
  * @retval MISO 线电平：bit1 = 内部上拉时读到的电平，bit0 = 内部下拉时读到的电平
  *              1/0 = 跟着上下拉走 -> 线上**没有任何器件**在驱动（悬空）
  *              1/1 = 被固定拉高    -> 有器件在驱动高，或短路到 3.3V
  *              0/0 = 被固定拉低    -> 短路到 GND
  * @note   只读 ID、不写寄存器、不改 s_acc_ok/s_gyro_ok，可以反复调用。
  *         正常应看到 Out[0]=1E、Out[1]=0F、返回值 1/0（空档期确实没人驱动）。
  */
uint8_t BMI088_BusScan(uint8_t Out[4]);

/**
  * @brief  把某一路片选"常低"并持续打时钟（配合万用表判断走线通断）
  * @param  IsAccel 1 = 拉低 CSA（加速度计），0 = 拉低 CSG（陀螺仪）
  * @param  Ms      持续毫秒数（0 用默认 5000）
  * @note   调用期间拿万用表量**模块上的 CS 引脚**：
  *             会从 3.3V 掉到 0V   -> 这根走线/座子是通的
  *             一直停在 3.3V        -> 这根断了
  *         同时量模块的 SDO 脚：
  *             读数在 1~2V 之间抖  -> 芯片在驱动总线（活着）
  *             死在 3.3V           -> 芯片没应答
  *
  *         只拉一根，避免两颗芯片同时驱动 SDO 打架。
  */
void BMI088_CsHold(uint8_t IsAccel, uint32_t Ms);

/**
  * @brief  陀螺仪 ID 连读压测（用来区分"接触不良"和"芯片根本不发话"）
  * @param  Count  读多少次（0 用默认 300）
  * @param  Ok     读对（0x0F）的次数
  * @param  AllFF  读到 0xFF 的次数（线上没人驱动）
  * @param  All00  读到 0x00 的次数（**有人驱动低**，说明芯片其实能应答）
  * @param  Other  其它值
  * @note   判读：
  *           Ok == Count            -> 完全正常
  *           Ok 偶发（1~几成）      -> **连接间歇**：CSG 或 SDO 接触不良
  *           Ok == 0 且 All00 != 0  -> 线上有东西在驱动低，但读不对，多半是时序/接触
  *           Ok == 0 且 AllFF == Count -> 完全没人驱动（CSG 没到芯片 / 芯片在 I2C 模式）
  *         任何指针都可以传 0。
  */
void BMI088_GyroStress(uint16_t Count, uint16_t *Ok, uint16_t *AllFF,
                       uint16_t *All00, uint16_t *Other);

/**
  * @brief  读一次全部原始数据
  * @note   加速度 6 字节 + 陀螺仪 6 字节 + 温度 2 字节，共 3 次 SPI 事务
  */
void    BMI088_ReadRaw(BMI088_Raw_t *Raw);

/**
  * @brief  读一次并换算成物理量
  */
void    BMI088_ReadScaled(BMI088_Scaled_t *Out);

/** @brief 设置加速度量程（BMI088_ACC_RANGE_x），会同步更新换算系数 */
void    BMI088_SetAccRange(uint8_t Range);

/** @brief 设置陀螺仪量程（BMI088_GYRO_RANGE_x），会同步更新换算系数 */
void    BMI088_SetGyroRange(uint8_t Range);

/** @brief 当前加速度换算系数（g/LSB，乘以原始值得到 g） */
float   BMI088_GetAccScale(void);

/** @brief 当前陀螺仪换算系数（dps/LSB） */
float   BMI088_GetGyroScale(void);

/** @brief 加速度计是否可用（ID 校验通过） */
uint8_t BMI088_AccelOk(void);

/** @brief 陀螺仪是否可用（ID 校验通过） */
uint8_t BMI088_GyroOk(void);


/*==============================================================================
 * 调试用：直接读写单个寄存器（bring-up 排查）
 *============================================================================*/

/** @brief 读陀螺仪任一寄存器 */
uint8_t BMI088_ReadGyroReg(uint8_t Reg);

/** @brief 读加速度计任一寄存器 */
uint8_t BMI088_ReadAccReg(uint8_t Reg);

/** @brief 写陀螺仪任一寄存器 */
void    BMI088_WriteGyroReg(uint8_t Reg, uint8_t Value);

/** @brief 写加速度计任一寄存器 */
void    BMI088_WriteAccReg(uint8_t Reg, uint8_t Value);

/* 陀螺仪常用寄存器地址（调试时用） */
#define BMI088_GYRO_R_RANGE     0x0FU
#define BMI088_GYRO_R_BANDWIDTH 0x10U
#define BMI088_GYRO_R_LPM1      0x11U

#endif /* __BSP_BMI088_H */

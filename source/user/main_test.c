/**
  ******************************************************************************
  * @file    user/main_test.c
  * @brief   F401 最小测试：只跑 BMI088 + OLED（软件 SPI / bit-bang）
  *
  *          用途：把菜单、蓝牙、NRF、UI 全部排除，只验证"这颗模块 + 这块板子"
  *          能不能读出 CHIP_ID、能不能出数据。
  *
  *          ★ 和主工程的区别（这就是本测试的意义）：
  *              - 不用硬件 SPI2，改用**软件 bit-bang**（和 103 板上那版一致，
  *                CONFIG.b 那版在 103 上稳定读到 1E/0F）；
  *              - **运行时把 SPI 模式 0/1/2/3 全扫一遍**，不预设模式；
  *              - 不初始化 NRF24 / 蓝牙 / 按键 / 蜂鸣器，只留 OLED。
  *
  *          接线（全部取自 bsp_pinout.h）：
  *              PC2 MISO(SDO)   PC3 MOSI(SDA)   PB10 SCK
  *              PB1 CSA（加速度计片选）   PB0 CSG（陀螺片选）
  *              PA8 OLED SCL    PC9 OLED SDA
  *
  *          用法：在 Keil 的 C/C++ → Define 里加 `APP_USE_IMU_TEST=1`，
  *                重新编译烧写即可（main.c 顶部会自动转到这个测试）。
  *                改回 0 就恢复原来的菜单程序。
  ******************************************************************************
  */

#include "stm32f4xx.h"

#include "bsp_clock.h"
#include "bsp_debug.h"
#include "bsp_pinout.h"
#include "bsp_oled.h"

#include <stdio.h>
#include <string.h>

/*==============================================================================
 * 可改参数
 *============================================================================*/

/** @brief 半位延时(us)：1us ≈ 500kHz 的软件 SPI，和 103 板上那版一致 */
#define BIT_DELAY_US      1U

/** @brief 采样/刷新周期(ms) */
#define TEST_PERIOD_MS    200U

#define ACC_ID_EXPECT     0x1EU
#define GYRO_ID_EXPECT    0x0FU

/* 上电默认量程（不配置寄存器时） */
#define ACC_G_PER_LSB     (3.0f / 32768.0f)
#define GYRO_DPS_PER_LSB  (2000.0f / 32768.0f)

/*==============================================================================
 * 引脚（**全部**用 bsp_pinout.h 的宏，和主工程共用同一套定义）
 *   SCK  = SPI2_SCK_PIN   -> PB10
 *   MOSI = SPI2_MOSI_PIN  -> PC3
 *   MISO = SPI2_MISO_PIN  -> PC2
 *   CSA  = BMI_CSA_PIN    -> PB1
 *   CSG  = BMI_CSG_PIN    -> PB0（若开了 BMI_GYRO_CS_ON_PC7 则是 PC7）
 *   OLED = 由 OLED_Init() 按 bsp_pinout.h 配置（PA8/PC9）
 *============================================================================*/

static void bb_sck(uint8_t v)
{
    if (v != 0U) { GPIO_SetBits(SPI2_SCK_PORT, SPI2_SCK_PIN); }
    else         { GPIO_ResetBits(SPI2_SCK_PORT, SPI2_SCK_PIN); }
}

static void bb_mosi(uint8_t v)
{
    if (v != 0U) { GPIO_SetBits(SPI2_MOSI_PORT, SPI2_MOSI_PIN); }
    else         { GPIO_ResetBits(SPI2_MOSI_PORT, SPI2_MOSI_PIN); }
}

static uint8_t bb_miso(void)
{
    return (GPIO_ReadInputDataBit(SPI2_MISO_PORT, SPI2_MISO_PIN) != 0U) ? 1U : 0U;
}

static void bb_cs(uint8_t IsAccel, uint8_t Level)
{
    GPIO_TypeDef *port = (IsAccel != 0U) ? BMI_CSA_PORT : BMI_CSG_PORT;
    uint16_t      pin  = (IsAccel != 0U) ? BMI_CSA_PIN  : BMI_CSG_PIN;

    if (Level != 0U) { GPIO_SetBits(port, pin); }
    else             { GPIO_ResetBits(port, pin); }
}

/**
  * @brief  软件 SPI 引脚初始化
  * @note   SCK/MOSI/两个 CS = 推挽输出；MISO = 上拉输入
  */
static void bb_pins_init(void)
{
    GPIO_InitTypeDef gpio;

    /* 端口时钟也全部从 bsp_pinout.h 取，保证和主工程完全同步（换脚时一处改） */
    RCC_AHB1PeriphClockCmd(SPI2_SCK_GPIO_CLK | SPI2_MOSI_GPIO_CLK | SPI2_MISO_GPIO_CLK |
                           BMI_CSA_GPIO_CLK | BMI_CSG_GPIO_CLK, ENABLE);

    /* 先把空闲电平摆好，再切成输出 */
    GPIO_SetBits(SPI2_SCK_PORT, SPI2_SCK_PIN);
    GPIO_SetBits(SPI2_MOSI_PORT, SPI2_MOSI_PIN);
    GPIO_SetBits(BMI_CSA_PORT, BMI_CSA_PIN);
    GPIO_SetBits(BMI_CSG_PORT, BMI_CSG_PIN);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_High_Speed;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;

    gpio.GPIO_Pin = SPI2_SCK_PIN;
    GPIO_Init(SPI2_SCK_PORT, &gpio);

    gpio.GPIO_Pin = SPI2_MOSI_PIN;
    GPIO_Init(SPI2_MOSI_PORT, &gpio);

    gpio.GPIO_Pin = BMI_CSA_PIN;
    GPIO_Init(BMI_CSA_PORT, &gpio);

    gpio.GPIO_Pin = BMI_CSG_PIN;
    GPIO_Init(BMI_CSG_PORT, &gpio);

    /* MISO：上拉输入（芯片不驱动时读 1，判断"没人应答"很直观） */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode = GPIO_Mode_IN;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    gpio.GPIO_Pin  = SPI2_MISO_PIN;
    GPIO_Init(SPI2_MISO_PORT, &gpio);

    GPIO_SetBits(BMI_CSA_PORT, BMI_CSA_PIN);
    GPIO_SetBits(BMI_CSG_PORT, BMI_CSG_PIN);
}

/*==============================================================================
 * 软件 SPI 收发（运行时可切模式）
 *============================================================================*/

static void spi_idle(uint8_t Mode)
{
    bb_sck((Mode >= 2U) ? 1U : 0U);             /* mode 2/3 空闲高 */
}

static uint8_t spi_xfer(uint8_t Data, uint8_t Mode)
{
    uint8_t i;
    uint8_t r = 0U;

    for (i = 0U; i < 8U; i++)
    {
        uint8_t bit = (uint8_t)(((Data & 0x80U) != 0U) ? 1U : 0U);

        Data = (uint8_t)(Data << 1);

        switch (Mode)
        {
            case 0U:    /* CPOL=0 CPHA=0 */
                bb_mosi(bit);
                BSP_Delay_Us(BIT_DELAY_US);
                bb_sck(1U);
                BSP_Delay_Us(BIT_DELAY_US);
                if (bb_miso() != 0U) { r = (uint8_t)(r | (uint8_t)(0x80U >> i)); }
                bb_sck(0U);
                BSP_Delay_Us(BIT_DELAY_US);
                break;

            case 1U:    /* CPOL=0 CPHA=1 */
                bb_sck(1U);
                BSP_Delay_Us(BIT_DELAY_US);
                bb_mosi(bit);
                BSP_Delay_Us(BIT_DELAY_US);
                bb_sck(0U);
                BSP_Delay_Us(BIT_DELAY_US);
                if (bb_miso() != 0U) { r = (uint8_t)(r | (uint8_t)(0x80U >> i)); }
                break;

            case 2U:    /* CPOL=1 CPHA=0 */
                bb_mosi(bit);
                BSP_Delay_Us(BIT_DELAY_US);
                bb_sck(0U);
                BSP_Delay_Us(BIT_DELAY_US);
                if (bb_miso() != 0U) { r = (uint8_t)(r | (uint8_t)(0x80U >> i)); }
                bb_sck(1U);
                BSP_Delay_Us(BIT_DELAY_US);
                break;

            default:    /* mode 3：CPOL=1 CPHA=1 */
                bb_sck(0U);
                BSP_Delay_Us(BIT_DELAY_US);
                bb_mosi(bit);
                BSP_Delay_Us(BIT_DELAY_US);
                bb_sck(1U);
                BSP_Delay_Us(BIT_DELAY_US);
                if (bb_miso() != 0U) { r = (uint8_t)(r | (uint8_t)(0x80U >> i)); }
                break;
        }
    }

    return r;
}

/*==============================================================================
 * BMI088 寄存器读（加速度计多一个哑字节）
 *============================================================================*/

static uint8_t bmi_read_reg(uint8_t IsAccel, uint8_t Reg, uint8_t Mode)
{
    uint8_t v;

    spi_idle(Mode);
    bb_cs(IsAccel, 0U);
    BSP_Delay_Us(BIT_DELAY_US);

    (void)spi_xfer((uint8_t)(Reg | 0x80U), Mode);
    if (IsAccel != 0U)
    {
        (void)spi_xfer(0x00U, Mode);            /* 哑字节 */
    }
    v = spi_xfer(0x00U, Mode);

    bb_cs(IsAccel, 1U);
    BSP_Delay_Us(2U);

    return v;
}

static int16_t bmi_read_i16(uint8_t IsAccel, uint8_t RegLsb, uint8_t Mode)
{
    uint8_t lo = bmi_read_reg(IsAccel, RegLsb, Mode);
    uint8_t hi = bmi_read_reg(IsAccel, (uint8_t)(RegLsb + 1U), Mode);

    return (int16_t)(((uint16_t)hi << 8) | (uint16_t)lo);
}

/*==============================================================================
 * 主测试
 *============================================================================*/

/**
  * @brief  把放大 100 倍的整数写成固定 5 字符（" 1.23" / "-0.03"）
  */
static const char *fx2(int32_t V100, char *Buf)
{
    uint32_t a;
    char     sign = ' ';

    if (V100 < 0)
    {
        sign = '-';
        a    = (uint32_t)(-V100);
    }
    else
    {
        a = (uint32_t)V100;
    }

    (void)snprintf(Buf, 10U, "%c%lu.%02lu",
                   sign, (unsigned long)(a / 100U), (unsigned long)(a % 100U));

    return Buf;
}

/** @brief 刷 4 行 + 整屏刷新（F401 的驱动是带显存的，必须 Refresh） */
static void oled_4lines(const char *L1, const char *L2, const char *L3, const char *L4)
{
    OLED_Clear();
    OLED_ShowString(1, 1, L1);
    OLED_ShowString(2, 1, L2);
    OLED_ShowString(3, 1, L3);
    OLED_ShowString(4, 1, L4);
    OLED_Refresh();
}

int imu_test_main(void)
{
    GPIO_InitTypeDef gpio;
    uint8_t  mode;
    uint8_t  use_mode = 0xFFU;
    uint8_t  acc_id;
    uint8_t  gyro_id;
    uint8_t  acc_ids[4]  = { 0U, 0U, 0U, 0U };
    uint8_t  gyro_ids[4] = { 0U, 0U, 0U, 0U };
    char     l1[20];
    char     l2[20];
    char     l3[20];
    char     l4[20];
    char     b1[10];
    char     b2[10];
    char     b3[10];

    /* ---- 1. 时钟 / 延时 / 节拍 ---- */
    BSP_Debug_Init();
    BSP_Clock_Init();
    BSP_Delay_Init();
    BSP_Tick_Init();

    /* ---- 2. OLED ---- */
    (void)OLED_Init();
    OLED_Clear();
    OLED_ShowString(1, 1, "IMU TEST (bitbang)");
    OLED_ShowString(2, 1, "PC2/PC3/PB10 SPI");
    OLED_ShowString(3, 1, "CS: PB1/PB0");
    OLED_ShowString(4, 1, "scanning modes...");
    OLED_Refresh();

    /* ---- 3. 软件 SPI 引脚 ---- */
    bb_pins_init();
    BSP_Delay_Ms(100);

    /* ---- 4. 四个模式各读一次 ID ---- */
    for (mode = 0U; mode < 4U; mode++)
    {
        acc_id  = bmi_read_reg(1U, 0x00U, mode);
        gyro_id = bmi_read_reg(0U, 0x00U, mode);

        acc_ids[mode]  = acc_id;
        gyro_ids[mode] = gyro_id;

        if ((use_mode == 0xFFU) &&
            (acc_id == ACC_ID_EXPECT) && (gyro_id == GYRO_ID_EXPECT))
        {
            use_mode = mode;
        }

        (void)snprintf(l4, sizeof(l4), "M%u: %02X/%02X%s",
                       (unsigned int)mode,
                       (unsigned int)acc_id,
                       (unsigned int)gyro_id,
                       ((acc_id == ACC_ID_EXPECT) && (gyro_id == GYRO_ID_EXPECT)) ? " OK" : "");

        OLED_Clear();
        OLED_ShowString(1, 1, "IMU TEST (bitbang)");
        OLED_ShowString(2, 1, "scanning modes...");
        OLED_ShowString(3, 1, l4);
        OLED_Refresh();

        BSP_Delay_Ms(300);
    }

    /* ---- 5. 结果汇总：不管成没成，都把 4 个模式的 ID 列出来 ---- */
    (void)snprintf(l2, sizeof(l2), "A:%02X%02X%02X%02X",
                   (unsigned int)acc_ids[0], (unsigned int)acc_ids[1],
                   (unsigned int)acc_ids[2], (unsigned int)acc_ids[3]);
    (void)snprintf(l3, sizeof(l3), "G:%02X%02X%02X%02X",
                   (unsigned int)gyro_ids[0], (unsigned int)gyro_ids[1],
                   (unsigned int)gyro_ids[2], (unsigned int)gyro_ids[3]);

    if (use_mode == 0xFFU)
    {
        /* 一个都没通：屏上留证据，死循环不再刷屏（避免看不出问题） */
        (void)snprintf(l1, sizeof(l1), "NO LINK (all)");
        (void)snprintf(l4, sizeof(l4), "check SCK/MISO/CS");

        oled_4lines(l1, l2, l3, l4);

        while (1)
        {
            BSP_Delay_Ms(500);
        }
    }

    /* ---- 6. 用能工作的模式：配置传感器，然后循环显示数据 ---- */
    (void)snprintf(l1, sizeof(l1), "MODE %u  %02X/%02X",
                   (unsigned int)use_mode,
                   (unsigned int)acc_ids[use_mode],
                   (unsigned int)gyro_ids[use_mode]);

    /* 加速度计：离开 suspend 并开始采样（不配这一步数据不会变） */
    bb_cs(1U, 0U); BSP_Delay_Us(2U);
    (void)spi_xfer(0x7EU & 0x7FU, use_mode); (void)spi_xfer(0xB6U, use_mode);
    bb_cs(1U, 1U); BSP_Delay_Ms(10U);

    bb_cs(1U, 0U); BSP_Delay_Us(2U);
    (void)spi_xfer(0x7CU & 0x7FU, use_mode); (void)spi_xfer(0x00U, use_mode);
    bb_cs(1U, 1U); BSP_Delay_Ms(2U);

    bb_cs(1U, 0U); BSP_Delay_Us(2U);
    (void)spi_xfer(0x7DU & 0x7FU, use_mode); (void)spi_xfer(0x04U, use_mode);
    bb_cs(1U, 1U); BSP_Delay_Ms(60U);

    /* 陀螺仪：普通模式 */
    bb_cs(0U, 0U); BSP_Delay_Us(2U);
    (void)spi_xfer(0x11U & 0x7FU, use_mode); (void)spi_xfer(0x00U, use_mode);
    bb_cs(0U, 1U); BSP_Delay_Ms(60U);

    while (1)
    {
        int16_t ax = bmi_read_i16(1U, 0x12U, use_mode);
        int16_t ay = bmi_read_i16(1U, 0x14U, use_mode);
        int16_t az = bmi_read_i16(1U, 0x16U, use_mode);
        int16_t gx = bmi_read_i16(0U, 0x02U, use_mode);
        int16_t gy = bmi_read_i16(0U, 0x04U, use_mode);
        int16_t gz = bmi_read_i16(0U, 0x06U, use_mode);

        int32_t ax_c = (int32_t)((float)ax * ACC_G_PER_LSB * 100.0f);
        int32_t ay_c = (int32_t)((float)ay * ACC_G_PER_LSB * 100.0f);
        int32_t az_c = (int32_t)((float)az * ACC_G_PER_LSB * 100.0f);

        (void)snprintf(l3, sizeof(l3), "a%s%s%s",
                       fx2(ax_c, b1), fx2(ay_c, b2), fx2(az_c, b3));
        (void)snprintf(l4, sizeof(l4), "r%4d%4d%4d",
                       (int)((float)gx * GYRO_DPS_PER_LSB),
                       (int)((float)gy * GYRO_DPS_PER_LSB),
                       (int)((float)gz * GYRO_DPS_PER_LSB));

        OLED_Clear();
        OLED_ShowString(1, 1, l1);
        OLED_ShowString(2, 1, l2);              /* 四个模式的加速度 ID */
        OLED_ShowString(3, 1, l3);
        OLED_ShowString(4, 1, l4);
        OLED_Refresh();

        BSP_Delay_Ms(TEST_PERIOD_MS);
    }
}

/**
  ******************************************************************************
  * @file    User/main.c
  * @brief   BMI088 SPI 测试工程（STM32F103 + 软件 SPI，用来验证模块本身）
  *
  *          为什么要有这个工程：
  *            主控板（F401）上 BMI088 一直读回 FF/FF，怀疑是模块的接口选择
  *            （PS 脚 / 板上那个 IIC 焊桥）不对。这块 103 板是"确定好的"，
  *            用它跑一遍就能判断到底是模块的问题还是主控板的问题。
  *
  *          本程序做三件事，全部从 USART1(115200 8N1) 打印：
  *            1. 把 SPI 模式 0/1/2/3 全试一遍，各读一次 ID 并打印
  *               —— 正常应该有一个模式读出 "ACC_ID=1E GYRO_ID=0F"
  *            2. 用能工作的那个模式把两颗芯片配成正常输出
  *            3. 每 100ms 打印一行 FireWater 格式的数据（可直接喂 VOFA+）
  *
  *          接线（和官方驱动 _MySPI_.h 一致，改接线只改下面几个宏）：
  *              PA5  SCK
  *              PA7  MOSI (SDA)
  *              PA6  MISO (SDO)   ← 输入，内部上拉
  *              PA4  CS   (加速度计 CSB1)
  *              PA3  CS2  (陀螺仪   CSB2)
  *              PA9  USART1_TX -> USB-TTL 的 RX
  *              PA10 USART1_RX
  *              PB6  OLED SCL / PB7 OLED SDA（128x64 SSD1306，模块自带 4.7k 上拉）
  *              3V3 / GND 一定要共地
  *
  *          ★ 如果 4 个模式全是 FF/FF，先别怀疑代码，查模块的 **PS 脚**：
  *            BMI088 第 7 脚 PS = 3V3 才是 SPI 模式，接 GND 是 I2C 模式，
  *            悬空（约 1.6V）会时好时坏。模块上标着 IIC 的那个焊盘/0Ω 电阻
  *            就是选这个的（官方驱动 README 里"图8 把这个电阻改到这个地方"）。
  ******************************************************************************
  */

#include "stm32f10x.h"
#include "oled.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/*==============================================================================
 * 接线 / 可改参数
 *============================================================================*/

#define SPI_PORT          GPIOA

#define PIN_CS_ACC        GPIO_Pin_4       /* 加速度计片选 CSB1 */
#define PIN_CS_GYRO       GPIO_Pin_3       /* 陀螺仪片选   CSB2 */
#define PIN_SCK           GPIO_Pin_5
#define PIN_MOSI          GPIO_Pin_7
#define PIN_MISO          GPIO_Pin_6

/** @brief 板上有 PC13 的 LED 就设 1（蓝皮板是低电平点亮），没有就保持 0 */
#ifndef TEST_HAVE_LED
#define TEST_HAVE_LED     0
#endif

/** @brief 打印周期(ms) */
#define REPORT_PERIOD_MS  100U

/** @brief 半位延时(us)：1us ≈ 500kHz 的软件 SPI，稳比快重要 */
#define BIT_DELAY_US      1U

/* 期望的 CHIP_ID */
#define ACC_ID_EXPECT     0x1EU
#define GYRO_ID_EXPECT    0x0FU

/* 不配置寄存器时的上电默认量程 */
#define ACC_G_PER_LSB     (3.0f / 32768.0f)     /* ±3g */
#define GYRO_DPS_PER_LSB  (2000.0f / 32768.0f)  /* ±2000dps */

/*==============================================================================
 * 底层：延时 / 引脚
 *============================================================================*/

static void delay_us(uint32_t us)
{
    volatile uint32_t i;

    while (us > 0U)
    {
        for (i = 0U; i < 10U; i++)      /* @72MHz 约 1us；精度不重要，够慢就行 */
        {
        }
        us--;
    }
}

static void delay_ms(uint32_t ms)
{
    while (ms > 0U)
    {
        delay_us(1000U);
        ms--;
    }
}

static void pin_cs_acc(uint8_t Level)
{
    if (Level != 0U) { GPIO_SetBits(SPI_PORT, PIN_CS_ACC); }
    else             { GPIO_ResetBits(SPI_PORT, PIN_CS_ACC); }
}

static void pin_cs_gyro(uint8_t Level)
{
    if (Level != 0U) { GPIO_SetBits(SPI_PORT, PIN_CS_GYRO); }
    else             { GPIO_ResetBits(SPI_PORT, PIN_CS_GYRO); }
}

static void pin_sck(uint8_t Level)
{
    if (Level != 0U) { GPIO_SetBits(SPI_PORT, PIN_SCK); }
    else             { GPIO_ResetBits(SPI_PORT, PIN_SCK); }
}

static void pin_mosi(uint8_t Level)
{
    if (Level != 0U) { GPIO_SetBits(SPI_PORT, PIN_MOSI); }
    else             { GPIO_ResetBits(SPI_PORT, PIN_MOSI); }
}

static uint8_t pin_miso(void)
{
    return (GPIO_ReadInputDataBit(SPI_PORT, PIN_MISO) != 0U) ? 1U : 0U;
}

/*==============================================================================
 * 软件 SPI（运行时可切模式，一次就能把 0~3 全试完）
 *============================================================================*/

/**
  * @brief  把 SCK 置于该模式的空闲电平
  * @note   mode 0/1: CPOL=0 -> 空闲低；mode 2/3: CPOL=1 -> 空闲高
  */
static void spi_idle(uint8_t Mode)
{
    pin_sck((Mode >= 2U) ? 1U : 0U);
}

/**
  * @brief  收发一个字节（MSB 先行）
  * @param  Mode 0/1/2/3，与官方驱动 _MySPI_.c 的四种时序一一对应
  */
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
            case 0U:    /* CPOL=0 CPHA=0：MOSI 先摆好，SCK 上升沿采样 */
                pin_mosi(bit);
                delay_us(BIT_DELAY_US);
                pin_sck(1U);
                delay_us(BIT_DELAY_US);
                if (pin_miso() != 0U) { r = (uint8_t)(r | (uint8_t)(0x80U >> i)); }
                pin_sck(0U);
                delay_us(BIT_DELAY_US);
                break;

            case 1U:    /* CPOL=0 CPHA=1：SCK 先拉高，MOSI 摆好，下降沿采样 */
                pin_sck(1U);
                delay_us(BIT_DELAY_US);
                pin_mosi(bit);
                delay_us(BIT_DELAY_US);
                pin_sck(0U);
                delay_us(BIT_DELAY_US);
                if (pin_miso() != 0U) { r = (uint8_t)(r | (uint8_t)(0x80U >> i)); }
                break;

            case 2U:    /* CPOL=1 CPHA=0：MOSI 摆好，SCK 下降沿采样 */
                pin_mosi(bit);
                delay_us(BIT_DELAY_US);
                pin_sck(0U);
                delay_us(BIT_DELAY_US);
                if (pin_miso() != 0U) { r = (uint8_t)(r | (uint8_t)(0x80U >> i)); }
                pin_sck(1U);
                delay_us(BIT_DELAY_US);
                break;

            default:    /* mode 3：SCK 先拉低，MOSI 摆好，上升沿采样 */
                pin_sck(0U);
                delay_us(BIT_DELAY_US);
                pin_mosi(bit);
                delay_us(BIT_DELAY_US);
                pin_sck(1U);
                delay_us(BIT_DELAY_US);
                if (pin_miso() != 0U) { r = (uint8_t)(r | (uint8_t)(0x80U >> i)); }
                break;
        }
    }

    return r;
}

/*==============================================================================
 * BMI088 寄存器读写（一次一个字节，简单可靠）
 *============================================================================*/

static void bmi_cs(uint8_t IsAccel, uint8_t Level)
{
    if (IsAccel != 0U) { pin_cs_acc(Level); }
    else               { pin_cs_gyro(Level); }
}

/**
  * @brief  读一个寄存器
  * @note   加速度计**多一个哑字节**（发完地址后第一个字节无效），陀螺仪没有
  */
static uint8_t bmi_read_reg(uint8_t IsAccel, uint8_t Reg, uint8_t Mode)
{
    uint8_t v;

    spi_idle(Mode);
    bmi_cs(IsAccel, 0U);
    delay_us(BIT_DELAY_US);

    (void)spi_xfer((uint8_t)(Reg | 0x80U), Mode);
    if (IsAccel != 0U)
    {
        (void)spi_xfer(0x00U, Mode);            /* 哑字节，丢掉 */
    }
    v = spi_xfer(0x00U, Mode);

    bmi_cs(IsAccel, 1U);
    delay_us(2U);

    return v;
}

static void bmi_write_reg(uint8_t IsAccel, uint8_t Reg, uint8_t Value, uint8_t Mode)
{
    spi_idle(Mode);
    bmi_cs(IsAccel, 0U);
    delay_us(BIT_DELAY_US);

    (void)spi_xfer((uint8_t)(Reg & 0x7FU), Mode);
    (void)spi_xfer(Value, Mode);

    bmi_cs(IsAccel, 1U);
    delay_us(2U);
}

/** @brief 读一个 16 位有符号量（LSB 在前） */
static int16_t bmi_read_i16(uint8_t IsAccel, uint8_t RegLsb, uint8_t Mode)
{
    uint8_t lo = bmi_read_reg(IsAccel, RegLsb, Mode);
    uint8_t hi = bmi_read_reg(IsAccel, (uint8_t)(RegLsb + 1U), Mode);

    return (int16_t)(((uint16_t)hi << 8) | (uint16_t)lo);
}

/*==============================================================================
 * USART1 + 打印
 *============================================================================*/

static void uart1_init(uint32_t Baud)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef usart;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_9;               /* TX */
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin   = GPIO_Pin_10;              /* RX */
    gpio.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    usart.USART_BaudRate            = Baud;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &usart);

    USART_Cmd(USART1, ENABLE);
}

static void uart1_putc(uint8_t Ch)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART1, Ch);
}

/** @brief printf 风格（只用 %s %u %d %ld %02X，不依赖浮点打印） */
static void uart1_printf(const char *Fmt, ...)
{
    char    buf[128];
    va_list ap;
    int     n;
    int     i;

    va_start(ap, Fmt);
    n = vsnprintf(buf, sizeof(buf), Fmt, ap);
    va_end(ap);

    if (n <= 0)
    {
        return;
    }
    if (n > (int)sizeof(buf) - 1)
    {
        n = (int)sizeof(buf) - 1;
    }

    for (i = 0; i < n; i++)
    {
        uart1_putc((uint8_t)buf[i]);
    }
}

/**
  * @brief 打定点小数（绕开 printf 的浮点支持，MicroLIB 也能用）
  * @param V1000 放大 1000 倍后的整数，例如 -1234 打成 "-1.234"
  * @note  负小数要单独处理符号，否则 -0.034 会被打成 "0.034"
  */
static void uart_fx3(int32_t V1000)
{
    uint32_t a;

    if (V1000 < 0)
    {
        uart1_printf("-");
        a = (uint32_t)(-V1000);
    }
    else
    {
        a = (uint32_t)V1000;
    }
    uart1_printf("%lu.%03lu", (unsigned long)(a / 1000U), (unsigned long)(a % 1000U));
}

static void uart_fx2(int32_t V100)
{
    uint32_t a;

    if (V100 < 0)
    {
        uart1_printf("-");
        a = (uint32_t)(-V100);
    }
    else
    {
        a = (uint32_t)V100;
    }
    uart1_printf("%lu.%02lu", (unsigned long)(a / 100U), (unsigned long)(a % 100U));
}

/**
  * @brief  把放大 100 倍的整数写成固定 5 字符：" 1.23" / "-0.03"
  * @param  Buf 至少 10 字节
  */
static const char *fx2_str(int32_t V100, char *Buf)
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

/*==============================================================================
 * OLED 显示（只在文字变化时才刷，省 I2C 时间）
 *============================================================================*/

static char s_oled_cache[OLED_ROWS][OLED_COLS + 1U];

/**
  * @brief  在第 Line 行显示一行，内容没变就不重刷
  */
static void oled_line(uint8_t Line, const char *Fmt, ...)
{
    char    buf[32];
    va_list ap;

    if (Line >= OLED_ROWS)
    {
        return;
    }

    va_start(ap, Fmt);
    (void)vsnprintf(buf, sizeof(buf), Fmt, ap);
    va_end(ap);

    if (strncmp(s_oled_cache[Line], buf, OLED_COLS) == 0)
    {
        return;                                 /* 没变，不刷 */
    }

    (void)strncpy(s_oled_cache[Line], buf, OLED_COLS);
    s_oled_cache[Line][OLED_COLS] = '\0';

    oled_show(Line, buf);
}

/*==============================================================================
 * 引脚初始化
 *============================================================================*/

static void bmi_pins_init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    /* SCK / MOSI / 两个 CS：推挽输出，先都置成"不选中 + 空闲" */
    GPIO_SetBits(SPI_PORT, PIN_SCK);
    GPIO_SetBits(SPI_PORT, PIN_MOSI);
    GPIO_SetBits(SPI_PORT, PIN_CS_ACC);
    GPIO_SetBits(SPI_PORT, PIN_CS_GYRO);

    gpio.GPIO_Pin   = PIN_SCK | PIN_MOSI | PIN_CS_ACC | PIN_CS_GYRO;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(SPI_PORT, &gpio);

    /* MISO：上拉输入（芯片没驱动时不会乱跳） */
    gpio.GPIO_Pin  = PIN_MISO;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(SPI_PORT, &gpio);

#if (TEST_HAVE_LED != 0)
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
    gpio.GPIO_Pin   = GPIO_Pin_13;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOC, &gpio);
    GPIO_SetBits(GPIOC, GPIO_Pin_13);           /* 低电平点亮，默认灭 */
#endif
}

static void led_toggle(void)
{
#if (TEST_HAVE_LED != 0)
    static uint8_t on = 0U;

    on ^= 1U;
    if (on != 0U) { GPIO_ResetBits(GPIOC, GPIO_Pin_13); }
    else          { GPIO_SetBits(GPIOC, GPIO_Pin_13); }
#endif
}

/*==============================================================================
 * 测试主体
 *============================================================================*/

/* 初始化后回读到的配置（用来确认真的写进去了） */
static uint8_t s_acc_conf     = 0U;
static uint8_t s_acc_range    = 0U;
static uint8_t s_acc_pwr_conf = 0U;
static uint8_t s_acc_pwr_ctrl = 0U;

/**
  * @brief  按官方驱动 bmi088_register_init() 的时序把两颗芯片配成正常输出
  * @note   ★ "有数值但怎么动都不变" 的原因就在这套时序里：
  *         加速度计上电默认 PWR_CONF=0x03(挂起)、PWR_CTRL=0x00(不使能)，
  *         此时数据寄存器保持旧值、永远不刷新。
  *         必须 先 PWR_CONF=0x00(active) 再 PWR_CTRL=0x04(acc_en) 才会开始采样。
  *         最后再回读一遍，打印出来确认真的写进去了。
  */
static void bmi_startup(uint8_t Mode)
{
    /* ---- 加速度计：SOFTRESET -> CONF -> RANGE -> PWR_CONF -> PWR_CTRL ---- */
    bmi_write_reg(1U, 0x7EU, 0xB6U, Mode);      /* SOFTRESET */
    delay_ms(10);

    bmi_write_reg(1U, 0x40U, 0xA8U, Mode);      /* ACC_CONF: 100Hz + 正常滤波 */
    delay_ms(1);

    bmi_write_reg(1U, 0x41U, 0x00U, Mode);      /* ACC_RANGE: ±3g */
    delay_ms(1);

    bmi_write_reg(1U, 0x7CU, 0x00U, Mode);      /* PWR_CONF: active（默认 0x03 = 挂起） */
    delay_ms(1);

    bmi_write_reg(1U, 0x7DU, 0x04U, Mode);      /* PWR_CTRL: 使能加速度计 */
    delay_ms(50);

    /* ---- 陀螺仪：SOFTRESET -> RANGE -> BANDWIDTH -> LPM1 ---- */
    bmi_write_reg(0U, 0x14U, 0xB6U, Mode);      /* SOFTRESET */
    delay_ms(50);

    bmi_write_reg(0U, 0x0FU, 0x00U, Mode);      /* RANGE: ±2000dps */
    delay_ms(1);

    bmi_write_reg(0U, 0x10U, 0x05U, Mode);      /* BANDWIDTH: 100Hz / 12Hz */
    delay_ms(1);

    bmi_write_reg(0U, 0x11U, 0x00U, Mode);      /* LPM1: 普通模式 */
    delay_ms(50);

    /* ---- 回读校验（写不进去这里就露馅了） ---- */
    s_acc_conf     = bmi_read_reg(1U, 0x40U, Mode);
    s_acc_range    = bmi_read_reg(1U, 0x41U, Mode);
    s_acc_pwr_conf = bmi_read_reg(1U, 0x7CU, Mode);
    s_acc_pwr_ctrl = bmi_read_reg(1U, 0x7DU, Mode);
}

int main(void)
{
    uint8_t  mode;
    uint8_t  use_mode = 0xFFU;
    uint8_t  acc_id;
    uint8_t  gyro_id;
    uint8_t  acc_ids[4]  = { 0U, 0U, 0U, 0U };
    uint8_t  gyro_ids[4] = { 0U, 0U, 0U, 0U };
    uint32_t tick = 0U;

    uart1_init(115200);

    oled_init();                                /* 先把屏点起来，串口断了也能看 */
    oled_line(0U, "BMI088 TEST");
    oled_line(1U, "PB6=SCL PB7=SDA");
    oled_line(2U, "PA4=CSA PA3=CSG");
    oled_line(3U, "probing...");

    delay_ms(50);

    uart1_printf("\r\n\r\n");
    uart1_printf("========================================\r\n");
    uart1_printf(" BMI088 SPI test (STM32F103 / bit-bang)\r\n");
    uart1_printf("========================================\r\n");
    uart1_printf(" SCK=PA5  MOSI=PA7  MISO=PA6\r\n");
    uart1_printf(" CS_ACC=PA4  CS_GYRO=PA3\r\n");
    uart1_printf(" OLED: SCL=PB6 SDA=PB7\r\n");
    uart1_printf(" UART1=PA9/PA10 115200 8N1\r\n");
    uart1_printf("\r\n");

    bmi_pins_init();
    delay_ms(100);                              /* 上电稳定 */

    /* ---- 1. 四种 SPI 模式各读一次 ID ---- */
    uart1_printf("--- probe all SPI modes ---\r\n");

    for (mode = 0U; mode < 4U; mode++)
    {
        acc_id  = bmi_read_reg(1U, 0x00U, mode);
        gyro_id = bmi_read_reg(0U, 0x00U, mode);

        acc_ids[mode]  = acc_id;
        gyro_ids[mode] = gyro_id;

        uart1_printf(" mode %u : ACC_ID=%02X  GYRO_ID=%02X  %s\r\n",
                     (unsigned int)mode,
                     (unsigned int)acc_id,
                     (unsigned int)gyro_id,
                     ((acc_id == ACC_ID_EXPECT) && (gyro_id == GYRO_ID_EXPECT)) ? "<== OK" : "");

        oled_line(3U, "probing M%u...", (unsigned int)mode);

        if ((use_mode == 0xFFU) &&
            (acc_id == ACC_ID_EXPECT) && (gyro_id == GYRO_ID_EXPECT))
        {
            use_mode = mode;
        }

        delay_ms(30);
    }

    if (use_mode == 0xFFU)
    {
        uart1_printf("\r\n*** 四个模式都没读到 ID ***\r\n");
        uart1_printf("   1) 查模块第 7 脚 PS：必须接 3V3 才是 SPI 模式\r\n");
        uart1_printf("      （模块上标 IIC 的焊盘/0R 电阻就是选这个的）\r\n");
        uart1_printf("   2) PS 悬空约 1.6V，表现就是时好时坏\r\n");
        uart1_printf("   3) 查 CS/SCK/MOSI/MISO 四根线，以及 3V3 和 GND 共地\r\n");
        uart1_printf("\r\n   现在每秒重试一次……\r\n");

        /* 屏上把 4 个模式的 ID 全列出来，一眼看出是"全死"还是"某个模式活" */
        oled_line(0U, "BMI088 NO LINK");
        oled_line(1U, "ACC %02X %02X %02X %02X",
                  (unsigned int)acc_ids[0], (unsigned int)acc_ids[1],
                  (unsigned int)acc_ids[2], (unsigned int)acc_ids[3]);
        oled_line(2U, "GYR %02X %02X %02X %02X",
                  (unsigned int)gyro_ids[0], (unsigned int)gyro_ids[1],
                  (unsigned int)gyro_ids[2], (unsigned int)gyro_ids[3]);
        oled_line(3U, "check PS = 3V3");

        while (1)
        {
            delay_ms(1000);
            led_toggle();

            acc_id  = bmi_read_reg(1U, 0x00U, 0U);
            gyro_id = bmi_read_reg(0U, 0x00U, 0U);
            uart1_printf(" retry mode0 : ACC_ID=%02X GYRO_ID=%02X\r\n",
                         (unsigned int)acc_id, (unsigned int)gyro_id);

            if ((acc_id == ACC_ID_EXPECT) && (gyro_id == GYRO_ID_EXPECT))
            {
                uart1_printf(" -> 现在通了（说明接触/上电时序不稳，查焊接和 PS 脚）\r\n");
                acc_ids[0]  = acc_id;               /* 更新一下，屏上别还显示 FF */
                gyro_ids[0] = gyro_id;
                break;
            }
        }

        use_mode = 0U;
    }

    /* ---- 2. 配置成正常输出 ---- */
    uart1_printf("\r\n--- using SPI mode %u, enabling sensors ---\r\n",
                 (unsigned int)use_mode);

    bmi_startup(use_mode);

    /* 把回读结果打出来：PWR_CTRL 不是 04 就说明加速度计没真正使能 */
    uart1_printf(" readback: ACC_CONF=%02X RANGE=%02X PWR_CONF=%02X PWR_CTRL=%02X\r\n",
                 (unsigned int)s_acc_conf,
                 (unsigned int)s_acc_range,
                 (unsigned int)s_acc_pwr_conf,
                 (unsigned int)s_acc_pwr_ctrl);

    if (s_acc_pwr_ctrl != 0x04U)
    {
        uart1_printf(" *** PWR_CTRL 不是 04：加速度计没被打开，数据不会变化 ***\r\n");
        uart1_printf("     ID 能读到说明读没问题，但写入可能被吃掉：\r\n");
        uart1_printf("     换个能读到 ID 的模式再看这一行的回读值\r\n");
    }

    oled_line(0U, "BMI088 M%u %02X/%02X",
              (unsigned int)use_mode,
              (unsigned int)acc_ids[use_mode],
              (unsigned int)gyro_ids[use_mode]);
    oled_line(3U, "CFG %02X%02X %02X%02X",
              (unsigned int)s_acc_conf,
              (unsigned int)s_acc_range,
              (unsigned int)s_acc_pwr_conf,
              (unsigned int)s_acc_pwr_ctrl);

    uart1_printf(" time(ms) |  acc raw (x,y,z)         | gyro raw (x,y,z)\r\n");
    uart1_printf("----------+--------------------------+-------------------------\r\n");

    /* ---- 3. 循环打印 ---- */
    while (1)
    {
        int16_t ax = bmi_read_i16(1U, 0x12U, use_mode);
        int16_t ay = bmi_read_i16(1U, 0x14U, use_mode);
        int16_t az = bmi_read_i16(1U, 0x16U, use_mode);
        int16_t gx = bmi_read_i16(0U, 0x02U, use_mode);
        int16_t gy = bmi_read_i16(0U, 0x04U, use_mode);
        int16_t gz = bmi_read_i16(0U, 0x06U, use_mode);

        char b1[10];
        char b2[10];
        char b3[10];

        int32_t ax_c = (int32_t)((float)ax * ACC_G_PER_LSB * 100.0f);
        int32_t ay_c = (int32_t)((float)ay * ACC_G_PER_LSB * 100.0f);
        int32_t az_c = (int32_t)((float)az * ACC_G_PER_LSB * 100.0f);
        int32_t gx_c = (int32_t)((float)gx * GYRO_DPS_PER_LSB * 100.0f);
        int32_t gy_c = (int32_t)((float)gy * GYRO_DPS_PER_LSB * 100.0f);
        int32_t gz_c = (int32_t)((float)gz * GYRO_DPS_PER_LSB * 100.0f);

        /* 屏上第 2 行：加速度三轴（g，2 位小数，每格 5 字符）
         * 屏上第 3 行：陀螺三轴（dps，整数，每格 4 字符） */
        oled_line(1U, "a%s%s%s",
                  fx2_str(ax_c, b1), fx2_str(ay_c, b2), fx2_str(az_c, b3));
        oled_line(2U, "r%4d%4d%4d",
                  (int)(gx_c / 100), (int)(gy_c / 100), (int)(gz_c / 100));

        /* 每 10 行（约 1 秒）打一次原始值，方便判断"数据有没有在动" */
        if ((tick % 10U) == 0U)
        {
            led_toggle();
            uart1_printf(" %8lu | %6d %6d %6d   | %6d %6d %6d\r\n",
                         (unsigned long)(tick * REPORT_PERIOD_MS),
                         (int)ax, (int)ay, (int)az,
                         (int)gx, (int)gy, (int)gz);
        }

        /* 每行都有 FireWater 格式：accX,accY,accZ,gyroX,gyroY,gyroZ */
        uart_fx3((int32_t)((float)ax * ACC_G_PER_LSB * 1000.0f));
        uart1_printf(",");
        uart_fx3((int32_t)((float)ay * ACC_G_PER_LSB * 1000.0f));
        uart1_printf(",");
        uart_fx3((int32_t)((float)az * ACC_G_PER_LSB * 1000.0f));
        uart1_printf(",");
        uart_fx2((int32_t)((float)gx * GYRO_DPS_PER_LSB * 100.0f));
        uart1_printf(",");
        uart_fx2((int32_t)((float)gy * GYRO_DPS_PER_LSB * 100.0f));
        uart1_printf(",");
        uart_fx2((int32_t)((float)gz * GYRO_DPS_PER_LSB * 100.0f));
        uart1_printf("\r\n");

        tick++;
        delay_ms(REPORT_PERIOD_MS);
    }
}

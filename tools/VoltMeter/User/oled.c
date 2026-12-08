/**
  ******************************************************************************
  * @file    User/oled.c
  * @brief   SSD1306 OLED 驱动（128x64，软件 I2C，只写不读应答）
  *
  *          设计取舍：
  *            - 不做显存镜像，直接往屏上写；每行用 2 个 I2C 事务
  *              （上下两个 page 各连续写 128 字节），一行约 2.6ms；
  *            - 不做 ACK 检查：SSD1306 基本都是只写屏；
  *            - 引脚开漏输出 + 模块上的上拉电阻（0.96 寸模块都自带）。
  ******************************************************************************
  */

#include "oled.h"
#include "bsp_oled_font.h"

#include <string.h>

/*==============================================================================
 * 软件 I2C 底层
 *============================================================================*/

/** @brief 半周期延时（约 1us @72MHz）：软件 I2C 不怕慢，稳就行 */
static void i2c_delay(void)
{
    volatile uint32_t i = 10U;

    while (i > 0U)
    {
        i--;
    }
}

static void scl(uint8_t Level)
{
    if (Level != 0U) { GPIO_SetBits(OLED_SCL_PORT, OLED_SCL_PIN); }
    else             { GPIO_ResetBits(OLED_SCL_PORT, OLED_SCL_PIN); }
}

static void sda(uint8_t Level)
{
    if (Level != 0U) { GPIO_SetBits(OLED_SDA_PORT, OLED_SDA_PIN); }
    else             { GPIO_ResetBits(OLED_SDA_PORT, OLED_SDA_PIN); }
}

static void i2c_start(void)
{
    sda(1U);
    i2c_delay();
    scl(1U);
    i2c_delay();
    sda(0U);                    /* SCL 高电平期间 SDA 下降 = START */
    i2c_delay();
    scl(0U);
    i2c_delay();
}

static void i2c_stop(void)
{
    sda(0U);
    i2c_delay();
    scl(1U);
    i2c_delay();
    sda(1U);                    /* SCL 高电平期间 SDA 上升 = STOP */
    i2c_delay();
}

/** @brief 发一个字节（MSB 先行，第 9 个时钟的应答不检查） */
static void i2c_write(uint8_t Byte)
{
    uint8_t i;

    for (i = 0U; i < 8U; i++)
    {
        sda((uint8_t)(((Byte & 0x80U) != 0U) ? 1U : 0U));
        i2c_delay();
        scl(1U);
        i2c_delay();
        scl(0U);
        i2c_delay();

        Byte = (uint8_t)(Byte << 1);
    }

    /* 第 9 个时钟（应答位），不做判断 */
    sda(1U);
    i2c_delay();
    scl(1U);
    i2c_delay();
    scl(0U);
    i2c_delay();
}

/*==============================================================================
 * SSD1306 命令 / 数据
 *============================================================================*/

static void oled_cmd(uint8_t Cmd)
{
    i2c_start();
    i2c_write(OLED_I2C_ADDR);
    i2c_write(0x00U);                       /* 控制字节：后面是命令 */
    i2c_write(Cmd);
    i2c_stop();
}

/** @brief 连续写一串显存数据（控制字节 0x40） */
static void oled_data(const uint8_t *Buf, uint16_t Len)
{
    uint16_t i;

    i2c_start();
    i2c_write(OLED_I2C_ADDR);
    i2c_write(0x40U);                       /* 控制字节：后面是显存数据 */
    for (i = 0U; i < Len; i++)
    {
        i2c_write(Buf[i]);
    }
    i2c_stop();
}

/** @brief 设置显存写入位置（列 0~127，页 0~7） */
static void oled_pos(uint8_t Col, uint8_t Page)
{
    oled_cmd((uint8_t)(0xB0U | (Page & 0x07U)));            /* 页地址 */
    oled_cmd((uint8_t)(0x00U | (Col & 0x0FU)));             /* 列低 4 位 */
    oled_cmd((uint8_t)(0x10U | ((Col >> 4) & 0x0FU)));      /* 列高 4 位 */
}

/*==============================================================================
 * 对外接口
 *============================================================================*/

void oled_init(void)
{
    GPIO_InitTypeDef gpio;
    volatile uint32_t i;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_SetBits(OLED_SCL_PORT, OLED_SCL_PIN);
    GPIO_SetBits(OLED_SDA_PORT, OLED_SDA_PIN);

    gpio.GPIO_Pin   = OLED_SCL_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_OD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(OLED_SCL_PORT, &gpio);

    gpio.GPIO_Pin   = OLED_SDA_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_OD;
    GPIO_Init(OLED_SDA_PORT, &gpio);

    /* 等屏上电（SSD1306 内部需要复位时间） */
    for (i = 0U; i < 200000U; i++)
    {
    }

    oled_cmd(0xAEU);                     /* 关显示 */
    oled_cmd(0xD5U); oled_cmd(0x80U);    /* 时钟分频 */
    oled_cmd(0xA8U); oled_cmd(0x3FU);    /* 复用比 1/64 */
    oled_cmd(0xD3U); oled_cmd(0x00U);    /* 显示偏移 0 */
    oled_cmd(0x40U);                     /* 起始行 0 */
    oled_cmd(0x8DU); oled_cmd(0x14U);    /* 开内部电荷泵 */
    oled_cmd(0x20U); oled_cmd(0x00U);    /* 水平寻址模式 */
    oled_cmd(0xA1U);                     /* 段重映射（左右方向） */
    oled_cmd(0xC8U);                     /* COM 扫描方向（上下方向） */
    oled_cmd(0xDAU); oled_cmd(0x12U);    /* COM 引脚配置 */
    oled_cmd(0x81U); oled_cmd(0xCFU);    /* 对比度 */
    oled_cmd(0xD9U); oled_cmd(0xF1U);    /* 预充电周期 */
    oled_cmd(0xDBU); oled_cmd(0x40U);    /* VCOMH */
    oled_cmd(0xA4U);                     /* 显示跟随显存 */
    oled_cmd(0xA6U);                     /* 正常（非反白） */
    oled_cmd(0x2EU);                     /* 关闭滚动 */
    oled_cmd(0xAFU);                     /* 开显示 */

    oled_clear();
}

void oled_clear(void)
{
    uint8_t  zero[OLED_COLS * 8U];
    uint8_t  page;
    uint16_t i;

    for (i = 0U; i < (uint16_t)sizeof(zero); i++)
    {
        zero[i] = 0x00U;
    }

    for (page = 0U; page < OLED_PAGES; page++)
    {
        oled_pos(0U, page);
        oled_data(zero, (uint16_t)sizeof(zero));
    }
}

void oled_show(uint8_t Line, const char *Str)
{
    uint8_t  page_buf[OLED_COLS * 8U];
    char     txt[OLED_COLS + 1U];
    uint8_t  i;
    uint8_t  j;
    uint8_t  ch;
    uint16_t len = 0U;

    if (Line >= OLED_ROWS)
    {
        return;
    }

    /* 1. 把字符串裁/补成正好 OLED_COLS 个字符，避免短字符串留下残影 */
    if (Str != 0)
    {
        len = (uint16_t)strlen(Str);
    }
    if (len > OLED_COLS)
    {
        len = OLED_COLS;
    }

    for (i = 0U; i < OLED_COLS; i++)
    {
        txt[i] = (i < len) ? Str[i] : ' ';
    }
    txt[OLED_COLS] = '\0';

    /* 2. 上半页（字模前 8 字节） */
    for (i = 0U; i < OLED_COLS; i++)
    {
        ch = (uint8_t)txt[i];
        if ((ch < OLED_FONT_FIRST_CHAR) || (ch > OLED_FONT_LAST_CHAR))
        {
            ch = (uint8_t)' ';
        }
        for (j = 0U; j < 8U; j++)
        {
            page_buf[(uint16_t)i * 8U + j] = OLED_F8x16[ch - OLED_FONT_FIRST_CHAR][j];
        }
    }
    oled_pos(0U, (uint8_t)(Line * 2U));
    oled_data(page_buf, (uint16_t)sizeof(page_buf));

    /* 3. 下半页（字模后 8 字节） */
    for (i = 0U; i < OLED_COLS; i++)
    {
        ch = (uint8_t)txt[i];
        if ((ch < OLED_FONT_FIRST_CHAR) || (ch > OLED_FONT_LAST_CHAR))
        {
            ch = (uint8_t)' ';
        }
        for (j = 0U; j < 8U; j++)
        {
            page_buf[(uint16_t)i * 8U + j] = OLED_F8x16[ch - OLED_FONT_FIRST_CHAR][j + 8U];
        }
    }
    oled_pos(0U, (uint8_t)(Line * 2U + 1U));
    oled_data(page_buf, (uint16_t)sizeof(page_buf));
}

void oled_bar(uint8_t PageTop, uint8_t Percent)
{
    uint8_t  buf[128];
    uint16_t i;
    uint16_t on;

    if (PageTop > (OLED_PAGES - 2U))
    {
        PageTop = (uint8_t)(OLED_PAGES - 2U);
    }
    if (Percent > 100U)
    {
        Percent = 100U;
    }

    on = (uint16_t)(((uint32_t)128U * (uint32_t)Percent) / 100U);

    for (i = 0U; i < 128U; i++)
    {
        buf[i] = (i < on) ? 0xFFU : 0x00U;
    }

    oled_pos(0U, PageTop);
    oled_data(buf, 128U);
    oled_pos(0U, (uint8_t)(PageTop + 1U));
    oled_data(buf, 128U);
}

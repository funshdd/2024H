/**
  ******************************************************************************
  * @file    bsp/bsp_oled.c
  * @brief   OLED(SSD1306 128x64, 软件 I2C) 驱动实现
  *
  *          硬件连接（docs/pinout.txt）：
  *              PA8 -> OLED SCL
  *              PC9 -> OLED SDA
  *          引脚全部来自 bsp_pinout.h，改板时只改那个文件。
  ******************************************************************************
  */

#include "bsp_oled.h"
#include "bsp_oled_font.h"
#include "bsp_pinout.h"
#include "bsp_clock.h"

#include <stdarg.h>
#include <stdio.h>

/*------------------------------------------------------------------------------
 * 引脚操作（开漏输出：写 1 释放总线，写 0 拉低）
 *----------------------------------------------------------------------------*/
#define OLED_SCL_HIGH()     GPIO_SetBits(OLED_SCL_PORT, OLED_SCL_PIN)
#define OLED_SCL_LOW()      GPIO_ResetBits(OLED_SCL_PORT, OLED_SCL_PIN)
#define OLED_SDA_HIGH()     GPIO_SetBits(OLED_SDA_PORT, OLED_SDA_PIN)
#define OLED_SDA_LOW()      GPIO_ResetBits(OLED_SDA_PORT, OLED_SDA_PIN)
#define OLED_SDA_LEVEL()    GPIO_ReadInputDataBit(OLED_SDA_PORT, OLED_SDA_PIN)

/* 一个 I2C 半周期的延时（s_half_us 可运行中调整，见 OLED_SetI2CDelay） */
#define OLED_I2C_DELAY()    BSP_Delay_Us(s_half_us)

/* SSD1306 控制字节 */
#define OLED_CTRL_CMD       0x00U   /* 后续字节是命令 */
#define OLED_CTRL_DATA      0x40U   /* 后续字节是显存数据 */

/*------------------------------------------------------------------------------
 * 显存
 *   s_gram[page][x] 与 SSD1306 的 GDDRAM 布局完全一致：
 *   一个字节代表纵向 8 个像素，bit0 在最上面，页号 = y / 8。
 *----------------------------------------------------------------------------*/
static uint8_t s_gram[OLED_PAGE_NUM][OLED_WIDTH];

static uint8_t s_ack_error;     /* 写操作收到 NACK 的次数（0 表示通信正常） */
static uint8_t s_ack_check;     /* 1 = 可以用 IDR 读应答；0 = 本芯片读不到，不做判定 */
static uint8_t s_col_offset = (uint8_t)OLED_COLUMN_OFFSET_DEFAULT;  /* 列地址偏移 */
static uint8_t s_half_us    = (uint8_t)OLED_I2C_HALF_US;            /* I2C 半周期(us) */

/*==============================================================================
 * 软件 I2C 底层
 *============================================================================*/

/**
  * @brief  把 SCL/SDA 配成开漏输出并都释放为高电平
  */
static void OLED_I2C_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB1PeriphClockCmd(OLED_SCL_GPIO_CLK | OLED_SDA_GPIO_CLK, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_OD;     /* 开漏 + 内部上拉，标准 I2C 接法 */
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    gpio.GPIO_Speed = GPIO_Fast_Speed;   /* 50MHz，I2C 用足够 */

    gpio.GPIO_Pin = OLED_SCL_PIN;
    GPIO_Init(OLED_SCL_PORT, &gpio);
    gpio.GPIO_Pin = OLED_SDA_PIN;
    GPIO_Init(OLED_SDA_PORT, &gpio);

    OLED_SCL_HIGH();
    OLED_SDA_HIGH();
    OLED_I2C_DELAY();

    /* 自检：开漏输出下把 SDA 拉低，IDR 是否跟着变 0。
     * F1/F4 这类 GPIO 在输出模式仍保留输入施密特触发器，能读到真实引脚电平；
     * 万一某颗芯片读不到，就关掉应答判定，免得"屏是好的却报 NACK"。 */
    OLED_SDA_LOW();
    OLED_I2C_DELAY();
    s_ack_check = (OLED_SDA_LEVEL() == 0U) ? 1U : 0U;
    OLED_SDA_HIGH();
    OLED_I2C_DELAY();
}

/**
  * @brief  I2C 起始条件：SCL 高电平期间 SDA 由高变低
  */
static void OLED_I2C_Start(void)
{
    OLED_SDA_HIGH();
    OLED_I2C_DELAY();
    OLED_SCL_HIGH();
    OLED_I2C_DELAY();
    OLED_SDA_LOW();
    OLED_I2C_DELAY();
    OLED_SCL_LOW();          /* 钳住时钟，准备发第一个位 */
    OLED_I2C_DELAY();
}

/**
  * @brief  I2C 停止条件：SCL 高电平期间 SDA 由低变高
  */
static void OLED_I2C_Stop(void)
{
    OLED_SDA_LOW();
    OLED_I2C_DELAY();
    OLED_SCL_HIGH();
    OLED_I2C_DELAY();
    OLED_SDA_HIGH();
    OLED_I2C_DELAY();
}

/**
  * @brief  发送一个字节（高位在前），并读取从机应答
  * @retval 1 = 收到 ACK，0 = 收到 NACK
  */
static uint8_t OLED_I2C_WriteByte(uint8_t Byte)
{
    uint8_t i;
    uint8_t ack;

    for (i = 0; i < 8U; i++)
    {
        if ((Byte & 0x80U) != 0U)
        {
            OLED_SDA_HIGH();
        }
        else
        {
            OLED_SDA_LOW();
        }
        Byte <<= 1;
        OLED_I2C_DELAY();

        OLED_SCL_HIGH();     /* 从机在 SCL 高电平期间采样 */
        OLED_I2C_DELAY();
        OLED_SCL_LOW();
        OLED_I2C_DELAY();
    }

    /* 第 9 个时钟：主机释放 SDA，从机拉低表示应答 */
    OLED_SDA_HIGH();
    OLED_I2C_DELAY();
    OLED_SCL_HIGH();
    OLED_I2C_DELAY();
    ack = (OLED_SDA_LEVEL() == 0U) ? 1U : 0U;
    OLED_SCL_LOW();
    OLED_I2C_DELAY();

    /* 读不到真实电平时不做应答判定，一律当作 ACK */
    if (s_ack_check == 0U)
    {
        ack = 1U;
    }

    return ack;
}

/**
  * @brief  器件地址 + 控制字节，返回 ACK 结果
  */
static uint8_t OLED_I2C_StartFrame(uint8_t Control)
{
    uint8_t ok;

    OLED_I2C_Start();
    ok = OLED_I2C_WriteByte(OLED_I2C_ADDR);
    ok = (uint8_t)(OLED_I2C_WriteByte(Control) && ok);
    if (ok == 0U)
    {
        s_ack_error++;
    }
    return ok;
}

/**
  * @brief  连续写若干命令（一帧内发完，SSD1306 支持）
  */
static uint8_t OLED_WriteCmds(const uint8_t *Cmds, uint16_t Len)
{
    uint16_t i;
    uint8_t  ok;

    ok = OLED_I2C_StartFrame(OLED_CTRL_CMD);
    for (i = 0; i < Len; i++)
    {
        if (OLED_I2C_WriteByte(Cmds[i]) == 0U)
        {
            ok = 0U;
        }
    }
    OLED_I2C_Stop();

    if (ok == 0U)
    {
        s_ack_error++;
    }
    return ok;
}

/**
  * @brief  连续写若干显存数据（一帧内发完）
  */
static uint8_t OLED_WriteDatas(const uint8_t *Datas, uint16_t Len)
{
    uint16_t i;
    uint8_t  ok;

    ok = OLED_I2C_StartFrame(OLED_CTRL_DATA);
    for (i = 0; i < Len; i++)
    {
        if (OLED_I2C_WriteByte(Datas[i]) == 0U)
        {
            ok = 0U;
        }
    }
    OLED_I2C_Stop();

    if (ok == 0U)
    {
        s_ack_error++;
    }
    return ok;
}

/**
  * @brief  单条命令的便捷封装
  */
static void OLED_WriteCmd(uint8_t Cmd)
{
    (void)OLED_WriteCmds(&Cmd, 1U);
}

/**
  * @brief  设置显存写入起始位置（页模式寻址）
  * @param  Page 0~7  Col 0~127（会自动加上列偏移）
  */
static void OLED_SetCursor(uint8_t Page, uint8_t Col)
{
    uint8_t  cmds[3];
    uint16_t addr = (uint16_t)Col + (uint16_t)s_col_offset;

    /* 132 列 RAM 的屏最大列地址是 131，防止越界写进不该写的地方 */
    if (addr > 131U)
    {
        addr = 131U;
    }

    cmds[0] = (uint8_t)(0xB0U | (Page & 0x07U));                    /* 页地址 */
    cmds[1] = (uint8_t)(0x10U | (((uint8_t)addr & 0xF0U) >> 4));    /* 列地址高 4 位 */
    cmds[2] = (uint8_t)(0x00U | ((uint8_t)addr & 0x0FU));           /* 列地址低 4 位 */

    (void)OLED_WriteCmds(cmds, 3U);
}

/**
  * @brief  设置列偏移
  */
void OLED_SetColumnOffset(uint8_t Offset)
{
    s_col_offset = Offset;
}

/**
  * @brief  读取列偏移
  */
uint8_t OLED_GetColumnOffset(void)
{
    return s_col_offset;
}

/**
  * @brief  运行中调整软件 I2C 速度（半周期，单位 us）
  * @param  HalfUs 1 ≈ 500kHz, 2 ≈ 250kHz(默认), 10 ≈ 50kHz
  * @note   花屏/噪点时先往大调（例如 10），排除信号完整性问题
  */
void OLED_SetI2CDelay(uint8_t HalfUs)
{
    if (HalfUs == 0U)
    {
        HalfUs = 1U;
    }
    s_half_us = HalfUs;
}

/** @brief 读取当前 I2C 半周期(us) */
uint8_t OLED_GetI2CDelay(void)
{
    return s_half_us;
}

/*==============================================================================
 * 初始化参数组
 *
 * 0.96" 128x64 I2C OLED 市面上至少有 SSD1306 / SSD1315 / SH1106 / SSD1309 几种
 * 控制器，指令集长得一样，但 0xD9(预充电)、0xDB(VCOMH)、0xDA(COM 配置)、
 * 0xD5(显示时钟) 这几个值不同。值不对时的典型现象：
 *     字的位置/内容都对，但笔画变成一串点、隔行发暗 —— 很像"支离破碎"
 * 这里给出几组常见组合，运行中用 OLED_ApplyVariant() 切换试出来。
 *============================================================================*/
typedef struct
{
    const char *Name;
    uint8_t ComPins;     /* 0xDA 参数 */
    uint8_t Precharge;   /* 0xD9 参数 */
    uint8_t Vcomh;       /* 0xDB 参数 */
    uint8_t ClockDiv;    /* 0xD5 参数 */
    uint8_t ChargePump;  /* 0x8D 参数；0 表示改用 SH1106 的 0xAD/0x8B + 0x32 */
} OLED_Variant_t;

static const OLED_Variant_t s_variants[OLED_VARIANT_NUM] =
{
    /* 0 ★ 本板 HS96L03W2C03(SSD1315) 已上板确认可用：0xDA=0x12，
     *     这也是数据手册给 128x64 屏的标准值                        */
    { "COM 12",    0x12U, 0xF1U, 0x30U, 0x80U, 0x14U },
    /* 1   0x02：只用偶数行（那是 128x32 屏的配置），128x64 上会"隔行" */
    { "COM 02",    0x02U, 0xF1U, 0x30U, 0x80U, 0x14U },
    /* 2   A[5]=1 变体（COM 左右/上下重映射）                        */
    { "COM 22",    0x22U, 0xF1U, 0x30U, 0x80U, 0x14U },
    /* 3   A[5]=1 + A[4]=1                                          */
    { "COM 32",    0x32U, 0xF1U, 0x30U, 0x80U, 0x14U },
    /* 4   132 列 SH1106 类：换 DC-DC 命令 + SH1106 预充电/VCOMH      */
    { "SH1106",    0x12U, 0x22U, 0x35U, 0x80U, 0x00U },
    /* 5   只改预充电/VCOMH                                          */
    { "PRE 22",    0x12U, 0x22U, 0x35U, 0x80U, 0x14U },
    /* 6   慢时钟                                                    */
    { "CLK 20",    0x12U, 0xF1U, 0x30U, 0x20U, 0x14U },
    /* 7   快时钟                                                    */
    { "CLK F0",    0x12U, 0xF1U, 0x30U, 0xF0U, 0x14U }
};

static uint8_t s_variant_idx;

/**
  * @brief  应用第 Index 组初始化参数（不改显存内容，最后不开显示）
  */
void OLED_ApplyVariant(uint8_t Index)
{
    const OLED_Variant_t *v;
    uint8_t cmd[2];

    if (Index >= OLED_VARIANT_NUM)
    {
        Index = 0U;
    }
    s_variant_idx = Index;
    v = &s_variants[Index];

    OLED_WriteCmd(0xAEU);                   /* 关显示再改参数 */

    cmd[0] = 0xD5U; cmd[1] = v->ClockDiv;   OLED_WriteCmds(cmd, 2U);
    cmd[0] = 0xA8U; cmd[1] = 0x3FU;         OLED_WriteCmds(cmd, 2U);   /* mux=64 */
    cmd[0] = 0xD3U; cmd[1] = 0x00U;         OLED_WriteCmds(cmd, 2U);   /* 偏移=0  */
    OLED_WriteCmd(0x40U);                                             /* 起始行=0 */

    if (v->ChargePump != 0U)
    {
        cmd[0] = 0x8DU; cmd[1] = v->ChargePump; OLED_WriteCmds(cmd, 2U);
    }
    else
    {
        cmd[0] = 0xADU; cmd[1] = 0x8BU;     OLED_WriteCmds(cmd, 2U);   /* SH1106 DC-DC */
        OLED_WriteCmd(0x32U);                                         /* 泵电压 8V   */
    }

    OLED_WriteCmd(0xA1U);                   /* 左右方向 */
    OLED_WriteCmd(0xC8U);                   /* 上下方向 */

    cmd[0] = 0xDAU; cmd[1] = v->ComPins;    OLED_WriteCmds(cmd, 2U);
    cmd[0] = 0x81U; cmd[1] = 0xCFU;         OLED_WriteCmds(cmd, 2U);   /* 对比度 */
    cmd[0] = 0xD9U; cmd[1] = v->Precharge;  OLED_WriteCmds(cmd, 2U);
    cmd[0] = 0xDBU; cmd[1] = v->Vcomh;      OLED_WriteCmds(cmd, 2U);

    OLED_WriteCmd(0xA4U);
    OLED_WriteCmd(0xA6U);
}

/** @brief 当前参数组序号 */
uint8_t OLED_GetVariant(void)
{
    return s_variant_idx;
}

/** @brief 当前参数组名字 */
const char *OLED_GetVariantName(void)
{
    return s_variants[s_variant_idx].Name;
}

/*==============================================================================
 * 初始化 / 刷新
 *============================================================================*/

/**
  * @brief  初始化 OLED
  * @retval OLED_OK / OLED_ERR_NO_ACK
  */
uint8_t OLED_Init(void)
{
    /* 原驱动在配引脚前先跑 1000x1000 的空循环做上电延时；
     * SSD1306 手册要求 VDD 稳定后至少等 100ms，这里用准确的毫秒延时。 */
    BSP_Delay_Ms(100U);

    OLED_I2C_Init();
    s_ack_error = 0U;

    /* 下发第 0 组初始化参数（不含开显示，保证第一帧是干净的黑屏） */
    OLED_ApplyVariant(s_variant_idx);

    /* 电荷泵打开后要等 ~100ms 再往显存写数据，
     * 否则第一帧可能显示成噪点/花屏。 */
    BSP_Delay_Ms(100U);

    /* 清显存并刷一次（此时屏还是关着的，看不到刷屏过程） */
    OLED_Clear();
    OLED_Refresh();

    /* 显存已经是全 0 了，这时候才开显示 */
    OLED_DisplayOn();

    return (s_ack_error == 0U) ? OLED_OK : OLED_ERR_NO_ACK;
}

/**
  * @brief  显存填满指定字节
  */
void OLED_Fill(uint8_t Pattern)
{
    uint8_t  page;
    uint16_t col;

    for (page = 0U; page < OLED_PAGE_NUM; page++)
    {
        for (col = 0U; col < OLED_WIDTH; col++)
        {
            s_gram[page][col] = Pattern;
        }
    }
}

/**
  * @brief  清屏（只清显存，需刷新才可见）
  */
void OLED_Clear(void)
{
    OLED_Fill(0x00U);
}

/**
  * @brief  清掉一整行文本
  */
void OLED_ClearLine(uint8_t Line)
{
    uint8_t  page;
    uint16_t col;

    if ((Line < 1U) || (Line > OLED_TEXT_LINE_NUM))
    {
        return;
    }

    for (page = (uint8_t)((Line - 1U) * 2U); page < ((Line - 1U) * 2U + 2U); page++)
    {
        for (col = 0U; col < OLED_WIDTH; col++)
        {
            s_gram[page][col] = 0x00U;
        }
    }
}

/**
  * @brief  刷新一页
  */
void OLED_RefreshPage(uint8_t Page)
{
    if (Page >= OLED_PAGE_NUM)
    {
        return;
    }

    OLED_SetCursor(Page, 0U);
    (void)OLED_WriteDatas(&s_gram[Page][0], OLED_WIDTH);
}

/**
  * @brief  整屏刷新
  */
void OLED_Refresh(void)
{
    uint8_t page;

    for (page = 0U; page < OLED_PAGE_NUM; page++)
    {
        OLED_RefreshPage(page);
    }
}

/**
  * @brief  刷新若干文本行
  */
void OLED_RefreshLines(uint8_t LineFirst, uint8_t LineLast)
{
    uint8_t line;

    if ((LineFirst < 1U) || (LineLast > OLED_TEXT_LINE_NUM) || (LineFirst > LineLast))
    {
        return;
    }

    for (line = LineFirst; line <= LineLast; line++)
    {
        /* 一行 16 像素 = 2 页 */
        OLED_RefreshPage((uint8_t)((line - 1U) * 2U));
        OLED_RefreshPage((uint8_t)((line - 1U) * 2U + 1U));
    }
}

/**
  * @brief  开显示
  */
void OLED_DisplayOn(void)
{
    OLED_WriteCmd(0xAFU);
}

/**
  * @brief  关显示
  */
void OLED_DisplayOff(void)
{
    OLED_WriteCmd(0xAEU);
}

/**
  * @brief  设置对比度
  */
void OLED_SetContrast(uint8_t Contrast)
{
    uint8_t cmds[2];

    cmds[0] = 0x81U;
    cmds[1] = Contrast;
    (void)OLED_WriteCmds(cmds, 2U);
}

/**
  * @brief  反色显示
  */
void OLED_SetInvert(uint8_t Enable)
{
    OLED_WriteCmd((Enable != 0U) ? 0xA7U : 0xA6U);
}

/*==============================================================================
 * 文本
 *============================================================================*/

/**
  * @brief  往显存里画一个 8x16 字符（不刷新）
  * @param  X 列坐标(像素, 8 的整数倍)  Y 行坐标(像素, 16 的整数倍)
  * @param  Mode OLED_GLYPH_SET / OLED_GLYPH_INVERT / OLED_GLYPH_XOR
  */
static void OLED_DrawGlyph(uint8_t X, uint8_t Y, char Char, uint8_t Mode)
{
    const uint8_t *glyph;
    uint8_t page;
    uint8_t i;
    uint8_t index;
    uint8_t b0;
    uint8_t b1;

    /* 字库外字符一律显示成 '?'，避免数组越界 */
    if ((Char < (char)OLED_FONT_FIRST_CHAR) || (Char > (char)OLED_FONT_LAST_CHAR))
    {
        Char = '?';
    }
    index = (uint8_t)((uint8_t)Char - OLED_FONT_FIRST_CHAR);
    glyph = OLED_F8x16[index];

    page = (uint8_t)(Y / 8U);
    for (i = 0U; i < OLED_FONT_WIDTH; i++)
    {
        if ((uint8_t)(X + i) >= OLED_WIDTH)
        {
            break;
        }

        b0 = glyph[i];              /* 上半部分 */
        b1 = glyph[i + 8U];         /* 下半部分 */

        if (Mode == OLED_GLYPH_XOR)
        {
            /* 异或：黑底出白字、白底（高亮条上）出黑字 */
            s_gram[page][X + i] ^= b0;
            if ((uint8_t)(page + 1U) < OLED_PAGE_NUM)
            {
                s_gram[page + 1U][X + i] ^= b1;
            }
            continue;
        }

        if (Mode == OLED_GLYPH_INVERT)
        {
            b0 = (uint8_t)(~b0);
            b1 = (uint8_t)(~b1);
        }

        s_gram[page][X + i] = b0;
        if ((uint8_t)(page + 1U) < OLED_PAGE_NUM)
        {
            s_gram[page + 1U][X + i] = b1;
        }
    }
}

/**
  * @brief  字符坐标检查（Line 1~4，Column 1~16）
  */
static uint8_t OLED_CharPosOk(uint8_t Line, uint8_t Column)
{
    if ((Line < 1U) || (Line > OLED_TEXT_LINE_NUM))
    {
        return 0U;
    }
    if ((Column < 1U) || (Column > OLED_TEXT_COLUMN_NUM))
    {
        return 0U;
    }
    return 1U;
}

/**
  * @brief  显示一个字符
  */
void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char)
{
    OLED_ShowCharMode(Line, Column, Char, OLED_GLYPH_SET);
}

/**
  * @brief  显示一个字符（可选反相）
  */
void OLED_ShowCharEx(uint8_t Line, uint8_t Column, char Char, uint8_t Invert)
{
    OLED_ShowCharMode(Line, Column, Char,
                      (Invert != 0U) ? OLED_GLYPH_INVERT : OLED_GLYPH_SET);
}

/**
  * @brief  按指定方式显示一个字符
  */
void OLED_ShowCharMode(uint8_t Line, uint8_t Column, char Char, uint8_t Mode)
{
    if (OLED_CharPosOk(Line, Column) == 0U)
    {
        return;
    }

    OLED_DrawGlyph((uint8_t)((Column - 1U) * OLED_FONT_WIDTH),
                   (uint8_t)((Line - 1U) * OLED_FONT_HEIGHT),
                   Char, Mode);
}

/**
  * @brief  显示字符串（超出 16 列截断）
  */
void OLED_ShowString(uint8_t Line, uint8_t Column, const char *String)
{
    OLED_ShowStringMode(Line, Column, String, OLED_GLYPH_SET);
}

/**
  * @brief  显示字符串（可选反相）
  */
void OLED_ShowStringEx(uint8_t Line, uint8_t Column, const char *String, uint8_t Invert)
{
    OLED_ShowStringMode(Line, Column, String,
                        (Invert != 0U) ? OLED_GLYPH_INVERT : OLED_GLYPH_SET);
}

/**
  * @brief  按指定方式显示字符串
  */
void OLED_ShowStringMode(uint8_t Line, uint8_t Column, const char *String, uint8_t Mode)
{
    uint8_t i = 0U;

    if (String == 0)
    {
        return;
    }

    while ((String[i] != '\0') && ((uint8_t)(Column + i) <= OLED_TEXT_COLUMN_NUM))
    {
        OLED_ShowCharMode(Line, (uint8_t)(Column + i), String[i], Mode);
        i++;
    }
}

/**
  * @brief  求 X 的 Y 次方
  */
static uint32_t OLED_Pow(uint32_t X, uint32_t Y)
{
    uint32_t result = 1U;

    while (Y > 0U)
    {
        result *= X;
        Y--;
    }
    return result;
}

/**
  * @brief  无符号十进制
  */
void OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length)
{
    uint8_t i;

    for (i = 0U; i < Length; i++)
    {
        OLED_ShowChar(Line, (uint8_t)(Column + i),
                      (char)(Number / OLED_Pow(10U, (uint32_t)(Length - i - 1U)) % 10U + '0'));
    }
}

/**
  * @brief  带符号十进制（正数带 '+'，与原驱动一致）
  */
void OLED_ShowSignedNum(uint8_t Line, uint8_t Column, int32_t Number, uint8_t Length)
{
    uint8_t  i;
    uint32_t abs_value;

    if (Number >= 0)
    {
        OLED_ShowChar(Line, Column, '+');
        abs_value = (uint32_t)Number;
    }
    else
    {
        OLED_ShowChar(Line, Column, '-');
        abs_value = (uint32_t)(-Number);
    }

    for (i = 0U; i < Length; i++)
    {
        OLED_ShowChar(Line, (uint8_t)(Column + i + 1U),
                      (char)(abs_value / OLED_Pow(10U, (uint32_t)(Length - i - 1U)) % 10U + '0'));
    }
}

/**
  * @brief  十六进制
  */
void OLED_ShowHexNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length)
{
    uint8_t  i;
    uint32_t digit;

    for (i = 0U; i < Length; i++)
    {
        digit = Number / OLED_Pow(16U, (uint32_t)(Length - i - 1U)) % 16U;
        if (digit < 10U)
        {
            OLED_ShowChar(Line, (uint8_t)(Column + i), (char)(digit + '0'));
        }
        else
        {
            OLED_ShowChar(Line, (uint8_t)(Column + i), (char)(digit - 10U + 'A'));
        }
    }
}

/**
  * @brief  二进制
  */
void OLED_ShowBinNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length)
{
    uint8_t i;

    for (i = 0U; i < Length; i++)
    {
        OLED_ShowChar(Line, (uint8_t)(Column + i),
                      (char)(Number / OLED_Pow(2U, (uint32_t)(Length - i - 1U)) % 2U + '0'));
    }
}

/**
  * @brief  浮点数：符号 + 整数 IntLen 位 + '.' + 小数 DecLen 位
  */
void OLED_ShowFloat(uint8_t Line, uint8_t Column, float Number,
                    uint8_t IntLen, uint8_t DecLen)
{
    uint32_t scale = 1U;
    uint32_t frac;
    int32_t  int_part;
    uint8_t  i;
    uint8_t  pos = 0U;

    /* 1. 拆符号 / 整数 / 小数（四舍五入到 DecLen 位） */
    if (Number < 0.0f)
    {
        OLED_ShowChar(Line, (uint8_t)(Column + pos), '-');
        Number = -Number;
    }
    else
    {
        OLED_ShowChar(Line, (uint8_t)(Column + pos), '+');
    }
    pos++;

    for (i = 0U; i < DecLen; i++)
    {
        scale *= 10U;
    }

    int_part = (int32_t)Number;
    frac     = (uint32_t)((Number - (float)int_part) * (float)scale + 0.5f);
    if (frac >= scale)                     /* 小数进位到整数，例如 1.999 -> 2.00 */
    {
        frac -= scale;
        int_part += 1;
    }

    /* 2. 整数部分 */
    for (i = 0U; i < IntLen; i++)
    {
        OLED_ShowChar(Line, (uint8_t)(Column + pos + i),
                      (char)((uint32_t)int_part /
                             OLED_Pow(10U, (uint32_t)(IntLen - i - 1U)) % 10U + '0'));
    }
    pos = (uint8_t)(pos + IntLen);

    /* 3. 小数部分 */
    if (DecLen > 0U)
    {
        OLED_ShowChar(Line, (uint8_t)(Column + pos), '.');
        pos++;
        for (i = 0U; i < DecLen; i++)
        {
            OLED_ShowChar(Line, (uint8_t)(Column + pos + i),
                          (char)(frac / OLED_Pow(10U, (uint32_t)(DecLen - i - 1U)) % 10U + '0'));
        }
    }
}

/**
  * @brief  格式化输出（一行最多 16 个 ASCII 字符）
  */
void OLED_Printf(uint8_t Line, uint8_t Column, const char *Format, ...)
{
    char    buffer[OLED_TEXT_COLUMN_NUM + 1U];
    va_list args;

    if (Format == 0)
    {
        return;
    }

    va_start(args, Format);
    (void)vsnprintf(buffer, sizeof(buffer), Format, args);
    va_end(args);

    buffer[OLED_TEXT_COLUMN_NUM] = '\0';
    OLED_ShowString(Line, Column, buffer);
}

/*==============================================================================
 * 图形
 *============================================================================*/

/**
  * @brief  画点（写显存）
  */
void OLED_DrawPoint(uint8_t X, uint8_t Y, uint8_t Color)
{
    uint8_t page;
    uint8_t mask;

    if ((X >= OLED_WIDTH) || (Y >= OLED_HEIGHT))
    {
        return;
    }

    page = (uint8_t)(Y / 8U);
    mask = (uint8_t)(1U << (Y % 8U));

    if (Color != 0U)
    {
        s_gram[page][X] |= mask;
    }
    else
    {
        s_gram[page][X] &= (uint8_t)(~mask);
    }
}

/**
  * @brief  画直线
  */
void OLED_DrawLine(int16_t X1, int16_t Y1, int16_t X2, int16_t Y2, uint8_t Color)
{
    int16_t dx = (X2 > X1) ? (int16_t)(X2 - X1) : (int16_t)(X1 - X2);
    int16_t dy = (Y2 > Y1) ? (int16_t)(Y2 - Y1) : (int16_t)(Y1 - Y2);
    int16_t sx = (X1 < X2) ? 1 : -1;
    int16_t sy = (Y1 < Y2) ? 1 : -1;
    int16_t err = (int16_t)(dx - dy);
    int16_t e2;

    while (1)
    {
        if ((X1 >= 0) && (X1 < (int16_t)OLED_WIDTH) &&
            (Y1 >= 0) && (Y1 < (int16_t)OLED_HEIGHT))
        {
            OLED_DrawPoint((uint8_t)X1, (uint8_t)Y1, Color);
        }

        if ((X1 == X2) && (Y1 == Y2))
        {
            break;
        }

        e2 = (int16_t)(err * 2);
        if (e2 > -dy)
        {
            err -= dy;
            X1 = (int16_t)(X1 + sx);
        }
        if (e2 < dx)
        {
            err += dx;
            Y1 = (int16_t)(Y1 + sy);
        }
    }
}

/**
  * @brief  画矩形边框
  */
void OLED_DrawRectangle(uint8_t X, uint8_t Y, uint8_t Width, uint8_t Height,
                        uint8_t Color)
{
    if ((Width == 0U) || (Height == 0U))
    {
        return;
    }

    OLED_DrawLine((int16_t)X, (int16_t)Y,
                  (int16_t)(X + Width - 1U), (int16_t)Y, Color);
    OLED_DrawLine((int16_t)X, (int16_t)(Y + Height - 1U),
                  (int16_t)(X + Width - 1U), (int16_t)(Y + Height - 1U), Color);
    OLED_DrawLine((int16_t)X, (int16_t)Y,
                  (int16_t)X, (int16_t)(Y + Height - 1U), Color);
    OLED_DrawLine((int16_t)(X + Width - 1U), (int16_t)Y,
                  (int16_t)(X + Width - 1U), (int16_t)(Y + Height - 1U), Color);
}

/**
  * @brief  填充矩形
  */
void OLED_FillRect(uint8_t X, uint8_t Y, uint8_t Width, uint8_t Height, uint8_t Color)
{
    uint16_t x;
    uint16_t y;

    if ((Width == 0U) || (Height == 0U))
    {
        return;
    }

    for (y = 0U; y < Height; y++)
    {
        if ((uint32_t)Y + y >= OLED_HEIGHT)
        {
            break;
        }
        for (x = 0U; x < Width; x++)
        {
            if ((uint32_t)X + x >= OLED_WIDTH)
            {
                break;
            }
            OLED_DrawPoint((uint8_t)(X + x), (uint8_t)(Y + y), Color);
        }
    }
}

/**
  * @brief  把整个显存内容水平平移
  * @param  Pixels > 0 向右，< 0 向左
  * @note   SSD1306 页格式里"一个字节 = 一列的 8 个纵向像素"，
  *         所以水平平移就是**整列搬移**（左右各移 N 列），不需要位运算。
  */
void OLED_ShiftX(int16_t Pixels)
{
    static uint8_t tmp[OLED_WIDTH];     /* 一页的临时副本，避免原地搬运互相污染 */
    uint8_t page;
    uint8_t col;
    int16_t src;

    if (Pixels == 0)
    {
        return;
    }

    for (page = 0U; page < OLED_PAGE_NUM; page++)
    {
        for (col = 0U; col < OLED_WIDTH; col++)
        {
            tmp[col] = s_gram[page][col];
        }

        for (col = 0U; col < OLED_WIDTH; col++)
        {
            src = (int16_t)col - Pixels;

            if ((src >= 0) && (src < (int16_t)OLED_WIDTH))
            {
                s_gram[page][col] = tmp[src];
            }
            else
            {
                s_gram[page][col] = 0x00U;      /* 移出画面 -> 黑 */
            }
        }
    }
}

/**
  * @brief  贴图（1bpp 位图，高位在左，按行水平扫描）
  */
uint8_t OLED_ShowImage(uint8_t X, uint8_t Y, uint8_t Width, uint8_t Height,
                       const uint8_t *Image)
{
    uint8_t  bytes_per_row;
    uint16_t row;
    uint16_t col;
    uint8_t  byte;
    uint8_t  bit;

    if ((Image == 0) || (Width == 0U) || (Height == 0U))
    {
        return OLED_ERR_AREA;
    }
    /* 用 32 位比较，避免 X + Width 在 8 位下溢出后误判 */
    if (((uint32_t)X + Width > OLED_WIDTH) || ((uint32_t)Y + Height > OLED_HEIGHT))
    {
        return OLED_ERR_AREA;
    }

    bytes_per_row = (uint8_t)((Width + 7U) / 8U);

    for (row = 0U; row < Height; row++)
    {
        for (col = 0U; col < Width; col++)
        {
            byte = Image[row * bytes_per_row + (col / 8U)];
            bit  = (uint8_t)((byte >> (7U - (col % 8U))) & 0x01U);
            OLED_DrawPoint((uint8_t)(X + col), (uint8_t)(Y + row), bit);
        }
    }

    return OLED_OK;
}

/*==============================================================================
 * 自检图
 *============================================================================*/

/**
  * @brief  画一张自检图（画完要调 OLED_Refresh()）
  *         外框贴边 -> 查整体偏移；满 16 字符一行 -> 查列偏移；
  *         4 像素竖条 -> 查像素/字节映射与页地址。
  */
void OLED_TestPattern(void)
{
    uint8_t page;
    uint8_t col;

    OLED_Clear();

    /* 1. 正好填满一行的 16 个字符：如果有列偏移，字符会被切断 */
    OLED_ShowString(1U, 1U, "ABCDEFGHIJKLMNOP");

    /* 2. 4 像素宽的竖条阵列，占第 2 行(页 2~3)，两端留 1 像素不压边框 */
    for (page = 2U; page < 4U; page++)
    {
        for (col = 1U; col < (uint8_t)(OLED_WIDTH - 1U); col++)
        {
            s_gram[page][col] = (((col / 4U) % 2U) == 0U) ? 0xFFU : 0x00U;
        }
    }

    /* 3. 文字信息 */
    OLED_ShowString(3U, 1U, "OLED TEST");
    OLED_Printf(4U, 1U, "OFFSET %u",
                (unsigned int)OLED_GetColumnOffset());

    /* 4. 外框最后画：四条边贴住屏幕边缘，整体偏 1~2 像素一眼就能看出来 */
    OLED_DrawRectangle(0U, 0U, (uint8_t)OLED_WIDTH, (uint8_t)OLED_HEIGHT, OLED_WHITE);
}


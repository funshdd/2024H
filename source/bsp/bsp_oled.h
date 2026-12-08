/**
  ******************************************************************************
  * @file    bsp/bsp_oled.h
  * @brief   OLED(SSD1306 128x64, I2C) 驱动
  *
  *          移植自 drivers/oled/OLED.c（原驱动为 STM32F1 标准库 + 软件 I2C），
  *          在原有 API 基础上做了如下完善：
  *
  *          1. 引脚改到本板的 PA8(SCL) / PC9(SDA)，全部取自 bsp_pinout.h
  *          2. 加入 I2C 时序延时。原驱动没有任何延时，在 F1@72MHz 下靠指令
  *             周期凑出时钟；换到 F4@84MHz 后 SCL 会跑到几 MHz，超出 SSD1306
  *             的 400kHz 规格，所以这里用 BSP_Delay_Us 控制半周期
  *          3. 增加 1KB 显存(framebuffer)。原来每写一个字符都要立刻发 I2C，
  *             整屏刷新会产生可见的撕裂/闪烁；现在所有绘图都只改内存，
  *             由 OLED_Refresh() 一次性刷到屏上
  *          4. 整页连续写：刷新一页只用一次 Start/Stop 连续发 128 字节，
  *             而不是原来的"每个字节一次 Start/Stop"，速度提升约 4 倍
  *          5. 初始化命令合成一帧发送，并检查从机 ACK —— 屏没接好时
  *             OLED_Init() 会返回非 0，便于排查
  *          6. 补充了画点/画线/画矩形/贴图/浮点数/printf 等常用接口
  *
  * @note    绘图只改显存，必须调用刷新函数才会显示：
  *              OLED_Refresh()      整屏刷新
  *              OLED_RefreshPage()  刷新一页(8 像素)
  *              OLED_RefreshLines() 刷新若干文本行(16 像素)
  ******************************************************************************
  */

#ifndef __BSP_OLED_H
#define __BSP_OLED_H

#include "stm32f4xx.h"

/*==============================================================================
 * 屏幕与总线参数（需要改才动）
 *============================================================================*/
#define OLED_WIDTH              128U    /* 横向像素 */
#define OLED_HEIGHT             64U     /* 纵向像素 */
#define OLED_PAGE_NUM           8U      /* 页数 = 64/8 */

/* 8x16 字体的行列上限（与原驱动一致：4 行 x 16 列） */
#define OLED_TEXT_LINE_NUM      4U
#define OLED_TEXT_COLUMN_NUM    16U

#define OLED_I2C_ADDR           0x78U   /* SSD1306 从机地址(SA0=0, 写) */
/* 软件 I2C 半周期(us)：
 *   1 -> 实测约 420kHz（SSD1306 规格上限 400kHz，实际模块都能吃）
 *   2 -> 约 250kHz（保守值）
 * 排线较长/干扰大/出现花屏时改成 2，或运行中调 OLED_SetI2CDelay(2)。
 * 影响：整屏刷新 1->约23ms、2->约39ms。 */
#define OLED_I2C_HALF_US        1U

/* 颜色 */
#define OLED_BLACK              0U
#define OLED_WHITE              1U

/* 返回值 */
#define OLED_OK                 0U
#define OLED_ERR_NO_ACK         1U      /* 从机无应答（屏没接/地址错/没供电） */
#define OLED_ERR_AREA           2U      /* 绘制区域超出屏幕 */

/*==============================================================================
 * 屏控制器 / 列偏移
 *
 *   本板模块: HS96L03W2C03 —— 0.96" 128x64，SSD1315 控制器。
 *   SSD1315 与 SSD1306 指令兼容、128 列，用默认配置即可。
 *
 *   如果换上 1.3" 的 SH1106(它的 GDDRAM 是 132 列，可见区是第 2~129 列)，
 *   把 OLED_CONTROLLER 改成 OLED_CTRL_SH1106：会额外发 0xAD/0x8B 打开
 *   内部 DC-DC，并把列地址整体 +2。也可以运行中调 OLED_SetColumnOffset()。
 *
 *   现象对照：
 *     整体错位 1~3 像素、右边有一条竖线 -> 列偏移不对(SH1106 类屏)
 *     字符像被切断/移位            -> 同上，把偏移调到 2 试试
 *     随机噪点/花屏                -> I2C 太快或没上拉，把 OLED_I2C_HALF_US 加大
 *============================================================================*/
#define OLED_CTRL_SSD1306       0       /* SSD1306 / SSD1315 (128 列) */
#define OLED_CTRL_SH1106        1       /* SH1106        (132 列)     */

#ifndef OLED_CONTROLLER
#define OLED_CONTROLLER         OLED_CTRL_SSD1306
#endif

#define OLED_COLUMN_OFFSET_DEFAULT  \
    ((OLED_CONTROLLER == OLED_CTRL_SH1106) ? 2U : 0U)

/*==============================================================================
 * 初始化 / 刷新
 *============================================================================*/

/**
  * @brief  初始化 OLED（内部会等 100ms 上电稳定、配 I2C 引脚、发初始化命令）
  * @retval OLED_OK(0) 成功；OLED_ERR_NO_ACK(1) 没收到从机应答（屏没接/地址错/没供电）
  * @note   调用前必须先执行 BSP_Clock_Init() 与 BSP_Delay_Init()
  */
uint8_t OLED_Init(void);

/** @brief 用 0x00 填满显存（清屏，需再调用刷新才可见） */
void    OLED_Clear(void);

/** @brief 清掉一整行文本（16 像素高），配合 OLED_RefreshLines 做局部刷新 */
void    OLED_ClearLine(uint8_t Line);

/** @brief 用指定字节填满显存（0x00 全灭 / 0xFF 全亮） */
void    OLED_Fill(uint8_t Pattern);

/** @brief 把整个显存刷到屏幕 */
void    OLED_Refresh(void);

/**
  * @brief  只刷新一页
  * @param  Page 0~7
  */
void    OLED_RefreshPage(uint8_t Page);

/**
  * @brief  刷新若干文本行(每行 16 像素)
  * @param  LineFirst 起始行 1~4
  * @param  LineLast  结束行 1~4
  */
void    OLED_RefreshLines(uint8_t LineFirst, uint8_t LineLast);

/** @brief 开/关显示（关显示时显存内容保留） */
void    OLED_DisplayOn(void);
void    OLED_DisplayOff(void);

/** @brief 对比度/亮度，建议 0x00~0xFF，默认 0xCF */
void    OLED_SetContrast(uint8_t Contrast);

/**
  * @brief  反色显示
  * @param  Enable 1=反色 0=正常
  */
void    OLED_SetInvert(uint8_t Enable);

/**
  * @brief  设置列地址偏移（132 列 RAM 的屏用 2，普通 128 列屏用 0）
  * @note   只影响之后的刷新，不改显存内容
  */
void    OLED_SetColumnOffset(uint8_t Offset);

/** @brief 读取当前列偏移 */
uint8_t OLED_GetColumnOffset(void);

/**
  * @brief  运行中调整软件 I2C 速度（半周期，单位 us）
  * @param  HalfUs 1≈500kHz，2≈250kHz(默认)，10≈50kHz
  * @note   出现花屏/噪点时可以调大试试，用来判断是不是信号完整性问题
  */
void    OLED_SetI2CDelay(uint8_t HalfUs);

/** @brief 读取当前 I2C 半周期(us) */
uint8_t OLED_GetI2CDelay(void);

/**
  * @brief  画一张自检图：外框 + 满 16 字符一行 + 4 像素竖条 + 偏移值
  * @note   画完需要调用 OLED_Refresh()；用来快速区分"列偏移/页地址/I2C"问题
  */
void    OLED_TestPattern(void);

/*==============================================================================
 * 初始化参数组（不同厂家/批次的 0.96" 屏，0xDA/0xD9/0xDB/0xD5 取值不一样）
 *
 *   本板 HS96L03W2C03(SSD1315) 用第 0 组：0xDA=0x12 + SSD1306 标准参数，
 *   也就是数据手册给 128x64 屏的标准值。已上板确认正常。
 *
 *   0xDA 这个参数决定"用多少行"：
 *       0x12 (A[4]=1) -> 64 行全用        <- 128x64 屏的正确配置
 *       0x02 (A[4]=0) -> 只用偶数行(0,2..62) <- 128x32 屏的配置，
 *                        用在 128x64 上就会"隔行点亮"：笔画变成一串点、
 *                        屏幕上一道道横空行、外框下边(第 63 行)看不到
 *
 *   哪天真遇到"隔行/点阵"的怪现象，先用 OLED_ApplyVariant() 把这几组走一遍，
 *   基本就能定位是初始化参数的问题还是接线/数据线的问题。
 *============================================================================*/
#define OLED_VARIANT_NUM        8U

/**
  * @brief  应用第 Index 组初始化参数（0 ~ OLED_VARIANT_NUM-1）
  * @note   只重发配置命令，不动显存；调用后需要 OLED_DisplayOn()
  */
void        OLED_ApplyVariant(uint8_t Index);

/** @brief 当前参数组序号 */
uint8_t     OLED_GetVariant(void);

/** @brief 当前参数组名字（显示用） */
const char *OLED_GetVariantName(void);

/*==============================================================================
 * 文本（8x16 字体，Line 从 1 开始，Column 从 1 开始，最多 4x16 个字符）
 *============================================================================*/

/** @brief 在 Line 行 Column 列显示一个 ASCII 字符(0x20~0x7E) */
void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char);

/** @brief 显示字符串，超出 16 列自动截断 */
void OLED_ShowString(uint8_t Line, uint8_t Column, const char *String);

/** @brief 显示无符号十进制数，Length 为总位宽(1~10) */
void OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);

/** @brief 显示带符号十进制数，Length 为数字位宽(不含符号) */
void OLED_ShowSignedNum(uint8_t Line, uint8_t Column, int32_t Number, uint8_t Length);

/** @brief 显示十六进制数，Length 为总位宽(1~8) */
void OLED_ShowHexNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);

/** @brief 显示二进制数，Length 为总位宽(1~32) */
void OLED_ShowBinNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);

/**
  * @brief  显示浮点数
  * @param  IntLen 整数部分位宽(不含符号，1~10)
  * @param  DecLen 小数部分位宽(0~7)
  */
void OLED_ShowFloat(uint8_t Line, uint8_t Column, float Number,
                    uint8_t IntLen, uint8_t DecLen);

/**
  * @brief  格式化输出（内部用 vsnprintf，超过 16 列截断）
  * @note   只支持 ASCII；不要用它打中文
  */
void OLED_Printf(uint8_t Line, uint8_t Column, const char *Format, ...);

/*==============================================================================
 * 图形
 *============================================================================*/

/**
  * @brief  画点（写显存）
  * @param  X 0~127  Y 0~63  Color OLED_WHITE/OLED_BLACK
  */
void OLED_DrawPoint(uint8_t X, uint8_t Y, uint8_t Color);

/**
  * @brief  直线（Bresenham，支持任意方向）
  */
void OLED_DrawLine(int16_t X1, int16_t Y1, int16_t X2, int16_t Y2, uint8_t Color);

/**
  * @brief  矩形边框
  */
void OLED_DrawRectangle(uint8_t X, uint8_t Y, uint8_t Width, uint8_t Height,
                        uint8_t Color);

/**
  * @brief  贴图（1bpp 位图）
  * @param  Image  位图数据，按"水平扫描"排列：每个字节 8 个像素，
  *                 高位在左，每行字节数 = (Width + 7) / 8，行间连续
  * @retval OLED_OK 成功；OLED_ERR_AREA 表示区域超出屏幕
  */
uint8_t OLED_ShowImage(uint8_t X, uint8_t Y, uint8_t Width, uint8_t Height,
                       const uint8_t *Image);

/*==============================================================================
 * 反白显示（菜单 UI 用）
 *   做法：先用 OLED_FillRect 填背景，再用 OLED_ShowCharMode(..., OLED_GLYPH_XOR)
 *   把字符异或上去 —— 这样同一份字符：
 *       画在黑底上 -> 白字
 *       画在白条上 -> 黑字（自动反白）
 *   于是高亮条可以放在任意 y（滚动动画），压在条上的文字自动变反白。
 *============================================================================*/

/** @brief 字符绘制方式 */
#define OLED_GLYPH_SET      0U      /* 直接覆盖：只画笔画，不动背景 */
#define OLED_GLYPH_INVERT   1U      /* 反相后覆盖：笔画变黑、背景变白 */
#define OLED_GLYPH_XOR      2U      /* 异或：黑底出白字、白底出黑字 */

/**
  * @brief  填充矩形
  * @param  Color OLED_WHITE 填白 / OLED_BLACK 填黑
  */
void OLED_FillRect(uint8_t X, uint8_t Y, uint8_t Width, uint8_t Height, uint8_t Color);

/**
  * @brief  把整个显存内容水平平移（菜单左右滑动动画用）
  * @param  Pixels > 0 向右移，< 0 向左移，单位像素
  * @note   纯内存操作（约 1KB 位运算，几十微秒），不产生 I2C 通信；
  *         移出屏幕的部分丢弃，空出来的部分填黑。移完需要 OLED_Refresh()。
  */
void OLED_ShiftX(int16_t Pixels);

/**
  * @brief  按指定方式显示一个字符
  * @param  Mode OLED_GLYPH_SET / OLED_GLYPH_INVERT / OLED_GLYPH_XOR
  */
void OLED_ShowCharMode(uint8_t Line, uint8_t Column, char Char, uint8_t Mode);

/**
  * @brief  按指定方式显示字符串
  */
void OLED_ShowStringMode(uint8_t Line, uint8_t Column, const char *String, uint8_t Mode);

/**
  * @brief  显示一个字符（可选反相）
  * @param  Invert 1 = 反相绘制（前景变背景）
  */
void OLED_ShowCharEx(uint8_t Line, uint8_t Column, char Char, uint8_t Invert);

/**
  * @brief  显示字符串（可选反相）
  */
void OLED_ShowStringEx(uint8_t Line, uint8_t Column, const char *String, uint8_t Invert);

#endif /* __BSP_OLED_H */

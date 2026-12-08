/**
  ******************************************************************************
  * @file    User/main.c
  * @brief   电压检测器（STM32F103 + ADC1 + OLED 128x64）
  *
  *          ★ 用途：把 103 板变成一个"电压探针"，一根表笔 / 一根鳄鱼夹
  *            接到 PA0，屏上直接显示电压值 + 一根进度条。
  *
  *          接线：
  *              PA0  被测电压（ADC1_IN0，**绝对不要超过 3.3V**）
  *              GND  被测点的地（必须共地）
  *              PB6  OLED SCL
  *              PB7  OLED SDA
  *              PA9  USART1_TX -> USB-TTL RX（可选，115200 8N1，打印毫伏和原始值）
  *
  *          ⚠ 输入范围 0~3.3V。要测更高电压，在探针前加一个分压：
  *               R1 = 10k（上） R2 = 3.3k（下） -> 量程约 13V
  *               实际电压 = 读数 * (R1 + R2) / R2
  *            并把下面的 VDIV_R1_OHM / VDIV_R2_OHM 改成实际值，屏上就自动换算。
  *
  *          屏上显示：
  *              VOLT METER
  *              PA0  ADC1-IN0
  *               1.234 V
  *              [########----------------]      <- 进度条 0~3.3V
  *
  *          刷新：每 100ms 采一次（32 次平均），OLED 只在数值变化时重画。
  ******************************************************************************
  */

#include "stm32f10x.h"
#include "oled.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/*==============================================================================
 * 可改参数
 *============================================================================*/

/** @brief 采样周期(ms) */
#define SAMPLE_PERIOD_MS    100U

/** @brief 每次显示的采样平均次数（1~64，越大越稳、越慢） */
#define AVG_COUNT           32U

/** @brief ADC 参考电压(mV)：F103 的 VDDA 默认按 3.3V 算 */
#define VREF_MV             3300U

/** @brief 满量程码值（12 位） */
#define ADC_FULL_SCALE      4095U

/**
  * @brief 分压电阻（欧姆）。直接用探针测时保持 0/1 = 不分压。
  * @note  实际电压 = ADC 电压 * (R1 + R2) / R2
  */
#define VDIV_R1_OHM         0U
#define VDIV_R2_OHM         1U

/** @brief 探针超过这个毫伏值就提示 OVER（防止测到 5V/12V 而不自知） */
#define OVER_MV             3200U

/** @brief 板上有 PC13 的 LED 就设 1（蓝皮板低电平点亮） */
#ifndef TEST_HAVE_LED
#define TEST_HAVE_LED       0
#endif

/*==============================================================================
 * 延时
 *============================================================================*/

static void delay_us(uint32_t us)
{
    volatile uint32_t i;

    while (us > 0U)
    {
        for (i = 0U; i < 10U; i++)      /* @72MHz 约 1us */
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

/*==============================================================================
 * USART1 打印（可选）
 *============================================================================*/

static void uart1_init(uint32_t Baud)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef usart;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_9;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin   = GPIO_Pin_10;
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

static void uart1_printf(const char *Fmt, ...)
{
    char    buf[96];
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

/*==============================================================================
 * ADC1 + PA0
 *============================================================================*/

static void adc_init(void)
{
    GPIO_InitTypeDef gpio;
    ADC_InitTypeDef  adc;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1, ENABLE);

    /* ADC 时钟 = PCLK2/6 = 12MHz（F103 的 ADC 上限 14MHz） */
    RCC_ADCCLKConfig(RCC_PCLK2_Div6);

    /* PA0 = ADC1_IN0，模拟输入 */
    gpio.GPIO_Pin  = GPIO_Pin_0;
    gpio.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &gpio);

    ADC_DeInit(ADC1);

    adc.ADC_Mode               = ADC_Mode_Independent;
    adc.ADC_ScanConvMode       = DISABLE;
    adc.ADC_ContinuousConvMode = DISABLE;        /* 单次转换，由软件触发 */
    adc.ADC_ExternalTrigConv   = ADC_ExternalTrigConv_None;
    adc.ADC_DataAlign          = ADC_DataAlign_Right;
    adc.ADC_NbrOfChannel       = 1;
    ADC_Init(ADC1, &adc);

    /* 通道 0，采样时间 55.5 周期（信号源内阻大也够） */
    ADC_RegularChannelConfig(ADC1, ADC_Channel_0, 1, ADC_SampleTime_55Cycles5);

    ADC_Cmd(ADC1, ENABLE);

    /* 上电必须先校准，否则读数会偏 */
    ADC_ResetCalibration(ADC1);
    while (ADC_GetResetCalibrationStatus(ADC1) != RESET)
    {
    }
    ADC_StartCalibration(ADC1);
    while (ADC_GetCalibrationStatus(ADC1) != RESET)
    {
    }
}

/** @brief 采一次（单次转换，返回 0~4095） */
static uint16_t adc_read_once(void)
{
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);

    while (ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC) == RESET)
    {
    }

    return (uint16_t)ADC_GetConversionValue(ADC1);   /* 读 DR 顺带清 EOC */
}

/** @brief 平均 N 次，得到更稳的原始值 */
static uint16_t adc_read_avg(void)
{
    uint32_t sum = 0U;
    uint8_t  i;

    for (i = 0U; i < AVG_COUNT; i++)
    {
        sum += adc_read_once();
    }

    return (uint16_t)(sum / AVG_COUNT);
}

/*==============================================================================
 * 显示（只刷变化了的行）
 *============================================================================*/

static char s_oled_cache[OLED_ROWS][OLED_COLS + 1U];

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
        return;
    }

    (void)strncpy(s_oled_cache[Line], buf, OLED_COLS);
    s_oled_cache[Line][OLED_COLS] = '\0';

    oled_show(Line, buf);
}

/*==============================================================================
 * 主程序
 *============================================================================*/

int main(void)
{
    uint16_t raw;
    uint32_t mv_adc;        /* 探针上的电压(mV) */
    uint32_t mv_real;       /* 换算分压后的实际电压(mV) */
    uint32_t percent;
    uint32_t vmax = 0U;
    uint32_t vmin = 0xFFFFFFFFU;
    uint32_t tick = 0U;
    uint32_t last_pct = 0xFFFFFFFFU;    /* 上次画进度条时的百分比，用来减少刷屏 */

    uart1_init(115200);

    oled_init();
    oled_line(0U, "VOLT METER");
    oled_line(1U, "PA0  ADC1-IN0");
    oled_line(2U, " startup...");
    /* 第 3 行（页 6~7）留给进度条，不写字 */

#if (TEST_HAVE_LED != 0)
    {
        GPIO_InitTypeDef gpio;
        RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
        gpio.GPIO_Pin   = GPIO_Pin_13;
        gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
        gpio.GPIO_Speed = GPIO_Speed_2MHz;
        GPIO_Init(GPIOC, &gpio);
        GPIO_SetBits(GPIOC, GPIO_Pin_13);
    }
#endif

    delay_ms(100);

    adc_init();

    uart1_printf("\r\n=== VOLT METER (STM32F103, ADC1_IN0/PA0) ===\r\n");
    uart1_printf("range 0~%lu mV (probe), avg=%u\r\n",
                 (unsigned long)VREF_MV, (unsigned int)AVG_COUNT);

    while (1)
    {
        /* ---- 1. 采样 ---- */
        raw     = adc_read_avg();
        mv_adc  = ((uint32_t)raw * VREF_MV) / ADC_FULL_SCALE;

        /* 分压换算（不分压时 R1=0/R2=1，结果等于 mv_adc） */
        mv_real = (mv_adc * (VDIV_R1_OHM + VDIV_R2_OHM)) / VDIV_R2_OHM;

        if (vmin == 0xFFFFFFFFU)                /* 第一次采样：把 min 拉到现在 */
        {
            vmin = mv_real;
        }
        if (mv_real > vmax) { vmax = mv_real; }
        if (mv_real < vmin) { vmin = mv_real; }

        /* ---- 2. 进度条：满量程 = 探针 0~3.3V（占第 3 行，页 6~7） ---- */
        percent = (mv_adc * 100U) / VREF_MV;
        if (percent > 100U)
        {
            percent = 100U;
        }
        if (percent != last_pct)                /* 只有百分比变了才重画整条 */
        {
            last_pct = percent;
            oled_bar(6U, (uint8_t)percent);
        }

        /* ---- 3. 文字 ---- */
        oled_line(1U, "PA0 IN0     %3lu%%", (unsigned long)percent);

        if (mv_adc >= OVER_MV)
        {
            oled_line(2U, " OVER %lu.%02lu V",
                      (unsigned long)(mv_real / 1000U),
                      (unsigned long)((mv_real % 1000U) / 10U));
        }
        else
        {
            oled_line(2U, "  %lu.%03lu V",
                      (unsigned long)(mv_real / 1000U),
                      (unsigned long)(mv_real % 1000U));
        }

        /* ---- 4. 串口 ---- */
        if ((tick % 5U) == 0U)                  /* 每 500ms 打一次，别刷屏 */
        {
            uart1_printf("V=%lu.%03lu V  probe=%lu mV  raw=%u  pct=%lu%%  min=%lu max=%lu mV\r\n",
                         (unsigned long)(mv_real / 1000U),
                         (unsigned long)(mv_real % 1000U),
                         (unsigned long)mv_adc,
                         (unsigned int)raw,
                         (unsigned long)percent,
                         (unsigned long)vmin,
                         (unsigned long)vmax);
        }

        tick++;
        delay_ms(SAMPLE_PERIOD_MS);
    }
}

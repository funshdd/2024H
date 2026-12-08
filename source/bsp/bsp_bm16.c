/**
  ******************************************************************************
  * @file    bsp/bsp_bm16.c
  * @brief   BM16 模块驱动实现
  *
  *          移植自 drivers/bm16/9-4 串口收发文本数据包（STM32F1 版本，USART1），
  *          改动：
  *            1. 串口换成 USART2（PA2/PA3），复用 bsp_uart2；
  *            2. 补上 PWRC/STAT 两个控制引脚，上电由软件控制；
  *            3. 收发改成"行"为单位 + 超时，主循环不会被卡死。
  ******************************************************************************
  */

#include "bsp_bm16.h"
#include "bsp_pinout.h"
#include "bsp_clock.h"
#include "bsp_uart2.h"

#include <string.h>

static uint8_t s_inited = 0U;

/*==============================================================================
 * 引脚
 *============================================================================*/

static void Bm_PinsInit(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB1PeriphClockCmd(BM_PWRC_GPIO_CLK | BM_STAT_GPIO_CLK, ENABLE);

    /* ---- PWRC：输出，先置成"断电"电平 ---- */
#if (BM16_PWRC_ON_LEVEL != 0U)
    GPIO_ResetBits(BM_PWRC_PORT, BM_PWRC_PIN);      /* 上电是高有效 -> 先输出低 */
#else
    GPIO_SetBits(BM_PWRC_PORT, BM_PWRC_PIN);
#endif

    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Low_Speed;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    gpio.GPIO_Pin   = BM_PWRC_PIN;
    GPIO_Init(BM_PWRC_PORT, &gpio);

    /* ---- STAT：输入，下拉（没插模块时读 0，不会误判就绪） ---- */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode  = GPIO_Mode_IN;
    gpio.GPIO_PuPd  = GPIO_PuPd_DOWN;
    gpio.GPIO_Pin   = BM_STAT_PIN;
    GPIO_Init(BM_STAT_PORT, &gpio);
}

/*==============================================================================
 * 电源 / 状态
 *============================================================================*/

void BM16_PowerOn(void)
{
#if (BM16_PWRC_ON_LEVEL != 0U)
    GPIO_SetBits(BM_PWRC_PORT, BM_PWRC_PIN);
#else
    GPIO_ResetBits(BM_PWRC_PORT, BM_PWRC_PIN);
#endif
}

void BM16_PowerOff(void)
{
#if (BM16_PWRC_ON_LEVEL != 0U)
    GPIO_ResetBits(BM_PWRC_PORT, BM_PWRC_PIN);
#else
    GPIO_SetBits(BM_PWRC_PORT, BM_PWRC_PIN);
#endif
}

uint8_t BM16_IsReady(void)
{
    uint8_t level = (GPIO_ReadInputDataBit(BM_STAT_PORT, BM_STAT_PIN) != 0U) ? 1U : 0U;

    return (level == BM16_STAT_READY_LEVEL) ? 1U : 0U;
}

uint8_t BM16_ReadStatLevel(void)
{
    return (GPIO_ReadInputDataBit(BM_STAT_PORT, BM_STAT_PIN) != 0U) ? 1U : 0U;
}

uint8_t BM16_IsPowered(void)
{
    uint8_t out = (GPIO_ReadOutputDataBit(BM_PWRC_PORT, BM_PWRC_PIN) != 0U) ? 1U : 0U;

    return (out == BM16_PWRC_ON_LEVEL) ? 1U : 0U;
}

uint8_t BM16_WaitReady(uint32_t TimeoutMs)
{
    uint32_t start = BSP_Tick_Get();

    /* 先给模块一点上电时间，再开始轮询 */
    BSP_Delay_Ms(50U);

    while ((uint32_t)(BSP_Tick_Get() - start) < TimeoutMs)
    {
        if (BM16_IsReady() != 0U)
        {
            return 1U;
        }
        BSP_Delay_Ms(10U);
    }

    return BM16_IsReady();
}

/*==============================================================================
 * 收发
 *============================================================================*/

void BM16_SendRaw(const uint8_t *Buf, uint16_t Len)
{
    UART2_SendArray(Buf, Len);
}

uint16_t BM16_SendLine(const char *Str)
{
    uint16_t n = 0U;

    if (Str == 0)
    {
        return 0U;
    }

    n = (uint16_t)strlen(Str);
    UART2_SendArray((const uint8_t *)Str, n);
    UART2_SendString("\r\n");

    return (uint16_t)(n + 2U);
}

/**
  * @brief  发一整帧（不加 "\r\n"，缓冲不够就整帧丢掉）
  * @note   发送是中断缓冲的，这里只是"塞进去"，不会阻塞主循环。
  */
uint8_t BM16_SendFrame(const char *Str, uint16_t Len)
{
    if ((Str == 0) || (Len == 0U))
    {
        return 0U;
    }
    if (UART2_TxFree() <= Len)
    {
        return 0U;                      /* 放不下一整帧，宁可丢 */
    }

    UART2_SendArray((const uint8_t *)Str, Len);

    return 1U;
}

uint16_t BM16_ReadLine(char *Buf, uint16_t MaxLen, uint32_t TimeoutMs)
{
    uint32_t start = BSP_Tick_Get();
    uint16_t n;

    if (Buf == 0)
    {
        return 0U;
    }
    Buf[0] = '\0';

    for (;;)
    {
        n = UART2_ReadLine(Buf, MaxLen);
        if (n > 0U)
        {
            return n;
        }

        if ((uint32_t)(BSP_Tick_Get() - start) >= TimeoutMs)
        {
            return 0U;
        }
        BSP_Delay_Ms(1U);
    }
}

void BM16_Flush(void)
{
    UART2_FlushRx();
}

/*==============================================================================
 * 初始化
 *============================================================================*/

uint8_t BM16_Init(uint32_t BaudRate)
{
    uint8_t ready;

    s_inited = 0U;

    Bm_PinsInit();

    if (BaudRate == 0U)
    {
        BaudRate = BM16_DEFAULT_BAUD;
    }
    UART2_Init(BaudRate);
    UART2_FlushRx();

    BM16_PowerOn();
    ready = BM16_WaitReady(BM16_READY_TIMEOUT_MS);

    s_inited = 1U;

    return (ready != 0U) ? BM16_OK : BM16_ERR_NOT_READY;
}

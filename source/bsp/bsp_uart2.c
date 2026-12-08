/**
  ******************************************************************************
  * @file    bsp/bsp_uart2.c
  * @brief   USART2 驱动实现
  ******************************************************************************
  */

#include "bsp_uart2.h"
#include "bsp_pinout.h"

#include <stdio.h>
#include <stdarg.h>
#include <string.h>

/*------------------------------------------------------------------------------
 * 接收环形缓冲（中断写 head，主循环写 tail）
 *----------------------------------------------------------------------------*/
static volatile uint8_t  s_rx[UART2_RX_BUF_SIZE];
static volatile uint16_t s_head = 0U;       /* 中断推进 */
static volatile uint16_t s_tail = 0U;       /* 读取推进 */

/*------------------------------------------------------------------------------
 * 发送环形缓冲（主循环写 head，中断推进 tail）
 *   单写单读、16 位对齐，Cortex-M4 上 head/tail 的读写是原子的，
 *   不需要关中断；只要保证只有主循环写 head、只有中断写 tail。
 *----------------------------------------------------------------------------*/
static volatile uint8_t  s_tx[UART2_TX_BUF_SIZE];
static volatile uint16_t s_tx_head = 0U;
static volatile uint16_t s_tx_tail = 0U;

static uint32_t s_baud = UART2_DEFAULT_BAUD;

/**
  * @brief  初始化
  */
void UART2_Init(uint32_t BaudRate)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef  nvic;

    if (BaudRate == 0U)
    {
        BaudRate = UART2_DEFAULT_BAUD;
    }
    s_baud = BaudRate;

    s_head = 0U;
    s_tail = 0U;
    s_tx_head = 0U;
    s_tx_tail = 0U;

    /* ---- 时钟 ---- */
    RCC_AHB1PeriphClockCmd(UART_TX_GPIO_CLK | UART_RX_GPIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(BSP_UART_CLK, ENABLE);

    /* ---- TX：复用推挽 ---- */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_High_Speed;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;

    gpio.GPIO_Pin = UART_TX_PIN;
    GPIO_Init(UART_TX_PORT, &gpio);

    /* ---- RX：复用输入，上拉（空闲高） ---- */
    gpio.GPIO_Pin = UART_RX_PIN;
    GPIO_Init(UART_RX_PORT, &gpio);

    GPIO_PinAFConfig(UART_TX_PORT, UART_TX_PIN_SRC, UART_TX_AF);
    GPIO_PinAFConfig(UART_RX_PORT, UART_RX_PIN_SRC, UART_RX_AF);

    /* ---- USART2：8N1 ---- */
    USART_DeInit(BSP_UART);

    usart.USART_BaudRate            = s_baud;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_Init(BSP_UART, &usart);

    /* ---- 接收中断 ---- */
    USART_ITConfig(BSP_UART, USART_IT_RXNE, ENABLE);

    nvic.NVIC_IRQChannel                   = USART2_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1U;
    nvic.NVIC_IRQChannelSubPriority        = 0U;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(BSP_UART, ENABLE);
}

/**
  * @brief  改波特率
  * @note   直接重新 USART_Init()，BRR 由标准库按当前 PCLK1 自动算，不用手算分频
  */
void UART2_SetBaud(uint32_t BaudRate)
{
    USART_InitTypeDef usart;

    if (BaudRate == 0U)
    {
        return;
    }

    s_baud = BaudRate;

    usart.USART_BaudRate            = s_baud;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_Init(BSP_UART, &usart);
}

/**
  * @brief  发一个字节（非阻塞：进发送缓冲，由 TXE 中断真正发出去）
  */
void UART2_SendByte(uint8_t Byte)
{
    UART2_SendArray(&Byte, 1U);
}

/**
  * @brief  发一段数据（非阻塞）
  * @note   缓冲满时只塞进放得下的部分；要保证"整帧完整"的场合（比如 FireWater 的一行）
  *         先查 UART2_TxFree()，不够就整帧丢掉。塞完踢一下 TXE 中断，
  *         之后字节自己往外走，主循环继续干别的 —— 9600 波特下也不会卡住菜单。
  */
void UART2_SendArray(const uint8_t *Buf, uint16_t Len)
{
    uint16_t i;
    uint16_t next;

    if ((Buf == 0) || (Len == 0U))
    {
        return;
    }

    for (i = 0U; i < Len; i++)
    {
        next = (uint16_t)((s_tx_head + 1U) & (UART2_TX_BUF_SIZE - 1U));
        if (next == s_tx_tail)
        {
            break;                              /* 满了：剩下的丢掉 */
        }
        s_tx[s_tx_head] = Buf[i];
        s_tx_head = next;
    }

    USART_ITConfig(BSP_UART, USART_IT_TXE, ENABLE);   /* 已经在发就自然是开着的 */
}

/**
  * @brief  发送缓冲还剩多少空位
  */
uint16_t UART2_TxFree(void)
{
    uint16_t head = s_tx_head;
    uint16_t tail = s_tx_tail;
    uint16_t used = (uint16_t)((head - tail) & (UART2_TX_BUF_SIZE - 1U));

    return (uint16_t)(UART2_TX_BUF_SIZE - 1U - used);
}

/**
  * @brief  发字符串
  */
void UART2_SendString(const char *Str)
{
    if (Str == 0)
    {
        return;
    }
    UART2_SendArray((const uint8_t *)Str, (uint16_t)strlen(Str));
}

/**
  * @brief  printf 风格输出
  */
void UART2_Printf(const char *Fmt, ...)
{
    char    buf[128];
    int     n;
    va_list ap;

    if (Fmt == 0)
    {
        return;
    }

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

    UART2_SendArray((const uint8_t *)buf, (uint16_t)n);
}

/**
  * @brief  缓冲里还有多少字节
  */
uint16_t UART2_Available(void)
{
    uint16_t head = s_head;
    uint16_t tail = s_tail;

    return (uint16_t)((head - tail) & (UART2_RX_BUF_SIZE - 1U));
}

/**
  * @brief  取一个字节
  */
uint8_t UART2_ReadByte(uint8_t *Byte)
{
    if (Byte == 0)
    {
        return 0U;
    }
    if (s_tail == s_head)
    {
        return 0U;                              /* 空 */
    }

    *Byte = s_rx[s_tail];
    s_tail = (uint16_t)((s_tail + 1U) & (UART2_RX_BUF_SIZE - 1U));

    return 1U;
}

/**
  * @brief  取一行（不破坏数据：凑不齐就原样留着）
  */
uint16_t UART2_ReadLine(char *Buf, uint16_t MaxLen)
{
    uint16_t avail;
    uint16_t i;
    uint16_t idx;
    uint8_t  found = 0U;
    uint16_t n = 0U;

    if ((Buf == 0) || (MaxLen < 2U))
    {
        return 0U;
    }

    avail = UART2_Available();

    /* 先找 '\n'，找不到就一个字节都不动 */
    for (i = 0U; i < avail; i++)
    {
        idx = (uint16_t)((s_tail + i) & (UART2_RX_BUF_SIZE - 1U));
        if (s_rx[idx] == (uint8_t)'\n')
        {
            found = 1U;
            break;
        }
    }

    if (found == 0U)
    {
        return 0U;
    }

    /* 取到换行之前，最多 MaxLen-1 个字符 */
    for (i = 0U; i <= avail; i++)
    {
        uint8_t b;

        if (UART2_ReadByte(&b) == 0U)
        {
            break;
        }
        if (b == (uint8_t)'\n')
        {
            break;
        }
        if (b == (uint8_t)'\r')
        {
            continue;                           /* 吞掉 CR */
        }
        if (n < (uint16_t)(MaxLen - 1U))
        {
            Buf[n] = (char)b;
            n++;
        }
    }

    Buf[n] = '\0';
    return n;
}

/**
  * @brief  清空接收缓冲
  */
void UART2_FlushRx(void)
{
    s_tail = s_head;
}

/**
  * @brief  接收中断
  */
void UART2_IrqHandler(void)
{
    /* ---- 发送：搬一个字节出去，缓冲空了就关掉 TXE 中断 ---- */
    if (USART_GetITStatus(BSP_UART, USART_IT_TXE) != RESET)
    {
        if (s_tx_tail != s_tx_head)
        {
            USART_SendData(BSP_UART, s_tx[s_tx_tail]);
            s_tx_tail = (uint16_t)((s_tx_tail + 1U) & (UART2_TX_BUF_SIZE - 1U));
        }
        else
        {
            USART_ITConfig(BSP_UART, USART_IT_TXE, DISABLE);  /* 发完了，别空转 */
        }
    }

    /* ---- 接收：进环形缓冲 ---- */
    if (USART_GetITStatus(BSP_UART, USART_IT_RXNE) != RESET)
    {
        uint8_t  data = (uint8_t)USART_ReceiveData(BSP_UART);
        uint16_t next = (uint16_t)((s_head + 1U) & (UART2_RX_BUF_SIZE - 1U));

        if (next != s_tail)                     /* 满了就丢弃新字节 */
        {
            s_rx[s_head] = data;
            s_head = next;
        }

        USART_ClearITPendingBit(BSP_UART, USART_IT_RXNE);
    }

    /* 溢出错误：读 DR 清标志，避免中断风暴 */
    if (USART_GetFlagStatus(BSP_UART, USART_FLAG_ORE) != RESET)
    {
        (void)USART_ReceiveData(BSP_UART);
    }
}

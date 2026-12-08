/**
  ******************************************************************************
  * @file    bsp/bsp_spi2.c
  * @brief   SPI2 共用底层实现
  ******************************************************************************
  */

#include "bsp_spi2.h"
#include "bsp_pinout.h"

/* 当前模式，避免每次都重写 CR1 */
static uint8_t  s_mode = 0xFFU;         /* 0xFF = 还没配置过 */
static uint16_t s_prescaler = BSP_SPI2_DEFAULT_PRESCALER;
static uint8_t  s_pins_on_spi = 1U;     /* 1 = SCK/MOSI/MISO 挂在 SPI2 复用；0 = 挂成普通 GPIO */

static void SPI2_ApplyConfig(void);      /* 前置声明：下面的 SPI2_AttachBus 要用 */

/**
  * @brief  把总线三根线挂到 SPI2 复用，或者切成普通 GPIO
  * @param  ToSpi 1 = 复用（硬件 SPI 用，NRF24）；0 = 普通 GPIO（软件 SPI 用，BMI088）
  * @note   为什么需要这个：
  *           BMI088 用**软件 bit-bang**（和官方驱动一致：这颗模块的 SDO 在硬件 SPI
  *           的字节间隙里余量不够，突发读容易错位），而 NRF24L01 继续用硬件 SPI2。
  *           两者共用 PC2/PC3/PB10，所以谁用之前先把自己的引脚模式挂上。
  *
  *         切换开销：一次 3 个 GPIO_Init（约 1µs），按事务切换完全能接受。
  *         状态有缓存，重复调用是零开销。
  */
void SPI2_AttachBus(uint8_t ToSpi)
{
    GPIO_InitTypeDef gpio;

    if (ToSpi != 0U)
    {
        if (s_pins_on_spi != 0U)
        {
            return;
        }

        GPIO_StructInit(&gpio);
        gpio.GPIO_Mode  = GPIO_Mode_AF;
        gpio.GPIO_OType = GPIO_OType_PP;
        gpio.GPIO_Speed = GPIO_High_Speed;
        gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;

        gpio.GPIO_Pin = SPI2_SCK_PIN;
        GPIO_Init(SPI2_SCK_PORT, &gpio);

        gpio.GPIO_Pin = SPI2_MOSI_PIN;
        GPIO_Init(SPI2_MOSI_PORT, &gpio);

        gpio.GPIO_Pin  = SPI2_MISO_PIN;
        gpio.GPIO_PuPd = GPIO_PuPd_UP;
        GPIO_Init(SPI2_MISO_PORT, &gpio);

        GPIO_PinAFConfig(SPI2_SCK_PORT,  SPI2_SCK_PIN_SRC,  SPI2_SCK_AF);
        GPIO_PinAFConfig(SPI2_MOSI_PORT, SPI2_MOSI_PIN_SRC, SPI2_MOSI_AF);
        GPIO_PinAFConfig(SPI2_MISO_PORT, SPI2_MISO_PIN_SRC, SPI2_MISO_AF);

        s_pins_on_spi = 1U;

        /* 引脚刚接回来，外设重新使能一次最保险 */
        s_mode = 0xFFU;
        SPI2_ApplyConfig();
    }
    else
    {
        if (s_pins_on_spi == 0U)
        {
            return;
        }

        SPI_Cmd(BSP_SPI2, DISABLE);

        GPIO_StructInit(&gpio);
        gpio.GPIO_Mode  = GPIO_Mode_OUT;
        gpio.GPIO_OType = GPIO_OType_PP;
        gpio.GPIO_Speed = GPIO_High_Speed;
        gpio.GPIO_PuPd  = GPIO_PuPd_UP;

        gpio.GPIO_Pin = SPI2_SCK_PIN;
        GPIO_Init(SPI2_SCK_PORT, &gpio);

        gpio.GPIO_Pin = SPI2_MOSI_PIN;
        GPIO_Init(SPI2_MOSI_PORT, &gpio);

        /* MISO 是输入，内部上拉（没人驱动时读 1，一眼看出"没芯片应答"） */
        gpio.GPIO_Mode = GPIO_Mode_IN;
        gpio.GPIO_Pin  = SPI2_MISO_PIN;
        GPIO_Init(SPI2_MISO_PORT, &gpio);

        s_pins_on_spi = 0U;
    }
}

/**
  * @brief  当前总线是否挂在 SPI2 复用上（软件 SPI 用之前可以查一下）
  */
uint8_t SPI2_BusOnSpi(void)
{
    return s_pins_on_spi;
}

/**
  * @brief  按 s_mode / s_prescaler 重新配置 SPI2
  * @note   ★ 这里**全量重配**，不再"读 CR1 -> 改几个位 -> 写回"。
  *         读改写依赖"CR1 里其它位一定是对的"，只要有一次残留（MSTR / DFF / SSM / SSI
  *         任何一位不对），配出来的模式和 s_mode 以为的就对不上；更糟的是 s_mode
  *         缓存会让之后每次 SPI2_SetMode(MODE_3) 都直接 return ——
  *         错一次就永久错，而且读出去的字节看着"有来有回"，只是从机根本没在应答。
  *         用 SPI_I2S_DeInit() 把外设整个复位再用 SPI_Init 重配，不留任何残留。
  */
static void SPI2_ApplyConfig(void)
{
    SPI_InitTypeDef spi;

    SPI_Cmd(BSP_SPI2, DISABLE);
    SPI_I2S_DeInit(BSP_SPI2);

    spi.SPI_Direction         = SPI_Direction_2Lines_FullDuplex;
    spi.SPI_Mode              = SPI_Mode_Master;
    spi.SPI_DataSize          = SPI_DataSize_8b;
    spi.SPI_CPOL              = (s_mode == BSP_SPI2_MODE_3) ? SPI_CPOL_High : SPI_CPOL_Low;
    spi.SPI_CPHA              = (s_mode == BSP_SPI2_MODE_3) ? SPI_CPHA_2Edge : SPI_CPHA_1Edge;
    spi.SPI_NSS               = SPI_NSS_Soft;
    spi.SPI_BaudRatePrescaler = s_prescaler;
    spi.SPI_FirstBit          = SPI_FirstBit_MSB;
    spi.SPI_CRCPolynomial     = 7U;
    SPI_Init(BSP_SPI2, &spi);

    SPI_Cmd(BSP_SPI2, ENABLE);
}

/**
  * @brief  初始化 SPI2
  */
void SPI2_Init(uint16_t Prescaler)
{
    GPIO_InitTypeDef gpio;
    SPI_InitTypeDef  spi;

    /* ---- 时钟 ---- */
    RCC_AHB1PeriphClockCmd(SPI2_SCK_GPIO_CLK | SPI2_MISO_GPIO_CLK | SPI2_MOSI_GPIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(BSP_SPI2_CLK, ENABLE);

    /* ---- SCK / MOSI：复用推挽 ---- */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_High_Speed;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;

    gpio.GPIO_Pin = SPI2_SCK_PIN;
    GPIO_Init(SPI2_SCK_PORT, &gpio);

    gpio.GPIO_Pin = SPI2_MOSI_PIN;
    GPIO_Init(SPI2_MOSI_PORT, &gpio);

    /* ---- MISO：复用输入，加上拉避免 CS 空档期悬空 ---- */
    gpio.GPIO_Pin  = SPI2_MISO_PIN;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(SPI2_MISO_PORT, &gpio);

    GPIO_PinAFConfig(SPI2_SCK_PORT,  SPI2_SCK_PIN_SRC,  SPI2_SCK_AF);
    GPIO_PinAFConfig(SPI2_MOSI_PORT, SPI2_MOSI_PIN_SRC, SPI2_MOSI_AF);
    GPIO_PinAFConfig(SPI2_MISO_PORT, SPI2_MISO_PIN_SRC, SPI2_MISO_AF);

    /* ---- SPI2 参数 ---- */
    SPI_I2S_DeInit(BSP_SPI2);

    spi.SPI_Direction         = SPI_Direction_2Lines_FullDuplex;
    spi.SPI_Mode              = SPI_Mode_Master;
    spi.SPI_DataSize          = SPI_DataSize_8b;
    spi.SPI_CPOL              = SPI_CPOL_Low;       /* 默认模式 0 */
    spi.SPI_CPHA              = SPI_CPHA_1Edge;
    spi.SPI_NSS               = SPI_NSS_Soft;       /* CS 由软件控制 */
    spi.SPI_BaudRatePrescaler = (Prescaler != 0U) ? Prescaler : BSP_SPI2_DEFAULT_PRESCALER;
    spi.SPI_FirstBit          = SPI_FirstBit_MSB;
    spi.SPI_CRCPolynomial     = 7U;
    SPI_Init(BSP_SPI2, &spi);

    s_prescaler = spi.SPI_BaudRatePrescaler;
    s_mode      = BSP_SPI2_MODE_0;

    SPI_Cmd(BSP_SPI2, ENABLE);
}

/**
  * @brief  切换 SPI 模式
  */
void SPI2_SetMode(uint8_t Mode)
{
    /* 要用硬件 SPI 了，先把引脚挂回复用（BMI088 的软件 SPI 可能刚用过） */
    SPI2_AttachBus(1U);

    if (Mode != BSP_SPI2_MODE_0)
    {
        Mode = BSP_SPI2_MODE_3;
    }

    if (Mode == s_mode)
    {
        return;                         /* 已经是对的，零开销 */
    }

    s_mode = Mode;
    SPI2_ApplyConfig();
}

/**
  * @brief  强制按指定模式重配（不信 s_mode 缓存）
  * @note   排障用：调用前不管 SPI 处于什么状态，调完一定是指定模式
  */
void SPI2_ForceMode(uint8_t Mode)
{
    SPI2_AttachBus(1U);                 /* 硬件 SPI 必须在复用模式下 */

    if (Mode != BSP_SPI2_MODE_0)
    {
        Mode = BSP_SPI2_MODE_3;
    }

    s_mode = Mode;
    SPI2_ApplyConfig();
}

/**
  * @brief  等最后一个 bit 彻底移完（BSY=0）
  * @note   RXNE 只表示第 8 个采样边沿到了，此时 SPI 可能还在收尾。
  *         在这之前就把 CS 拉高，从机会把这一帧当成"没发完"丢掉，
  *         表现就是 ID 读回 0xFE / 0xFF —— 而代码看起来完全正常。
  *         所以每次事务结束、拉高 CS 之前都要先等这一下。
  */
void SPI2_WaitIdle(void)
{
    uint32_t guard = 0x10000U;

    while ((SPI_I2S_GetFlagStatus(BSP_SPI2, SPI_I2S_FLAG_BSY) == SET) && (guard > 0U))
    {
        guard--;
    }
}


/**
  * @brief  交换一个字节
  */
uint8_t SPI2_SwapByte(uint8_t TxByte)
{
    uint32_t guard = 0x10000U;

    /* 保险：万一引脚还挂在 GPIO 上（上一笔是 BMI088 的软件 SPI），先挂回来 */
    if (s_pins_on_spi == 0U)
    {
        SPI2_AttachBus(1U);
    }

    /* 等发送缓冲区空 */
    while (SPI_I2S_GetFlagStatus(BSP_SPI2, SPI_I2S_FLAG_TXE) == RESET)
    {
        if (--guard == 0U)
        {
            return 0xFFU;
        }
    }

    SPI_I2S_SendData(BSP_SPI2, TxByte);

    /* 等接收缓冲区非空 */
    guard = 0x10000U;
    while (SPI_I2S_GetFlagStatus(BSP_SPI2, SPI_I2S_FLAG_RXNE) == RESET)
    {
        if (--guard == 0U)
        {
            return 0xFFU;
        }
    }

    return (uint8_t)SPI_I2S_ReceiveData(BSP_SPI2);
}

/**
  * @brief  连续写
  */
void SPI2_WriteBytes(const uint8_t *Buf, uint16_t Len)
{
    uint16_t i;

    if (Buf == 0)
    {
        return;
    }

    for (i = 0U; i < Len; i++)
    {
        (void)SPI2_SwapByte(Buf[i]);
    }
}

/**
  * @brief  连续读
  */
void SPI2_ReadBytes(uint8_t *Buf, uint16_t Len, uint8_t Dummy)
{
    uint16_t i;

    if (Buf == 0)
    {
        return;
    }

    for (i = 0U; i < Len; i++)
    {
        Buf[i] = SPI2_SwapByte(Dummy);
    }
}

/**
  ******************************************************************************
  * @file    bsp/bsp_nrf24.c
  * @brief   NRF24L01 驱动实现
  *
  *          移植自 drivers/nrf/NRF24L01-V1.0（STM32F1 标准库版本），改动：
  *            1. 引脚全部取自 bsp_pinout.h；
  *            2. 不用 IRQ 引脚（PA15 被蜂鸣器占了），改成轮询 STATUS；
  *            3. 收发改成"发出去 + 稍后查结果"的两段式，主循环里不阻塞；
  *            4. 每次 SPI 事务后留 2µs 空隙，保证和 BMI088 共总线时不串。
  ******************************************************************************
  */

#include "bsp_nrf24.h"
#include "bsp_pinout.h"
#include "bsp_spi2.h"
#include "bsp_clock.h"

/*==============================================================================
 * 内部状态
 *============================================================================*/
static uint8_t s_present  = 0U;
static uint8_t s_payload  = NRF24_DEFAULT_PAYLOAD;
static uint8_t s_tx_busy  = 0U;

/* 默认地址（收发一致，便于两块板对通） */
static const uint8_t s_default_addr[NRF24_ADDR_WIDTH] = { 0x12U, 0x34U, 0x56U, 0x78U, 0x9AU };

/*==============================================================================
 * CE / CSN
 *============================================================================*/

static void Nrf_PinsInit(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB1PeriphClockCmd(NRF_CE_GPIO_CLK | NRF_CSN_GPIO_CLK, ENABLE);

    /* 先把两个都置成空闲电平：CE=0（不接收），CSN=1（不选中） */
    GPIO_ResetBits(NRF_CE_PORT, NRF_CE_PIN);
    GPIO_SetBits(NRF_CSN_PORT, NRF_CSN_PIN);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_High_Speed;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;

    gpio.GPIO_Pin = NRF_CE_PIN;
    GPIO_Init(NRF_CE_PORT, &gpio);

    gpio.GPIO_Pin = NRF_CSN_PIN;
    GPIO_Init(NRF_CSN_PORT, &gpio);

    GPIO_ResetBits(NRF_CE_PORT, NRF_CE_PIN);
    GPIO_SetBits(NRF_CSN_PORT, NRF_CSN_PIN);
}

static void Nrf_Ce(uint8_t Level)
{
    if (Level != 0U)
    {
        GPIO_SetBits(NRF_CE_PORT, NRF_CE_PIN);
    }
    else
    {
        GPIO_ResetBits(NRF_CE_PORT, NRF_CE_PIN);
    }
}

static void Nrf_Csn(uint8_t Level)
{
    if (Level != 0U)
    {
        GPIO_SetBits(NRF_CSN_PORT, NRF_CSN_PIN);
    }
    else
    {
        GPIO_ResetBits(NRF_CSN_PORT, NRF_CSN_PIN);
    }
}

/*==============================================================================
 * SPI 事务（每次都以 CSN 下拉开始、拉高结束）
 *============================================================================*/

/** @brief 发一条单字节命令 */
static void Nrf_Cmd(uint8_t Cmd)
{
    SPI2_SetMode(BSP_SPI2_MODE_0);
    Nrf_Csn(0U);
    (void)SPI2_SwapByte(Cmd);
    Nrf_Csn(1U);
    BSP_Delay_Us(2U);
}

/** @brief 读寄存器（可连续多字节） */
static void Nrf_ReadRegs(uint8_t Reg, uint8_t *Buf, uint8_t Len)
{
    SPI2_SetMode(BSP_SPI2_MODE_0);
    Nrf_Csn(0U);
    (void)SPI2_SwapByte((uint8_t)(NRF24_CMD_R_REGISTER | (Reg & 0x1FU)));
    SPI2_ReadBytes(Buf, Len, 0x00U);
    Nrf_Csn(1U);
    BSP_Delay_Us(2U);
}

/** @brief 写寄存器（可连续多字节） */
static void Nrf_WriteRegs(uint8_t Reg, const uint8_t *Buf, uint8_t Len)
{
    SPI2_SetMode(BSP_SPI2_MODE_0);
    Nrf_Csn(0U);
    (void)SPI2_SwapByte((uint8_t)(NRF24_CMD_W_REGISTER | (Reg & 0x1FU)));
    SPI2_WriteBytes(Buf, Len);
    Nrf_Csn(1U);
    BSP_Delay_Us(2U);
}

/** @brief 发一条命令并跟数据（比如 W_TX_PAYLOAD） */
static void Nrf_CmdWithData(uint8_t Cmd, const uint8_t *Buf, uint8_t Len)
{
    SPI2_SetMode(BSP_SPI2_MODE_0);
    Nrf_Csn(0U);
    (void)SPI2_SwapByte(Cmd);
    SPI2_WriteBytes(Buf, Len);
    Nrf_Csn(1U);
    BSP_Delay_Us(2U);
}

/** @brief 发一条命令并读回数据（比如 R_RX_PAYLOAD） */
static void Nrf_CmdReadData(uint8_t Cmd, uint8_t *Buf, uint8_t Len)
{
    SPI2_SetMode(BSP_SPI2_MODE_0);
    Nrf_Csn(0U);
    (void)SPI2_SwapByte(Cmd);
    SPI2_ReadBytes(Buf, Len, 0x00U);
    Nrf_Csn(1U);
    BSP_Delay_Us(2U);
}

/*==============================================================================
 * 对外接口
 *============================================================================*/

uint8_t NRF24_ReadReg(uint8_t Reg)
{
    uint8_t v = 0U;

    Nrf_ReadRegs(Reg, &v, 1U);
    return v;
}

void NRF24_WriteReg(uint8_t Reg, uint8_t Value)
{
    Nrf_WriteRegs(Reg, &Value, 1U);
}

uint8_t NRF24_ReadStatus(void)
{
    uint8_t st;

    /* 写 STATUS 的 1 会清除对应标志，这里读一次再写回清除 */
    Nrf_ReadRegs(NRF24_REG_STATUS, &st, 1U);

    if (st != 0U)
    {
        NRF24_WriteReg(NRF24_REG_STATUS, st);
    }
    return st;
}

void NRF24_FlushAll(void)
{
    Nrf_Cmd(NRF24_CMD_FLUSH_TX);
    Nrf_Cmd(NRF24_CMD_FLUSH_RX);
    NRF24_WriteReg(NRF24_REG_STATUS,
                   (uint8_t)(NRF24_STATUS_RX_DR | NRF24_STATUS_TX_DS | NRF24_STATUS_MAX_RT));
    s_tx_busy = 0U;
}

uint8_t NRF24_IsPresent(void)
{
    return s_present;
}

void NRF24_SetChannel(uint8_t Channel)
{
    if (Channel > 125U)
    {
        Channel = 125U;
    }
    NRF24_WriteReg(NRF24_REG_RF_CH, Channel);
}

void NRF24_SetAddress(const uint8_t *Addr5)
{
    if (Addr5 == 0)
    {
        return;
    }

    Nrf_WriteRegs(NRF24_REG_TX_ADDR,    Addr5, NRF24_ADDR_WIDTH);
    Nrf_WriteRegs(NRF24_REG_RX_ADDR_P0, Addr5, NRF24_ADDR_WIDTH);
}

void NRF24_SetPayloadSize(uint8_t Size)
{
    if ((Size == 0U) || (Size > NRF24_MAX_PAYLOAD))
    {
        Size = NRF24_DEFAULT_PAYLOAD;
    }

    s_payload = Size;
    NRF24_WriteReg(NRF24_REG_RX_PW_P0, Size);
}

/**
  * @brief  初始化
  */
uint8_t NRF24_Init(void)
{
    uint8_t cfg;
    uint8_t rf;

    s_present = 0U;
    s_tx_busy = 0U;

    Nrf_PinsInit();
    SPI2_SetMode(BSP_SPI2_MODE_0);

    /* 上电稳定 */
    BSP_Delay_Ms(100U);

    /* ---- 探测：写 CONFIG 再读回 ---- */
    NRF24_WriteReg(NRF24_REG_CONFIG, NRF24_CONFIG_EN_CRC);
    cfg = NRF24_ReadReg(NRF24_REG_CONFIG);

    if (cfg != NRF24_CONFIG_EN_CRC)
    {
        /* 读回不对：模块没插好 / 没供电 / MISO 断 */
        return 0U;
    }

    /* ---- 基本配置 ---- */
    NRF24_WriteReg(NRF24_REG_EN_AA,      0x3FU);   /* 6 个通道都开自动应答 */
    NRF24_WriteReg(NRF24_REG_EN_RXADDR,  0x03U);   /* 只用 P0/P1 */
    NRF24_WriteReg(NRF24_REG_SETUP_AW,   0x03U);   /* 5 字节地址 */
    NRF24_WriteReg(NRF24_REG_SETUP_RETR, 0x1FU);   /* 重传间隔 500us，重试 15 次 */

    /* RF_SETUP：1Mbps + 0dBm（想要更远可以换 250kbps：0x26） */
    rf = 0x06U;
    NRF24_WriteReg(NRF24_REG_RF_SETUP, rf);

    NRF24_SetChannel(NRF24_DEFAULT_CHANNEL);
    NRF24_SetAddress(s_default_addr);
    NRF24_SetPayloadSize(NRF24_DEFAULT_PAYLOAD);

    NRF24_FlushAll();

    /* ---- 上电并进入接收 ---- */
    cfg = (uint8_t)(NRF24_CONFIG_EN_CRC |
                    NRF24_CONFIG_MASK_RX_DR |
                    NRF24_CONFIG_MASK_TX_DS |
                    NRF24_CONFIG_MASK_MAX_RT |
                    NRF24_CONFIG_PWR_UP);

    NRF24_WriteReg(NRF24_REG_CONFIG, cfg);
    BSP_Delay_Ms(2U);                              /* PWR_UP 后要 1.5ms */

    s_present = 1U;
    NRF24_StartRx();

    return 1U;
}

void NRF24_StartRx(void)
{
    uint8_t cfg;

    if (s_present == 0U)
    {
        return;
    }

    cfg = NRF24_ReadReg(NRF24_REG_CONFIG);
    cfg |= (uint8_t)(NRF24_CONFIG_PWR_UP | NRF24_CONFIG_PRIM_RX);
    NRF24_WriteReg(NRF24_REG_CONFIG, cfg);

    Nrf_Ce(1U);                                     /* CE 高 = 开始接收 */
    BSP_Delay_Us(150U);
}

void NRF24_StopRx(void)
{
    Nrf_Ce(0U);
}

/**
  * @brief  发送一包
  */
uint8_t NRF24_Send(const uint8_t *Data, uint8_t Len)
{
    uint8_t cfg;

    if ((s_present == 0U) || (Data == 0) || (Len == 0U))
    {
        return 0U;
    }
    if (Len > s_payload)
    {
        Len = s_payload;
    }

    /* 1. 退到待机（CE 低），关接收 */
    Nrf_Ce(0U);

    cfg = NRF24_ReadReg(NRF24_REG_CONFIG);
    cfg &= (uint8_t)~NRF24_CONFIG_PRIM_RX;
    NRF24_WriteReg(NRF24_REG_CONFIG, cfg);

    /* 2. 清 FIFO 和标志 */
    Nrf_Cmd(NRF24_CMD_FLUSH_TX);
    NRF24_WriteReg(NRF24_REG_STATUS,
                   (uint8_t)(NRF24_STATUS_TX_DS | NRF24_STATUS_MAX_RT | NRF24_STATUS_RX_DR));

    /* 3. 写载荷 */
    Nrf_CmdWithData(NRF24_CMD_W_TX_PAYLOAD, Data, Len);

    /* 4. CE 拉高 >10us 触发发送，然后拉低 */
    Nrf_Ce(1U);
    BSP_Delay_Us(15U);
    Nrf_Ce(0U);

    s_tx_busy = 1U;
    return 1U;
}

/**
  * @brief  查询发送结果
  */
uint8_t NRF24_TxResult(void)
{
    uint8_t st;

    if (s_tx_busy == 0U)
    {
        return 0U;
    }

    st = NRF24_ReadReg(NRF24_REG_STATUS);

    if ((st & NRF24_STATUS_TX_DS) != 0U)
    {
        NRF24_WriteReg(NRF24_REG_STATUS, NRF24_STATUS_TX_DS);
        s_tx_busy = 0U;

        /* 回到接收模式，方便一问一答 */
        NRF24_StartRx();
        return 1U;
    }

    if ((st & NRF24_STATUS_MAX_RT) != 0U)
    {
        NRF24_WriteReg(NRF24_REG_STATUS, NRF24_STATUS_MAX_RT);
        Nrf_Cmd(NRF24_CMD_FLUSH_TX);
        s_tx_busy = 0U;

        NRF24_StartRx();
        return 2U;
    }

    return 0U;                                      /* 还在发 */
}

/**
  * @brief  有没有待读数据
  */
uint8_t NRF24_DataReady(void)
{
    if (s_present == 0U)
    {
        return 0U;
    }

    return ((NRF24_ReadReg(NRF24_REG_STATUS) & NRF24_STATUS_RX_DR) != 0U) ? 1U : 0U;
}

/**
  * @brief  读一包
  */
uint8_t NRF24_Read(uint8_t *Data, uint8_t Len)
{
    uint8_t n;

    if ((s_present == 0U) || (Data == 0) || (Len == 0U))
    {
        return 0U;
    }
    if (Len > s_payload)
    {
        Len = s_payload;
    }

    Nrf_CmdReadData(NRF24_CMD_R_RX_PAYLOAD, Data, Len);

    NRF24_WriteReg(NRF24_REG_STATUS, NRF24_STATUS_RX_DR);
    Nrf_Cmd(NRF24_CMD_FLUSH_RX);

    n = Len;
    return n;
}

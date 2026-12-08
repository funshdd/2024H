/**
  ******************************************************************************
  * @file    bsp/bsp_key.c
  * @brief   4 键扫描 / 去抖 / 事件队列 实现
  ******************************************************************************
  */

#include "bsp_key.h"
#include "bsp_pinout.h"
#include "bsp_clock.h"

/*------------------------------------------------------------------------------
 * 单个按键的运行时状态
 *----------------------------------------------------------------------------*/
typedef struct
{
    GPIO_TypeDef *Port;
    uint16_t      Pin;
    uint32_t      GpioClock;

    uint8_t       Stable;       /* 1 = 已确认按下 */
    uint8_t       FilterCnt;    /* 去抖计数     */
    uint8_t       LongSent;     /* 长按事件已发 */
    uint16_t      PressCnt;     /* 累计按下次数 */
    uint32_t      PressMs;      /* 按下时刻     */
    uint32_t      RepeatMs;     /* 下次连发时刻 */
} KeyObj_t;

/*------------------------------------------------------------------------------
 * 按键表：顺序与 KeyId_t 一致
 *----------------------------------------------------------------------------*/
static KeyObj_t s_keys[KEY_ID_NUM] =
{
    { KEY_UP_PORT,   KEY_UP_PIN,   KEY_UP_GPIO_CLK,   0U, 0U, 0U, 0U, 0U, 0U },
    { KEY_DOWN_PORT, KEY_DOWN_PIN, KEY_DOWN_GPIO_CLK, 0U, 0U, 0U, 0U, 0U, 0U },
    { KEY_OK_PORT,   KEY_OK_PIN,   KEY_OK_GPIO_CLK,   0U, 0U, 0U, 0U, 0U, 0U },
    { KEY_BACK_PORT, KEY_BACK_PIN, KEY_BACK_GPIO_CLK, 0U, 0U, 0U, 0U, 0U, 0U }
};

static const char *const s_key_name[KEY_ID_NUM] =
{
    "UP", "DOWN", "OK", "BACK"
};

/*------------------------------------------------------------------------------
 * 事件环形队列
 *----------------------------------------------------------------------------*/
static KeyEvent_t s_queue[KEY_EVENT_QUEUE_SIZE];
static uint8_t    s_q_head;     /* 出队位置 */
static uint8_t    s_q_tail;     /* 入队位置 */
static uint8_t    s_q_count;

/* 上一次扫描的时刻 */
static uint32_t   s_last_scan_ms;

/*==============================================================================
 * 内部函数
 *============================================================================*/

/**
  * @brief  读一个键的原始电平，返回 1 = 按下
  */
static uint8_t Key_ReadRaw(uint8_t Index)
{
    uint8_t level;

    level = GPIO_ReadInputDataBit(s_keys[Index].Port, s_keys[Index].Pin);

#if (KEY_ACTIVE_LOW != 0)
    return (level == 0U) ? 1U : 0U;
#else
    return (level != 0U) ? 1U : 0U;
#endif
}

/**
  * @brief  把事件压入队列；队列满则丢弃（并丢弃最早的一个，保证手感）
  */
static void Key_PushEvent(KeyId_t Id, KeyEventType_t Type)
{
    if (s_q_count >= KEY_EVENT_QUEUE_SIZE)
    {
        /* 队列满：丢掉最老的一个，避免用户按键完全无响应 */
        s_q_head = (uint8_t)((s_q_head + 1U) % KEY_EVENT_QUEUE_SIZE);
        s_q_count--;
    }

    s_queue[s_q_tail].Id   = Id;
    s_queue[s_q_tail].Type = Type;
    s_q_tail = (uint8_t)((s_q_tail + 1U) % KEY_EVENT_QUEUE_SIZE);
    s_q_count++;
}

/**
  * @brief  处理单个键的状态机
  */
static void Key_UpdateOne(uint8_t Index, uint32_t Now)
{
    KeyObj_t *key = &s_keys[Index];
    uint8_t   raw  = Key_ReadRaw(Index);

    /* ---------------- 1. 去抖 ---------------- */
    if (raw == key->Stable)
    {
        key->FilterCnt = 0U;
    }
    else
    {
        key->FilterCnt++;
        if (key->FilterCnt >= KEY_DEBOUNCE_CNT)
        {
            key->FilterCnt = 0U;
            key->Stable    = raw;

            if (raw != 0U)
            {
                /* 刚按下 */
                key->PressMs  = Now;
                key->LongSent = 0U;
                key->PressCnt++;
                Key_PushEvent((KeyId_t)Index, KEY_EVENT_PRESS);
            }
            else
            {
                /* 刚抬起 */
                Key_PushEvent((KeyId_t)Index, KEY_EVENT_RELEASE);
            }
        }
    }

    /* ---------------- 2. 长按 / 连发 ---------------- */
    if (key->Stable == 0U)
    {
        return;
    }

    if (key->LongSent == 0U)
    {
        if ((uint32_t)(Now - key->PressMs) >= KEY_LONG_PRESS_MS)
        {
            key->LongSent = 1U;
            Key_PushEvent((KeyId_t)Index, KEY_EVENT_LONG_PRESS);

#if (KEY_REPEAT_ENABLE != 0)
            key->RepeatMs = Now + KEY_REPEAT_DELAY_MS;
#endif
        }
    }
#if (KEY_REPEAT_ENABLE != 0)
    else if ((int32_t)(Now - key->RepeatMs) >= 0)
    {
        key->RepeatMs = Now + KEY_REPEAT_PERIOD_MS;
        Key_PushEvent((KeyId_t)Index, KEY_EVENT_REPEAT);
    }
#endif
}

/*==============================================================================
 * 对外接口
 *============================================================================*/

/**
  * @brief  初始化按键 GPIO
  */
void Key_Init(void)
{
    GPIO_InitTypeDef gpio;
    uint8_t i;

    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode  = GPIO_Mode_IN;
    gpio.GPIO_Speed = GPIO_Fast_Speed;
#if (KEY_ACTIVE_LOW != 0)
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;         /* 按下接地 -> 需要上拉 */
#else
    gpio.GPIO_PuPd  = GPIO_PuPd_DOWN;       /* 按下接高 -> 需要下拉 */
#endif

    for (i = 0U; i < KEY_ID_NUM; i++)
    {
        /* 4 个键分属 GPIOA / GPIOC，按表逐个开时钟 */
        RCC_AHB1PeriphClockCmd(s_keys[i].GpioClock, ENABLE);

        gpio.GPIO_Pin = s_keys[i].Pin;
        GPIO_Init(s_keys[i].Port, &gpio);

        s_keys[i].Stable    = 0U;
        s_keys[i].FilterCnt = 0U;
        s_keys[i].LongSent  = 0U;
        s_keys[i].PressCnt  = 0U;
        s_keys[i].PressMs   = 0U;
        s_keys[i].RepeatMs  = 0U;
    }

    s_q_head      = 0U;
    s_q_tail      = 0U;
    s_q_count     = 0U;
    s_last_scan_ms = BSP_Tick_Get();

    /* 引脚配置后给内部上下拉一点建立时间 */
    BSP_Delay_Ms(2U);
}

/**
  * @brief  周期扫描（内部按 KEY_SCAN_PERIOD_MS 限速）
  */
void Key_Scan(void)
{
    uint32_t now = BSP_Tick_Get();
    uint8_t  i;

    if ((uint32_t)(now - s_last_scan_ms) < KEY_SCAN_PERIOD_MS)
    {
        return;
    }
    s_last_scan_ms = now;

    for (i = 0U; i < KEY_ID_NUM; i++)
    {
        Key_UpdateOne(i, now);
    }
}

/**
  * @brief  取一个事件
  */
uint8_t Key_GetEvent(KeyEvent_t *Event)
{
    if ((Event == 0) || (s_q_count == 0U))
    {
        return 0U;
    }

    *Event   = s_queue[s_q_head];
    s_q_head = (uint8_t)((s_q_head + 1U) % KEY_EVENT_QUEUE_SIZE);
    s_q_count--;

    return 1U;
}

/**
  * @brief  查询某个键是否按下
  */
uint8_t Key_IsPressed(KeyId_t Id)
{
    if (Id >= KEY_ID_NUM)
    {
        return 0U;
    }
    return s_keys[Id].Stable;
}

/**
  * @brief  按下状态位图
  */
uint8_t Key_GetPressedMask(void)
{
    uint8_t mask = 0U;
    uint8_t i;

    for (i = 0U; i < KEY_ID_NUM; i++)
    {
        if (s_keys[i].Stable != 0U)
        {
            mask |= (uint8_t)(1U << i);
        }
    }
    return mask;
}

/**
  * @brief  累计按下次数
  */
uint16_t Key_GetPressCount(KeyId_t Id)
{
    if (Id >= KEY_ID_NUM)
    {
        return 0U;
    }
    return s_keys[Id].PressCnt;
}

/**
  * @brief  按键名
  */
const char *Key_GetName(KeyId_t Id)
{
    if (Id >= KEY_ID_NUM)
    {
        return "?";
    }
    return s_key_name[Id];
}

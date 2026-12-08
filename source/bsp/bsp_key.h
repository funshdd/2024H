/**
  ******************************************************************************
  * @file    bsp/bsp_key.h
  * @brief   4 个按键驱动（UP / DOWN / OK / BACK）
  *
  *          硬件（docs/pinout.txt）：
  *              PA4  UP
  *              PA5  DOWN
  *              PC4  OK
  *              PC5  BACK
  *
  *          特性：
  *            - 内部上拉 + 按下接地（KEY_ACTIVE_LOW = 1），若板上是外部下拉
  *              且按下接高电平，把 KEY_ACTIVE_LOW 改成 0 即可
  *            - 软件去抖：10ms 采样一次，连续 2 次一致才认账
  *            - 事件式接口：PRESS / RELEASE / LONG_PRESS / REPEAT，
  *              内部 16 深度环形队列，不会漏按键
  *            - 长按 800ms 触发 LONG_PRESS，之后可选自动连发(REPEAT)
  *
  *          用法：
  *              Key_Init();
  *              while (1) {
  *                  KeyEvent_t evt;
  *                  Key_Scan();                       // 必须周期性调用
  *                  while (Key_GetEvent(&evt)) {      // 取出所有事件
  *                      ...
  *                  }
  *              }
  *
  * @note    Key_Scan / Key_GetEvent 只在主循环（任务上下文）里调用，
  *          不要一个放中断一个放主循环，否则队列会有竞争。
  *          需要 BSP_Tick_Init() 已经跑起来（依赖 BSP_Tick_Get）。
  ******************************************************************************
  */

#ifndef __BSP_KEY_H
#define __BSP_KEY_H

#include "stm32f4xx.h"

/*==============================================================================
 * 可配置参数
 *============================================================================*/
/* 1 = 按下接地（用内部上拉）；0 = 按下接高电平（用内部下拉） */
#define KEY_ACTIVE_LOW          1U

#define KEY_SCAN_PERIOD_MS      10U     /* 采样周期(ms)          */
#define KEY_DEBOUNCE_CNT        2U      /* 去抖确认次数          */
#define KEY_LONG_PRESS_MS       800U    /* 长按判定时间(ms)      */
#define KEY_REPEAT_ENABLE       1U      /* 长按后是否自动连发    */
#define KEY_REPEAT_DELAY_MS     400U    /* 触发长按后多久开始连发 */
#define KEY_REPEAT_PERIOD_MS    120U    /* 连发间隔(ms)          */

#define KEY_EVENT_QUEUE_SIZE    16U     /* 事件队列深度          */

/*==============================================================================
 * 类型
 *============================================================================*/
typedef enum
{
    KEY_ID_UP = 0,
    KEY_ID_DOWN,
    KEY_ID_OK,
    KEY_ID_BACK,
    KEY_ID_NUM
} KeyId_t;

typedef enum
{
    KEY_EVENT_NONE = 0,
    KEY_EVENT_PRESS,        /* 按下（已去抖）            */
    KEY_EVENT_RELEASE,      /* 抬起                      */
    KEY_EVENT_LONG_PRESS,   /* 按住超过 KEY_LONG_PRESS_MS */
    KEY_EVENT_REPEAT        /* 长按连发（可关闭）        */
} KeyEventType_t;

typedef struct
{
    KeyId_t         Id;     /* 哪个键 */
    KeyEventType_t  Type;   /* 什么事件 */
} KeyEvent_t;

/*==============================================================================
 * 接口
 *============================================================================*/

/** @brief 初始化 4 个按键引脚（上拉/下拉输入） */
void     Key_Init(void);

/**
  * @brief  扫描按键，产生事件。放在主循环里反复调用即可，
  *         内部按 KEY_SCAN_PERIOD_MS 限速，调快调慢都不会乱。
  */
void     Key_Scan(void);

/**
  * @brief  取出一个事件
  * @param  Event 输出，不能为 NULL
  * @retval 1 = 取到事件，0 = 队列空
  */
uint8_t  Key_GetEvent(KeyEvent_t *Event);

/** @brief 某个键当前是否处于按下状态（已去抖） */
uint8_t  Key_IsPressed(KeyId_t Id);

/** @brief 当前按下的键的位图，bit0=UP ... bit3=BACK */
uint8_t  Key_GetPressedMask(void);

/** @brief 某个键累计按下次数 */
uint16_t Key_GetPressCount(KeyId_t Id);

/** @brief 按键名字符串，调试显示用 */
const char *Key_GetName(KeyId_t Id);

#endif /* __BSP_KEY_H */

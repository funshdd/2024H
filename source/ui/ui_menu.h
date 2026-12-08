/**
  ******************************************************************************
  * @file    ui/ui_menu.h
  * @brief   128x64 OLED 菜单 UI（4 行 + 右侧滚动条）
  *
  *          屏幕布局（8x16 字体，4 行 x 16 列 = 128x64）：
  *
  *              +--------------------------------+--+
  *              | 标题                    值/ >  |##|  <- 第 1 行
  *              +--------------------------------+  |
  *              | 标题                           |# |  <- 第 2 行
  *              +--------------------------------+  |
  *              | ...                            |# |  <- 第 3 行
  *              +--------------------------------+  |
  *              | ...                            |  |  <- 第 4 行
  *              +--------------------------------+--+
  *                                                ^
  *                                    最右 1 列像素 = 滚动条
  *
  *          操作（4 个按键）：
  *              浏览模式
  *                  UP   上一条（到顶循环到最后一条）
  *                  DOWN 下一条（到底循环回第一条）
  *                  OK   菜单条 -> 进入子菜单
  *                       执行条 -> 执行动作
  *                       编辑条 -> 进入编辑模式
  *                  BACK 返回上一级菜单（根菜单时无动作）
  *              编辑模式
  *                  UP / DOWN  改数值（按 Step 步进，超范围夹紧）
  *                  OK         确认保存并退出编辑
  *                  BACK       放弃修改并退出编辑
  *
  *          显示：
  *              - 选中行整行反白（标题和值一起）
  *              - 编辑模式下该行反白/正常交替闪烁（UI_BLINK_MS）
  *              - 编辑时显示的是临时值，未按 OK 前不写回变量
  *              - 编辑条不显示类型：有小数点就是 float，没有就是 int
  *
  * @note    按键事件由 UI_Task() 自己从 Key_GetEvent() 取，应用只需要
  *          在主循环里调 Key_Scan() + UI_Task()。
  ******************************************************************************
  */

#ifndef __UI_MENU_H
#define __UI_MENU_H

#include "stm32f4xx.h"

/*==============================================================================
 * 配置
 *============================================================================*/
#define UI_ROW_NUM          4U      /* 可见行数（4 行 x 16 像素 = 64） */
#define UI_COL_NUM          15U     /* 文字最多用到第 15 列，第 16 列让给滚动条 */
#define UI_SCROLLBAR_X      127U    /* 滚动条所在像素列 */
#define UI_BLINK_MS         400U    /* 编辑模式闪烁周期(ms) */
#define UI_STACK_DEPTH      6U      /* 菜单层数上限 */
/* 高亮条滑动动画的帧数。
 * 位置按 ease-out 曲线（1-(1-t)^2）插值，所以"先快后慢"：
 *   4 帧走 16px -> 位移 7, 5, 3, 1 像素
 *   6 帧走 16px -> 位移 5, 4, 3, 2, 1, 1 像素（更细腻，也稍慢） */
#define UI_ANIM_FRAMES      4U

/* 数据显示条的刷新周期(ms)：只重画含数据项的那几行，很便宜 */
#define UI_DATA_REFRESH_MS  200U

/* 进/退菜单时的水平滑动动画 */
#define UI_SLIDE_DIST       64U     /* 横向滑动距离(像素) */
#define UI_SLIDE_FRAMES     4U      /* 滑动帧数 */

/**
  * @brief  过渡锁时间(ms)
  *         进/出菜单、进入/退出编辑的那一瞬间，忽略随后的按键。
  *         用来吃掉"同一次按键产生两个事件"的情况——比如两个按键脚
  *         在硬件上短在一起（焊锡搭桥）时，按 OK 会同时产生 OK+BACK，
  *         没有这个锁的话表现就是"菜单一进去马上就退出来"。
  */
#define UI_LOCKOUT_MS       200U

/*==============================================================================
 * 类型
 *============================================================================*/
typedef enum
{
    UI_ITEM_MENU = 0,       /* 选项条：进入子菜单 */
    UI_ITEM_ACTION,         /* 执行条：执行动作，执行完立刻重画菜单 */
    UI_ITEM_SCREEN,         /* 全屏画面条：执行后**保留动作画的画面**，任意键才回菜单 */
    UI_ITEM_INT,            /* 编辑条：整数 */
    UI_ITEM_FLOAT,          /* 编辑条：浮点 */
    UI_ITEM_DATA            /* 数据显示条：只显示、不可编辑，会定时刷新 */
} UiItemType_t;

/**
  * @brief  一个菜单条目
  * @note   只需要填和自己类型相关的字段，其余留 0 即可（用指定初始化器）
  */
typedef struct UiItem_s
{
    const char         *Name;           /* 显示的名字 */
    UiItemType_t        Type;

    /* ---- UI_ITEM_MENU ---- */
    const struct UiItem_s *SubItems;    /* 子菜单条目数组 */
    uint8_t             SubCount;       /* 子菜单条目数 */

    /* ---- UI_ITEM_ACTION ---- */
    void              (*Action)(void);  /* 按下 OK 时执行 */

    /* ---- UI_ITEM_INT / UI_ITEM_FLOAT ---- */
    int32_t            *IntValue;       /* 整数变量地址 */
    float              *FloatValue;     /* 浮点变量地址 */
    int32_t             IntMin;
    int32_t             IntMax;
    int32_t             IntStep;
    float               FloatMin;
    float               FloatMax;
    float               FloatStep;      /* 0 表示按 Precision 自动（10^-Precision） */
    uint8_t             Precision;      /* float 小数位 0~4 */

    /* ---- 可选：值改变后的回调（立刻写进硬件用） ---- */
    void              (*Changed)(void);

    /* ---- UI_ITEM_DATA 专用 ---- */
    const char         *Suffix;         /* 数值后面的单位，比如 "g" "dps" "C" */
    void              (*Refresh)(void); /* 显示前先调用一次（读传感器/查状态） */
    void              (*DataText)(char *Buf, uint8_t Size);  /* 完全自定义文字，优先于数值 */
    const uint8_t      *ValidFlag;      /* 指向可用标志，为 0 时显示 "--" 而不是数值 */
} UiItem_t;

/*==============================================================================
 * 接口
 *============================================================================*/

/**
  * @brief  初始化菜单 UI
  * @param  RootItems 根菜单条目数组（必须是 static const，常驻 Flash）
  * @param  RootCount 根菜单条目数
  * @note   会立刻把根菜单画到屏上
  */
void    UI_Init(const UiItem_t *RootItems, uint8_t RootCount);

/** @brief 回到根菜单并退出编辑（不保存） */
void    UI_Reset(void);

/** @brief 强制重画当前菜单 */
void    UI_Draw(void);

/**
  * @brief  UI 服务：取按键事件 + 处理编辑闪烁
  * @note   主循环里在 Key_Scan() 之后调用
  */
void    UI_Task(void);

/** @brief 是否正在编辑 */
uint8_t UI_IsEditing(void);

/** @brief 当前菜单层数（0 = 根菜单） */
uint8_t UI_GetDepth(void);

#endif /* __UI_MENU_H */

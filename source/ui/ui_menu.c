/**
  ******************************************************************************
  * @file    ui/ui_menu.c
  * @brief   128x64 OLED 菜单 UI 实现
  *
  *          绘制方式（支持高亮条滑动动画）：
  *              1. 每行先把背景填黑；
  *              2. 再把"高亮条"（一个 16px 高的白色矩形）填到当前 y 上，
  *                 它可以停在两行中间 —— 这就是动画的中间帧；
  *              3. 最后文字用 XOR 方式画：黑底出白字、白条上出黑字，
  *                 自动反白，不需要为中间帧做特殊处理。
  *          动画只重画"被高亮条扫过的那 1~2 行"，一帧约 10~20ms。
  ******************************************************************************
  */

#include "ui_menu.h"
#include "bsp_oled.h"
#include "bsp_key.h"
#include "bsp_clock.h"

#include <stdio.h>
#include <string.h>

/*------------------------------------------------------------------------------
 * 状态：每个菜单层各存一份"光标位置"和"滚动起点"
 *----------------------------------------------------------------------------*/
static const UiItem_t *s_stack_items[UI_STACK_DEPTH];
static uint8_t         s_stack_count[UI_STACK_DEPTH];
static uint8_t         s_stack_sel[UI_STACK_DEPTH];
static uint8_t         s_stack_top[UI_STACK_DEPTH];
static uint8_t         s_depth;         /* 0 = 根菜单 */

/* 编辑状态 */
static uint8_t  s_editing;              /* 1 = 正在编辑 */
static int32_t  s_edit_int;             /* 编辑中的整数值（临时） */
static float    s_edit_float;           /* 编辑中的浮点值（临时） */
static uint8_t  s_blink_on;             /* 闪烁相位 */
static uint32_t s_blink_ms;             /* 上次翻转时刻 */

/* 过渡锁：进/出菜单、进出编辑的瞬间忽略按键，防止一次按键被处理两次 */
static uint8_t  s_lock;                 /* 1 = 锁生效中 */
static uint32_t s_lock_ms;              /* 上锁时刻 */

/* 全屏画面（UI_ITEM_SCREEN）：1 = 屏上是动作自己画的画面，等按键再回菜单 */
static uint8_t  s_modal;

/* 高亮条（像素坐标，可以停在两行之间 = 动画中间帧） */
static uint8_t  s_bar_y;                /* 条顶端 y */
static uint8_t  s_bar_on;               /* 1 = 显示（编辑闪烁时交替） */
static uint8_t  s_anim_from;            /* 动画起点 y */
static uint8_t  s_anim_target;          /* 动画目标 y */
static uint8_t  s_anim_frame;           /* 已走帧数 0..UI_ANIM_FRAMES */
static uint8_t  s_animating;            /* 1 = 正在滑动 */

/* 进/退菜单的水平滑动（整屏左右移） */
static int8_t   s_slide_dir;            /* +1 = 新菜单从右边进来，-1 = 从左边进来 */
static uint8_t  s_slide_frame;          /* 已走帧数 0..UI_SLIDE_FRAMES */
static uint8_t  s_sliding;              /* 1 = 正在左右滑动 */
static uint32_t s_data_ms;              /* 上次刷新数据显示条的时刻 */

/*==============================================================================
 * 内部工具
 *============================================================================*/

static const UiItem_t *Ui_Items(void)  { return s_stack_items[s_depth]; }
static uint8_t         Ui_Count(void)  { return s_stack_count[s_depth]; }
static uint8_t        *Ui_Sel(void)    { return &s_stack_sel[s_depth]; }
static uint8_t        *Ui_Top(void)    { return &s_stack_top[s_depth]; }

/**
  * @brief  10 的正整数次幂
  */
static float Ui_Pow10(uint8_t N)
{
    float r = 1.0f;

    while (N > 0U)
    {
        r *= 10.0f;
        N--;
    }
    return r;
}

/**
  * @brief  浮点步进值（FloatStep 为 0 时按精度取 10^-Precision）
  */
static float Ui_FloatStep(const UiItem_t *Item)
{
    uint8_t prec = Item->Precision;

    if (prec > 4U)
    {
        prec = 4U;
    }

    if (Item->FloatStep > 0.0f)
    {
        return Item->FloatStep;
    }
    return 1.0f / Ui_Pow10(prec);
}

/**
  * @brief  把条目当前值格式化成字符串
  * @param  UseTemp 1 = 用编辑中的临时值（正在编辑的那一行）
  */
static void Ui_ValueString(const UiItem_t *Item, uint8_t UseTemp, char *Buf, uint8_t Size)
{
    uint8_t prec;

    if (Buf == 0)
    {
        return;
    }
    Buf[0] = '\0';

    if (Item->Type == UI_ITEM_INT)
    {
        int32_t v = (UseTemp != 0U) ? s_edit_int : *Item->IntValue;
        (void)snprintf(Buf, Size, "%ld", (long)v);
    }
    else if (Item->Type == UI_ITEM_FLOAT)
    {
        float v = (UseTemp != 0U) ? s_edit_float : *Item->FloatValue;

        prec = Item->Precision;
        if (prec > 4U)
        {
            prec = 4U;
        }
        (void)snprintf(Buf, Size, "%.*f", (int)prec, (double)v);
    }
}

/**
  * @brief  把"数据显示条"的内容格式化成字符串
  * @note   优先级：DataText 回调 > FloatValue > IntValue，最后追加 Suffix
  */
static void Ui_DataString(const UiItem_t *Item, char *Buf, uint8_t Size)
{
    uint8_t prec;

    if ((Buf == 0) || (Size == 0U))
    {
        return;
    }
    Buf[0] = '\0';

    if (Item->DataText != 0)
    {
        Item->DataText(Buf, Size);
        return;
    }

    if (Item->FloatValue != 0)
    {
        prec = Item->Precision;
        if (prec > 4U)
        {
            prec = 4U;
        }
        (void)snprintf(Buf, Size, "%.*f", (int)prec, (double)(*Item->FloatValue));
    }
    else if (Item->IntValue != 0)
    {
        (void)snprintf(Buf, Size, "%ld", (long)(*Item->IntValue));
    }

    if ((Item->Suffix != 0) && (Buf[0] != '\0'))
    {
        uint8_t len = (uint8_t)strlen(Buf);
        (void)snprintf(&Buf[len], (size_t)(Size - len), "%s", Item->Suffix);
    }
}

/**
  * @brief  左对齐画字符串（截断到 MaxLen 个字符，且不超过 UI_COL_NUM）
  * @note   用 XOR 方式画，落在高亮条上的字自动变反白
  */
static void Ui_Put(uint8_t Line, uint8_t Column, const char *Str, uint8_t MaxLen)
{
    uint8_t i = 0U;

    if (Str == 0)
    {
        return;
    }

    while ((Str[i] != '\0') && (i < MaxLen) &&
           ((uint16_t)(Column + i) <= UI_COL_NUM))
    {
        OLED_ShowCharMode(Line, (uint8_t)(Column + i), Str[i], OLED_GLYPH_XOR);
        i++;
    }
}

/**
  * @brief  右对齐画字符串：最后一个字符落在 ColumnEnd 列
  */
static void Ui_PutRight(uint8_t Line, uint8_t ColumnEnd, const char *Str)
{
    uint16_t len;
    uint16_t start;
    uint16_t i;

    if (Str == 0)
    {
        return;
    }

    len = (uint16_t)strlen(Str);
    if (len == 0U)
    {
        return;
    }
    if (len > ColumnEnd)
    {
        len = ColumnEnd;                /* 太长的值从左边截掉 */
    }

    start = (uint16_t)(ColumnEnd - len + 1U);
    for (i = 0U; i < len; i++)
    {
        OLED_ShowCharMode(Line, (uint8_t)(start + i), Str[i], OLED_GLYPH_XOR);
    }
}

/**
  * @brief  当前选中项对应的"高亮条顶端 y"
  */
static uint8_t Ui_BarTargetY(void)
{
    uint8_t row = (uint8_t)(*Ui_Sel() - *Ui_Top());

    if (row >= UI_ROW_NUM)
    {
        row = (uint8_t)(UI_ROW_NUM - 1U);
    }
    return (uint8_t)(row * 16U);
}

/**
  * @brief  滚轮：让选中项始终落在可见窗口里
  * @retval 1 = 可见窗口发生了滚动
  */
static uint8_t Ui_Follow(void)
{
    uint8_t count = Ui_Count();
    uint8_t *sel  = Ui_Sel();
    uint8_t *top  = Ui_Top();
    uint8_t old_top = *top;

    if (count == 0U)
    {
        *top = 0U;
        return 0U;
    }

    if (*sel < *top)
    {
        *top = *sel;
    }
    else if (*sel >= (uint8_t)(*top + UI_ROW_NUM))
    {
        *top = (uint8_t)(*sel - UI_ROW_NUM + 1U);
    }

    return (*top != old_top) ? 1U : 0U;
}

/*==============================================================================
 * 画一屏
 *============================================================================*/

/**
  * @brief  画右侧滚动条（最右 1 列像素）
  */
static void Ui_DrawScrollbar(void)
{
    uint8_t  total = Ui_Count();
    uint8_t  top   = *Ui_Top();
    uint8_t  h;
    uint8_t  y;
    uint8_t  i;

    /* 先清空整列 */
    for (i = 0U; i < OLED_HEIGHT; i++)
    {
        OLED_DrawPoint(UI_SCROLLBAR_X, i, OLED_BLACK);
    }

    /* 条目比可见行少：不需要滚动条 */
    if (total <= UI_ROW_NUM)
    {
        return;
    }

    /* 拇指长度按比例，最短 3 像素 */
    h = (uint8_t)((UI_ROW_NUM * OLED_HEIGHT) / total);
    if (h < 3U)
    {
        h = 3U;
    }
    if (h > OLED_HEIGHT)
    {
        h = OLED_HEIGHT;
    }

    /* 拇指位置 */
    y = (uint8_t)(((uint32_t)(OLED_HEIGHT - h) * (uint32_t)top) /
                  (uint32_t)(total - UI_ROW_NUM));

    for (i = 0U; i < h; i++)
    {
        OLED_DrawPoint(UI_SCROLLBAR_X, (uint8_t)(y + i), OLED_WHITE);
    }
}

/**
  * @brief  画一行（只写显存）
  * @param  Row     0~3
  * @param  Item    条目，NULL 表示空行
  * @param  UseTemp 1 = 值用编辑中的临时值
  */
static void Ui_DrawRow(uint8_t Row, const UiItem_t *Item, uint8_t UseTemp)
{
    char     value[16];
    uint8_t  line  = (uint8_t)(Row + 1U);
    uint16_t row_y = (uint16_t)Row * 16U;
    uint8_t  vlen  = 0U;
    uint8_t  title_max;

    /* 1. 整行背景填黑 */
    OLED_FillRect(0U, (uint8_t)row_y, (uint8_t)UI_SCROLLBAR_X, 16U, OLED_BLACK);

    /* 2. 高亮条：只填和这一行相交的那一段（动画中可能只盖住半行） */
    if (s_bar_on != 0U)
    {
        uint16_t bar_top = (uint16_t)s_bar_y;
        uint16_t bar_bot = (uint16_t)((uint16_t)s_bar_y + 16U);
        uint16_t y0 = (row_y > bar_top) ? row_y : bar_top;
        uint16_t y1 = ((uint16_t)(row_y + 16U) < bar_bot)
                      ? (uint16_t)(row_y + 16U) : bar_bot;

        if (y0 < y1)
        {
            OLED_FillRect(0U, (uint8_t)y0, (uint8_t)UI_SCROLLBAR_X,
                          (uint8_t)(y1 - y0), OLED_WHITE);
        }
    }

    if (Item == 0)
    {
        return;                         /* 空行：只留背景 */
    }

    /* 3. 右侧内容：菜单条显示 '>'，编辑条显示值，执行条什么都不显示 */
    switch (Item->Type)
    {
        case UI_ITEM_MENU:
            value[0] = '>';
            value[1] = '\0';
            vlen = 1U;
            break;

        case UI_ITEM_INT:
        case UI_ITEM_FLOAT:
            Ui_ValueString(Item, UseTemp, value, (uint8_t)sizeof(value));
            vlen = (uint8_t)strlen(value);
            break;

        case UI_ITEM_DATA:
            if (Item->Refresh != 0)
            {
                Item->Refresh();                /* 先读一次最新值 */
            }
            /* 带 ValidFlag 的条目：数据无效时显示 "--"。
             * 否则 IMU 没通时会显示 0.000g，看着像真实读数，很容易误判。 */
            if ((Item->ValidFlag != 0) && (*Item->ValidFlag == 0U))
            {
                (void)snprintf(value, sizeof(value), "--");
            }
            else
            {
                Ui_DataString(Item, value, (uint8_t)sizeof(value));
            }
            vlen = (uint8_t)strlen(value);
            break;

        case UI_ITEM_ACTION:
        case UI_ITEM_SCREEN:
        default:
            value[0] = '\0';
            vlen = 0U;
            break;
    }

    /* 4. 标题：给右边的值留位置，超长截断 */
    title_max = (vlen > 0U) ? (uint8_t)(UI_COL_NUM - vlen - 1U) : (uint8_t)UI_COL_NUM;
    Ui_Put(line, 1U, Item->Name, title_max);

    /* 5. 值/标记右对齐 */
    if (vlen > 0U)
    {
        Ui_PutRight(line, UI_COL_NUM, value);
    }
}

/**
  * @brief  把第 r0~r1 行画进显存（不刷新屏）
  */
static void Ui_RenderRows(uint8_t r0, uint8_t r1)
{
    const UiItem_t *items = Ui_Items();
    uint8_t count = Ui_Count();
    uint8_t sel   = *Ui_Sel();
    uint8_t top   = *Ui_Top();
    uint8_t row;
    uint8_t idx;

    if (r1 >= UI_ROW_NUM)
    {
        r1 = (uint8_t)(UI_ROW_NUM - 1U);
    }

    for (row = r0; row <= r1; row++)
    {
        idx = (uint8_t)(top + row);

        if (idx < count)
        {
            Ui_DrawRow(row, &items[idx],
                       ((s_editing != 0U) && (idx == sel)) ? 1U : 0U);
        }
        else
        {
            Ui_DrawRow(row, 0, 0U);
        }
    }
}

/**
  * @brief  画当前菜单（整屏重画 + 整屏刷新）
  * @note   会立刻把高亮条对齐到当前选中行（取消动画）
  */
void UI_Draw(void)
{
    s_animating = 0U;
    s_bar_y     = Ui_BarTargetY();

    Ui_RenderRows(0U, (uint8_t)(UI_ROW_NUM - 1U));
    Ui_DrawScrollbar();
    OLED_Refresh();
}

/*==============================================================================
 * 高亮条滑动动画
 *============================================================================*/

/**
  * @brief  ease-out 插值：起步快、接近目标时慢下来
  * @param  From 起点 y   To 目标 y   Frame 已走帧数 0..UI_ANIM_FRAMES
  * @note   曲线 pos = From + (To-From) * (1-(1-t)^2)，t = Frame/UI_ANIM_FRAMES。
  *         16px / 4 帧 时位移是 7、5、3、1 像素（越走越慢）。
  */
static uint8_t Ui_EaseOut(uint8_t From, uint8_t To, uint8_t Frame, uint8_t Frames)
{
    uint32_t t;
    uint32_t inv;
    uint32_t e;             /* 归一化进度 0..256 */
    int32_t  d;

    if ((Frames == 0U) || (Frame >= Frames))
    {
        return To;
    }

    t   = ((uint32_t)Frame * 256U) / Frames;            /* 0..256 */
    inv = 256U - t;
    e   = 256U - ((inv * inv) / 256U);                  /* 1-(1-t)^2 */

    d = (int32_t)To - (int32_t)From;

    return (uint8_t)((int32_t)From + (d * (int32_t)e) / 256);
}

/**
  * @brief  只重画"含数据显示条"的那几行并局部刷新
  * @note   一帧只刷 2 页/行（≈5.8ms），200ms 一次，几乎不占带宽
  */
static void Ui_RefreshDataRows(void)
{
    const UiItem_t *items = Ui_Items();
    uint8_t count = Ui_Count();
    uint8_t top   = *Ui_Top();
    uint8_t row;
    uint8_t idx;
    uint8_t first = 0xFFU;
    uint8_t last  = 0U;

    for (row = 0U; row < UI_ROW_NUM; row++)
    {
        idx = (uint8_t)(top + row);
        if (idx >= count)
        {
            continue;
        }
        if (items[idx].Type != UI_ITEM_DATA)
        {
            continue;
        }

        Ui_DrawRow(row, &items[idx], 0U);

        if (first == 0xFFU)
        {
            first = row;
        }
        last = row;
    }

    if (first != 0xFFU)
    {
        OLED_RefreshLines((uint8_t)(first + 1U), (uint8_t)(last + 1U));
    }
}

/**
  * @brief  开始菜单左右滑动
  * @param  Dir +1 = 进入下一级（新菜单从右边滑进来）
  *              -1 = 退回上一级（新菜单从左边滑进来）
  */
static void Ui_StartSlide(int8_t Dir)
{
    s_slide_dir   = Dir;
    s_slide_frame = 0U;
    s_sliding     = 1U;
    s_animating   = 0U;                 /* 左右滑动时不做竖向动画 */
    s_bar_on      = 1U;
    s_bar_y       = 0U;                 /* 由 Ui_SlideStep 每帧对齐 */
}

/**
  * @brief  左右滑动推进一步
  * @note   每帧：把新菜单画进显存 -> 整体水平平移 -> 整屏刷新。
  *         平移是纯内存位运算，所以一帧的开销就是一次整屏刷新（≈23ms）。
  */
static void Ui_SlideStep(void)
{
    uint8_t off;

    if (s_sliding == 0U)
    {
        return;
    }

    s_slide_frame++;

    if (s_slide_frame >= UI_SLIDE_FRAMES)
    {
        off       = 0U;
        s_sliding = 0U;
    }
    else
    {
        /* ease-out：第一帧移动最多，最后一帧轻轻贴上去 */
        off = (uint8_t)(UI_SLIDE_DIST -
                        Ui_EaseOut(0U, (uint8_t)UI_SLIDE_DIST,
                                    s_slide_frame, (uint8_t)UI_SLIDE_FRAMES));
    }

    /* 按当前菜单层把内容画到显存（高亮条直接对齐，不带竖向动画） */
    s_bar_y = Ui_BarTargetY();
    Ui_RenderRows(0U, (uint8_t)(UI_ROW_NUM - 1U));
    Ui_DrawScrollbar();

    if (off != 0U)
    {
        OLED_ShiftX((s_slide_dir > 0) ? (int16_t)off : (int16_t)(-(int16_t)off));
    }

    OLED_Refresh();
}

/**
  * @brief  开始向当前选中行滑动
  */
static void Ui_StartAnim(void)
{
    s_anim_target = Ui_BarTargetY();

    if (s_anim_target == s_bar_y)
    {
        s_animating = 0U;
        /* 已经在位：只要刷新一下画面（可能是被别的东西盖过） */
        Ui_RenderRows(0U, (uint8_t)(UI_ROW_NUM - 1U));
        OLED_Refresh();
        return;
    }

    s_anim_from  = s_bar_y;
    s_anim_frame = 0U;
    s_animating  = 1U;
}

/**
  * @brief  动画推进一步（ease-out：前一帧走得多，后一帧走得少）
  * @note   只重画被高亮条扫过的那 1~2 行并局部刷新，一帧约 6~12ms
  */
static void Ui_AnimStep(void)
{
    uint8_t old_y = s_bar_y;
    uint8_t new_y;
    uint8_t r0;
    uint8_t r1;

    if (s_animating == 0U)
    {
        return;
    }

    s_anim_frame++;
    if (s_anim_frame >= UI_ANIM_FRAMES)
    {
        new_y       = s_anim_target;
        s_animating = 0U;
    }
    else
    {
        new_y = Ui_EaseOut(s_anim_from, s_anim_target, s_anim_frame, (uint8_t)UI_ANIM_FRAMES);
    }

    if (new_y == old_y)
    {
        return;                         /* 这一帧没动，省一次刷屏 */
    }
    s_bar_y = new_y;

    /* 旧位置和新位置覆盖到的行都要重画 */
    r0 = (uint8_t)(((old_y < s_bar_y) ? old_y : s_bar_y) / 16U);
    r1 = (uint8_t)((((old_y > s_bar_y) ? old_y : s_bar_y) + 15U) / 16U);
    if (r1 >= UI_ROW_NUM)
    {
        r1 = (uint8_t)(UI_ROW_NUM - 1U);
    }

    Ui_RenderRows(r0, r1);
    OLED_RefreshLines((uint8_t)(r0 + 1U), (uint8_t)(r1 + 1U));
}

/*==============================================================================
 * 编辑
 *============================================================================*/

/**
  * @brief  进入编辑模式（拷贝当前值到临时变量）
  */
static void Ui_EditBegin(const UiItem_t *Item)
{
    s_editing  = 1U;
    s_blink_on = 1U;
    s_bar_on   = 1U;                    /* 先从"亮"开始 */
    s_blink_ms = BSP_Tick_Get();

    if (Item->Type == UI_ITEM_INT)
    {
        s_edit_int = *Item->IntValue;
    }
    else
    {
        s_edit_float = *Item->FloatValue;
    }
}

/**
  * @brief  编辑时改数值
  * @param  Dir +1 / -1
  */
static void Ui_EditStep(int8_t Dir)
{
    const UiItem_t *item = &Ui_Items()[*Ui_Sel()];

    if (item->Type == UI_ITEM_INT)
    {
        int32_t v    = s_edit_int;
        int32_t step = (item->IntStep > 0) ? item->IntStep : 1;

        v = (Dir > 0) ? (v + step) : (v - step);

        if (v < item->IntMin) { v = item->IntMin; }
        if (v > item->IntMax) { v = item->IntMax; }

        s_edit_int = v;
    }
    else
    {
        float v    = s_edit_float;
        float step = Ui_FloatStep(item);

        v = (Dir > 0) ? (v + step) : (v - step);

        if (v < item->FloatMin) { v = item->FloatMin; }
        if (v > item->FloatMax) { v = item->FloatMax; }

        s_edit_float = v;
    }
}

/**
  * @brief  确认：写回变量
  */
static void Ui_EditCommit(void)
{
    const UiItem_t *item = &Ui_Items()[*Ui_Sel()];

    if (item->Type == UI_ITEM_INT)
    {
        *item->IntValue = s_edit_int;
    }
    else
    {
        *item->FloatValue = s_edit_float;
    }

    s_editing = 0U;
    s_bar_on  = 1U;

    if (item->Changed != 0)
    {
        item->Changed();
    }
}

/**
  * @brief  取消：直接退出，不写回
  */
static void Ui_EditCancel(void)
{
    s_editing = 0U;
    s_bar_on  = 1U;
}

/*==============================================================================
 * 过渡锁
 *============================================================================*/

static void Ui_Lock(void)
{
    s_lock    = 1U;
    s_lock_ms = BSP_Tick_Get();
}

static uint8_t Ui_Locked(void)
{
    if ((UI_LOCKOUT_MS == 0U) || (s_lock == 0U))
    {
        return 0U;
    }
    if ((uint32_t)(BSP_Tick_Get() - s_lock_ms) >= UI_LOCKOUT_MS)
    {
        s_lock = 0U;
        return 0U;
    }
    return 1U;
}

/*==============================================================================
 * 导航
 *============================================================================*/

/**
  * @brief  进入子菜单
  */
static void Ui_Push(const UiItem_t *Item)
{
    if ((s_depth + 1U) >= UI_STACK_DEPTH)
    {
        return;                         /* 层数用光，忽略 */
    }
    if ((Item->SubItems == 0) || (Item->SubCount == 0U))
    {
        return;
    }

    s_depth++;
    s_stack_items[s_depth] = Item->SubItems;
    s_stack_count[s_depth] = Item->SubCount;
    s_stack_sel[s_depth]   = 0U;
    s_stack_top[s_depth]   = 0U;
}

/**
  * @brief  返回上一级
  */
static void Ui_Pop(void)
{
    if (s_depth == 0U)
    {
        return;
    }
    s_depth--;
}

/**
  * @brief  处理一次按键
  */
static void Ui_HandleKey(KeyId_t Id)
{
    uint8_t count = Ui_Count();
    uint8_t *sel;
    uint8_t scrolled;
    uint8_t depth_before;
    const UiItem_t *item;

    if (count == 0U)
    {
        return;
    }

    /* 过渡瞬间（刚进菜单/刚跳出编辑）：忽略紧跟的 OK / BACK。
     * UP/DOWN 不受影响，进出菜单后立刻上下移动仍然有效。 */
    if ((Id != KEY_ID_UP) && (Id != KEY_ID_DOWN) && (Ui_Locked() != 0U))
    {
        return;
    }

    sel  = Ui_Sel();
    item = &Ui_Items()[*sel];

    /* ---------------- 编辑模式 ---------------- */
    if (s_editing != 0U)
    {
        switch (Id)
        {
            case KEY_ID_UP:   Ui_EditStep(+1);   break;
            case KEY_ID_DOWN: Ui_EditStep(-1);   break;
            case KEY_ID_OK:   Ui_Lock(); Ui_EditCommit(); break;
            case KEY_ID_BACK: Ui_Lock(); Ui_EditCancel(); break;
            default:                             break;
        }
        UI_Draw();
        return;
    }

    /* ---------------- 浏览模式 ---------------- */
    switch (Id)
    {
        case KEY_ID_UP:
            if (*sel > 0U)
            {
                (*sel)--;
            }
            else
            {
                *sel = (uint8_t)(count - 1U);   /* 到顶循环到最后一条 */
            }
            break;

        case KEY_ID_DOWN:
            if ((uint8_t)(*sel + 1U) < count)
            {
                (*sel)++;
            }
            else
            {
                *sel = 0U;                      /* 到底循环回第一条 */
            }
            break;

        case KEY_ID_OK:
            Ui_Lock();                          /* 过渡锁：吃掉紧跟的重复事件 */
            depth_before = s_depth;

            if (item->Type == UI_ITEM_MENU)
            {
                Ui_Push(item);
            }
            else if (item->Type == UI_ITEM_ACTION)
            {
                if (item->Action != 0)
                {
                    item->Action();             /* 执行动作 */
                }
            }
            else if (item->Type == UI_ITEM_SCREEN)
            {
                /* 全屏画面：动作自己画满屏，之后**不要重画菜单**，
                 * 否则画面立刻被覆盖（"一进去就退出来"就是这个原因）。 */
                if (item->Action != 0)
                {
                    item->Action();
                }
                s_modal = 1U;
                return;
            }
            else if (item->Type == UI_ITEM_DATA)
            {
                /* 只读：按 OK 无效，只刷新一下显示 */
            }
            else
            {
                Ui_EditBegin(item);
            }

            /* 进了子菜单：用"从右边滑进来"的动画代替直接重画 */
            if (s_depth != depth_before)
            {
                Ui_StartSlide(+1);
                return;
            }

            UI_Draw();
            return;

        case KEY_ID_BACK:
            Ui_Lock();
            depth_before = s_depth;
            Ui_Pop();

            if (s_depth != depth_before)
            {
                Ui_StartSlide(-1);              /* 退回上一级：从左边滑进来 */
            }
            return;                             /* 已经在根菜单则不重画 */

        default:
            break;
    }

    /* UP/DOWN：列表滚动了就整屏重画；没滚动就只让高亮条滑过去 */
    scrolled = Ui_Follow();

    if (scrolled != 0U)
    {
        UI_Draw();
    }
    else
    {
        Ui_StartAnim();
        if (s_animating == 0U)
        {
            UI_Draw();                      /* 条本来就在位，只需刷新画面 */
        }
    }
}

/*==============================================================================
 * 对外接口
 *============================================================================*/

/**
  * @brief  初始化菜单 UI
  */
void UI_Init(const UiItem_t *RootItems, uint8_t RootCount)
{
    uint8_t i;

    for (i = 0U; i < UI_STACK_DEPTH; i++)
    {
        s_stack_items[i] = 0;
        s_stack_count[i] = 0U;
        s_stack_sel[i]   = 0U;
        s_stack_top[i]   = 0U;
    }

    s_depth       = 0U;
    s_editing     = 0U;
    s_blink_on    = 0U;
    s_blink_ms    = BSP_Tick_Get();
    s_modal       = 0U;
    s_lock        = 0U;
    s_bar_y       = 0U;
    s_bar_on      = 1U;
    s_animating   = 0U;
    s_anim_from   = 0U;
    s_anim_target = 0U;
    s_anim_frame  = 0U;
    s_sliding     = 0U;
    s_data_ms     = BSP_Tick_Get();
    s_slide_dir   = 0;
    s_slide_frame = 0U;

    s_stack_items[0] = RootItems;
    s_stack_count[0] = RootCount;

    UI_Draw();
}

/**
  * @brief  回到根菜单并退出编辑
  */
void UI_Reset(void)
{
    s_editing      = 0U;
    s_modal        = 0U;
    s_bar_on       = 1U;
    s_depth        = 0U;
    s_stack_sel[0] = 0U;
    s_stack_top[0] = 0U;

    UI_Draw();
}

/**
  * @brief  UI 服务
  */
void UI_Task(void)
{
    KeyEvent_t event;

    /* 0. 全屏画面模式：屏上是动作自己画的画面，任意键回菜单。
     *    这次按键只用来"退出画面"，不再当作菜单操作。 */
    if (s_modal != 0U)
    {
        if (Key_GetEvent(&event) != 0U)
        {
            if (event.Type == KEY_EVENT_PRESS)
            {
                s_modal = 0U;
                Ui_Lock();              /* 吃掉同一次按键的后续事件 */
                UI_Draw();
            }
        }
        return;
    }

    /* 1. 进/退菜单的左右滑动：一帧一次整屏刷新，期间不处理按键 */
    if (s_sliding != 0U)
    {
        Ui_SlideStep();
        return;
    }

    /* 2. 高亮条滑动动画：每进一次任务走一步（重画 1~2 行，约 10~20ms） */
    if (s_animating != 0U)
    {
        Ui_AnimStep();
    }

    /* 2.5 数据显示条定时刷新（编辑时不刷，避免和闪烁抢屏） */
    if (s_editing == 0U)
    {
        if ((uint32_t)(BSP_Tick_Get() - s_data_ms) >= UI_DATA_REFRESH_MS)
        {
            s_data_ms = BSP_Tick_Get();
            Ui_RefreshDataRows();
        }
    }

    /* 3. 编辑模式下闪烁：高亮条亮/灭交替 */
    if (s_editing != 0U)
    {
        if ((uint32_t)(BSP_Tick_Get() - s_blink_ms) >= UI_BLINK_MS)
        {
            s_blink_ms  = BSP_Tick_Get();
            s_blink_on ^= 1U;
            s_bar_on    = s_blink_on;
            UI_Draw();
        }
    }

    /* 4. 取按键事件（PRESS 和长按连发都算一次操作） */
    while (Key_GetEvent(&event) != 0U)
    {
        if ((event.Type == KEY_EVENT_PRESS) || (event.Type == KEY_EVENT_REPEAT))
        {
            Ui_HandleKey(event.Id);
        }
    }
}

/**
  * @brief  是否正在编辑
  */
uint8_t UI_IsEditing(void)
{
    return s_editing;
}

/**
  * @brief  当前菜单层数
  */
uint8_t UI_GetDepth(void)
{
    return s_depth;
}

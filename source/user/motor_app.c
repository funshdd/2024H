/**
  ******************************************************************************
  * @file    user/motor_app.c
  * @brief   电机应用层实现：模式管理 + 两个闭环 + 堵转保护
  *
  *          1kHz 中断里每拍做的事情（顺序不能反）：
  *              1) Motor_Poll1ms()   采样编码器，更新计数和速度
  *              2) 同步菜单增益       只用几个 float，很便宜，但"改完立刻生效"
  *              3) 按模式跑 PID        速度环 1kHz；位置环 200Hz（5ms 一次）
  *              4) 输出占空比
  *              5) 堵转检测            100ms 一个窗口，连续 2 个窗口不动就停机
  ******************************************************************************
  */

#include "motor_app.h"
#include "bsp_motor.h"
#include "pid.h"

/*==============================================================================
 * 菜单可改参数（默认值按 13 线编码器 + 1:30 减速箱估算，实机再微调）
 *============================================================================*/
int32_t MotApp_CfgM1Pwm = 0;        /* 开环占空比(%)：先拿它验证接线和转向 */
int32_t MotApp_CfgM2Pwm = 0;        /* M2 的开环占空比(%)：验证 M2 方向同样必要 */
int32_t MotApp_CfgM1Vel = 1200;     /* 实验一：M1 目标速度(counts/s)，约 0.77 转/秒 */
int32_t MotApp_CfgM2Vel = 1200;     /* 实验一：M2 目标速度(counts/s) */
int32_t MotApp_CfgMirror = 0;       /* 跟随取反：0 = 同向计数, 1 = 镜像（M2 目标 = -M1 计数） */

float   MotApp_CfgSpKp  = 0.70f;    /* 速度环：误差 1000counts/s -> 70% 占空比 */
float   MotApp_CfgSpKi  = 0.020f;   /* 速度环积分：消除负载下的稳态误差 */
float   MotApp_CfgSpKd  = 0.0f;     /* 速度环微分：一般不用，噪声大 */
int32_t MotApp_CfgSpTau = (int32_t)MOT_SPEED_TAU_MS;  /* 测速低通(ms)：抖就调大 */

float   MotApp_CfgPoKp  = 25.0f;    /* 位置环：误差 10 个计数 -> 250 counts/s */
float   MotApp_CfgPoKi  = 0.80f;    /* 位置环积分：消掉摩擦/齿隙的静差 */
float   MotApp_CfgPoKd  = 0.0f;     /* 位置环微分：位置环已经有了速度内环，一般不用 */

float   MotApp_CfgFF    = 1.0f;     /* 前馈：M1 转多快，就先把这个速度喂给 M2 */

/*==============================================================================
 * 内部状态
 *============================================================================*/
static MotApp_Status_t s_st;

static PidInc_t s_sp1;              /* M1 速度环（增量式） */
static PidInc_t s_sp2;              /* M2 速度环（增量式） */
static PidPos_t s_pos;              /* M2 位置环（位置式） */

static int32_t  s_offset;           /* M2 目标位置 - M1 计数（对齐偏移） */
static uint8_t  s_div;              /* 位置环分频计数（5ms 一次） */
static float    s_vel_cmd;          /* 位置环 -> 速度环 的指令 */

static uint32_t s_wd_div;           /* 堵转检测分频（100ms 一个窗口） */
static uint8_t  s_wd_cnt;           /* 连续"不动"的窗口数 */
static int32_t  s_wd_ref1;          /* 窗口开始时的计数 */
static int32_t  s_wd_ref2;
static uint8_t  s_ready;            /* 1 = MotApp_Init 已完成，中断可以干活 */
static uint8_t  s_hold;             /* 1 = 这一拍不驱动 M2（到位/指令太小） */
static uint16_t s_err_cnt;          /* 连续"误差大得离谱"的毫秒数（跑飞保护） */
static uint16_t s_dir_cnt;          /* 连续"要它正转却在倒转"的毫秒数（方向保护） */


/*==============================================================================
 * 内部函数
 *============================================================================*/

/** @brief 限幅 */
static float MotApp_ClampF(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

/**
  * @brief  "M1 位置"在跟随里的参考量
  * @note   Mirror = 0：直接用 M1 计数（两个轮子像差速车那样"同向前进"）
  *         Mirror = 1：取反（两个电机机械上**镜像安装**，但希望两个标志
  *                     **视觉上同向**转，比如皮带/齿轮传动那种）
  *         它只决定"目标从哪来"，不改变任何一路自己的 PWM<->计数符号。
  */
static int32_t MotApp_Base(int32_t Cnt1)
{
    return (MotApp_CfgMirror != 0) ? (-Cnt1) : Cnt1;
}

/** @brief 把所有控制器打回初始状态，并记住"窗口起点" */
static void MotApp_ResetLoops(void)
{
    PidInc_Reset(&s_sp1);
    PidInc_SetOut(&s_sp1, 0.0f);
    PidInc_Reset(&s_sp2);
    PidInc_SetOut(&s_sp2, 0.0f);
    PidPos_Reset(&s_pos);

    s_div        = (uint8_t)MOT_APP_OUTER_DIV;    /* 下一拍立刻算一次位置环 */
    s_vel_cmd    = 0.0f;
    s_wd_div     = 0U;
    s_wd_cnt     = 0U;
    s_err_cnt    = 0U;
    s_dir_cnt    = 0U;
    s_hold       = 0U;
    s_wd_ref1    = Motor_GetCount(MOTOR_A);
    s_wd_ref2    = Motor_GetCount(MOTOR_B);
}

/**
  * @brief  故障停机：两路滑行 + 置故障码（菜单 Status 显示 STALL / LOST）
  * @param  Code MOT_APP_FAULT_STALL / MOT_APP_FAULT_LOST
  */
static void MotApp_Fault(uint8_t Code)
{
    s_st.mode  = MOT_APP_OFF;
    s_st.fault = Code;
    s_st.err2  = 0;
    s_st.tgt2  = 0;
    s_st.vel_cmd = 0.0f;

    PidInc_Reset(&s_sp1);
    PidInc_Reset(&s_sp2);
    PidPos_Reset(&s_pos);

    Motor_Coast(MOTOR_A);
    Motor_Coast(MOTOR_B);

    s_vel_cmd = 0.0f;
    s_wd_cnt  = 0U;
    s_err_cnt = 0U;
    s_dir_cnt = 0U;
}

/*==============================================================================
 * 初始化
 *============================================================================*/

/**
  * @brief  初始化：硬件 + PID
  * @note   控制节拍不在这里启动：SysTick（1ms）在 BSP_Tick_Init() 里就已经在跑了，
  *         它在中断里直接调 MotApp_ControlIsr()。这里只要把 s_ready 置 1，
  *         中断那边才会开始动作（之前进来会立刻返回，见文件头）。
  */
void MotApp_Init(void)
{
    s_ready    = 0U;
    s_st.mode  = MOT_APP_OFF;
    s_st.fault = MOT_APP_FAULT_NONE;
    s_st.cnt1  = 0;
    s_st.cnt2  = 0;
    s_st.spd1  = 0.0f;
    s_st.spd2  = 0.0f;
    s_st.tgt2  = 0;
    s_st.err2  = 0;
    s_st.vel_cmd = 0.0f;
    s_st.pwm1  = 0;
    s_st.pwm2  = 0;
    s_st.isr_cnt = 0U;

    Motor_Init();

    /* 速度环：输出 PWM‰，误差 counts/s */
    PidInc_Init(&s_sp1, MotApp_CfgSpKp, MotApp_CfgSpKi, MotApp_CfgSpKd,
                -(float)MOTOR_PWM_MAX, (float)MOTOR_PWM_MAX);
    PidInc_SetDeltaMax(&s_sp1, MOT_APP_SLEW_PER_MS);

    PidInc_Init(&s_sp2, MotApp_CfgSpKp, MotApp_CfgSpKi, MotApp_CfgSpKd,
                -(float)MOTOR_PWM_MAX, (float)MOTOR_PWM_MAX);
    PidInc_SetDeltaMax(&s_sp2, MOT_APP_SLEW_PER_MS);

    /* 位置环：输出速度指令 counts/s，误差 counts */
    PidPos_Init(&s_pos, MotApp_CfgPoKp, MotApp_CfgPoKi, MotApp_CfgPoKd,
                -(float)MOT_APP_VEL_MAX, (float)MOT_APP_VEL_MAX);
    PidPos_SetIntLimit(&s_pos, -MOT_APP_POS_INT_MAX, MOT_APP_POS_INT_MAX);

    s_offset = 0;
    MotApp_ResetLoops();

    Motor_Coast(MOTOR_A);
    Motor_Coast(MOTOR_B);

    s_ready = 1U;           /* 从这里开始，SysTick 里的控制循环才真正干活 */
}

/*==============================================================================
 * 模式切换
 *============================================================================*/

/**
  * @brief  停止：两路滑行（M1 可以被手转）
  */
void MotApp_Stop(void)
{
    s_st.mode  = MOT_APP_OFF;
    s_st.fault = MOT_APP_FAULT_NONE;
    s_st.err2  = 0;
    s_st.tgt2  = 0;
    s_st.vel_cmd = 0.0f;

    MotApp_ResetLoops();

    Motor_Coast(MOTOR_A);
    Motor_Coast(MOTOR_B);
}

/**
  * @brief  实验一：两路各自的速度环（增量式 PID）
  */
void MotApp_StartSpeed(void)
{
    s_st.fault = MOT_APP_FAULT_NONE;
    MotApp_ResetLoops();
    s_st.mode = MOT_APP_SPEED;
}

/**
  * @brief  M2 跟随 M1（进入时自动对齐，不会一按就冲）
  */
void MotApp_StartFollow(void)
{
    s_st.fault = MOT_APP_FAULT_NONE;

    /* 以现在这一刻为基准：M2 的目标就是 M1 现在的位置 */
    s_offset = Motor_GetCount(MOTOR_B) - MotApp_Base(Motor_GetCount(MOTOR_A));

    MotApp_ResetLoops();
    Motor_Coast(MOTOR_A);           /* M1 必须松开，手才转得动 */
    s_st.mode = MOT_APP_FOLLOW;
}

/**
  * @brief  重新对齐：把"现在"定义为同一个点
  */
void MotApp_Align(void)
{
    s_offset = Motor_GetCount(MOTOR_B) - MotApp_Base(Motor_GetCount(MOTOR_A));

    PidPos_Reset(&s_pos);
    PidInc_Reset(&s_sp2);
    PidInc_SetOut(&s_sp2, 0.0f);
    s_vel_cmd = 0.0f;
    s_div     = (uint8_t)MOT_APP_OUTER_DIV;

    s_st.err2 = 0;
    s_st.tgt2 = Motor_GetCount(MOTOR_A) + s_offset;
}

/**
  * @brief  计数清零 + PID 清空
  */
void MotApp_Zero(void)
{
    Motor_ZeroCount(MOTOR_A);
    Motor_ZeroCount(MOTOR_B);

    s_offset = 0;
    MotApp_ResetLoops();

    s_st.cnt1 = 0;
    s_st.cnt2 = 0;
    s_st.spd1 = 0.0f;
    s_st.spd2 = 0.0f;
    s_st.err2 = 0;
    s_st.tgt2 = 0;
    s_st.vel_cmd = 0.0f;
}

/*==============================================================================
 * 1kHz 控制中断
 *============================================================================*/

/**
  * @brief  方向判据："要它往这边转，它却持续往反方向转，而且还一直在给这边的力"
  * @param  Target 目标速度(counts/s)
  * @param  Vel    实测速度(counts/s)
  * @param  Pwm    当前占空比(‰)
  * @retval 1 = 方向反了
  * @note   用**目标**而不是输出符号来判断，避免"超速回刹"被误判：
  *         目标 1200 而实际 1500 时输出是负的，但 v > 0，不会报。
  */
static uint8_t MotApp_DirBad(float Target, float Vel, int16_t Pwm)
{
    if ((Target > MOT_APP_DIR_VEL) && (Vel < -MOT_APP_DIR_VEL) &&
        (Pwm > MOT_APP_DIR_PWM))
    {
        return 1U;
    }
    if ((Target < -MOT_APP_DIR_VEL) && (Vel > MOT_APP_DIR_VEL) &&
        (Pwm < -MOT_APP_DIR_PWM))
    {
        return 1U;
    }
    return 0U;
}

/**
  * @brief  堵转检测（每 100ms 一个窗口）
  * @note   判据："占空比 > 30%" 且 "100ms 内计数几乎没动"。
  *         连续 2 个窗口才动手，避免刚好在换向/卡齿的瞬间误判。
  */
static void MotApp_StallWatch(uint8_t Mode, int32_t Cnt1, int32_t Cnt2)
{
    int32_t moved1;
    int32_t moved2;
    int16_t pw1;
    int16_t pw2;
    uint8_t bad = 0U;

    /* s_wd_div 数的是 1ms 节拍，所以窗口长度就是 MOT_APP_STALL_MS */
    if (++s_wd_div < (uint8_t)MOT_APP_STALL_MS)
    {
        return;
    }
    s_wd_div = 0U;

    moved1 = Cnt1 - s_wd_ref1;
    moved2 = Cnt2 - s_wd_ref2;
    s_wd_ref1 = Cnt1;
    s_wd_ref2 = Cnt2;

    pw1 = Motor_GetPwm(MOTOR_A);
    pw2 = Motor_GetPwm(MOTOR_B);

    if ((Mode == MOT_APP_SPEED) &&
        ((pw1 > MOT_APP_STALL_PWM) || (pw1 < -MOT_APP_STALL_PWM)) &&
        (moved1 <= 2) && (moved1 >= -2))
    {
        bad = 1U;                   /* M1 给了不小占空比却不转 */
    }

    if (((Mode == MOT_APP_SPEED) || (Mode == MOT_APP_FOLLOW)) &&
        ((pw2 > MOT_APP_STALL_PWM) || (pw2 < -MOT_APP_STALL_PWM)) &&
        (moved2 <= 2) && (moved2 >= -2))
    {
        bad = 1U;                   /* M2 使劲了却不转 */
    }

    if (bad == 0U)
    {
        s_wd_cnt = 0U;
        return;
    }

    if (s_wd_cnt < 0xFFU)
    {
        s_wd_cnt++;
    }

    if (s_wd_cnt >= 2U)
    {
        MotApp_Fault(MOT_APP_FAULT_STALL);
    }
}

/**
  * @brief  1kHz 控制中断
  */
void MotApp_ControlIsr(void)
{
    MotApp_Status_t *st = &s_st;
    uint8_t mode;
    int32_t cnt1;
    int32_t cnt2;
    float v1;
    float v2;
    float u;

    /* SysTick 从 main 一开始就在跑，但那时 Motor_Init / PID 还没初始化完，
     * 所以先看 s_ready；没准备好就直接返回（不是错误，是正常启动过程）。 */
    if (s_ready == 0U)
    {
        return;
    }

    /* ---- 1. 采样：位置精确、速度已低通 ---- */
    s_st.isr_cnt++;                 /* 诊断用：菜单里 Loop 行会跟着涨 */
    Motor_Poll1ms();

    cnt1 = Motor_GetCount(MOTOR_A);
    cnt2 = Motor_GetCount(MOTOR_B);
    v1   = Motor_GetSpeed(MOTOR_A);
    v2   = Motor_GetSpeed(MOTOR_B);

    mode = st->mode;

    /* ---- 2. 增益同步：菜单里改完下一拍就生效 ---- */
    PidInc_SetGains(&s_sp1, MotApp_CfgSpKp, MotApp_CfgSpKi, MotApp_CfgSpKd);
    PidInc_SetGains(&s_sp2, MotApp_CfgSpKp, MotApp_CfgSpKi, MotApp_CfgSpKd);
    PidPos_SetGains(&s_pos, MotApp_CfgPoKp, MotApp_CfgPoKi, MotApp_CfgPoKd);

    /* 测速低通也跟着菜单走：抖就调大，反应慢就调小 */
    Motor_SetSpeedTau((float)MotApp_CfgSpTau);

    /* ---- 3. 按模式跑控制 ---- */
    if (mode == MOT_APP_SPEED)
    {
        /* 实验一：两路各跑各的增量式速度环（误差 = 目标速度 - 实际速度）。
         * 设成 0（严格说 |目标| < VMIN）的那一路就**彻底松掉**：
         * 增量式 PID 会保持上一次的占空比，不主动清零的话它会一直推着
         * 电机慢慢爬（这正是"设 0 还动"和"到位后抖"的原因）。 */
        if ((MotApp_CfgM1Vel > -(int32_t)MOT_APP_VMIN_I) &&
            (MotApp_CfgM1Vel <  (int32_t)MOT_APP_VMIN_I))
        {
            PidInc_Reset(&s_sp1);
            Motor_SetPwm(MOTOR_A, 0);
        }
        else
        {
            u = PidInc_Update(&s_sp1, (float)MotApp_CfgM1Vel - v1);
            Motor_SetPwm(MOTOR_A, (int16_t)u);
        }

        if ((MotApp_CfgM2Vel > -(int32_t)MOT_APP_VMIN_I) &&
            (MotApp_CfgM2Vel <  (int32_t)MOT_APP_VMIN_I))
        {
            PidInc_Reset(&s_sp2);
            Motor_SetPwm(MOTOR_B, 0);
        }
        else
        {
            u = PidInc_Update(&s_sp2, (float)MotApp_CfgM2Vel - v2);
            Motor_SetPwm(MOTOR_B, (int16_t)u);
        }

        st->err2    = 0;
        st->tgt2    = 0;
        st->vel_cmd = 0.0f;
        s_vel_cmd   = 0.0f;
        s_hold      = 1U;
    }
    else if (mode == MOT_APP_FOLLOW)
    {
        /* 目标位置 = M1 当前位置 + 对齐偏移（M1 每转一点，目标就跟着动） */
        st->tgt2 = MotApp_Base(cnt1) + s_offset;

        /* 位置环 200Hz：误差是"还差多少个计数" */
        if (++s_div >= MOT_APP_OUTER_DIV)
        {
            int32_t err = st->tgt2 - cnt2;

            s_div = 0U;

            if ((err <= MOT_APP_DEADBAND) && (err >= -MOT_APP_DEADBAND))
            {
                /* 到位：位置环清积分，并把速度环一起松掉 */
                PidPos_Reset(&s_pos);
                s_vel_cmd = 0.0f;
                s_hold    = 1U;
            }
            else
            {
                s_vel_cmd = PidPos_Update(&s_pos, (float)err);

                /* 前馈：M1 正以 v1 转，M2 要跟上就必须先有 v1 的速度，
                 * 否则位置环总是"差一拍"，跟随看起来就拖后腿。 */
                s_vel_cmd += MotApp_CfgFF * ((MotApp_CfgMirror != 0) ? -v1 : v1);

                s_vel_cmd = MotApp_ClampF(s_vel_cmd,
                                          -(float)MOT_APP_VEL_MAX,
                                          (float)MOT_APP_VEL_MAX);

                /* 低速不可控区：这么慢的速度测不准（1ms 只有零点几个计数），
                 * 速度内环拿这种反馈只会乱抖。直接不动，攒够误差再走。 */
                if ((s_vel_cmd < MOT_APP_VMIN) && (s_vel_cmd > -MOT_APP_VMIN))
                {
                    PidPos_Reset(&s_pos);   /* 别在死区里把积分憋大 */
                    s_vel_cmd = 0.0f;
                    s_hold    = 1U;
                }
                else
                {
                    s_hold    = 0U;
                }
            }
        }

        st->err2    = st->tgt2 - cnt2;
        st->vel_cmd = s_vel_cmd;

        /* 跑飞保护：误差大到离谱（±300 计数 ≈ ±69°）而且一直不收敛，
         * 基本都是"命令方向"和"编码器计数方向"接反了（正反馈）。
         * 正常跟随误差在 10 个计数以内，绝不会连续 200ms 超 300。 */
        if ((st->err2 > MOT_APP_ERR_MAX) || (st->err2 < -MOT_APP_ERR_MAX))
        {
            if (s_err_cnt < 0xFFFFU)
            {
                s_err_cnt++;
            }
        }
        else
        {
            s_err_cnt = 0U;
        }

        if (s_err_cnt >= MOT_APP_ERR_MS)
        {
            /* 停机（Fault 里已经两路滑行），这一拍不要再写 PWM */
            MotApp_Fault(MOT_APP_FAULT_LOST);
            mode = MOT_APP_OFF;
        }
        else if (s_hold != 0U)
        {
            /* 到位 / 指令太小：**把内环也松掉**。
             * 增量式 PID 会保持上一次的占空比，只把指令给 0 是不够的——
             * 那点残压会一直推着轮子，一动就越界、再反向刹，看起来就是抖。 */
            PidInc_Reset(&s_sp2);
            Motor_SetPwm(MOTOR_B, 0);
            Motor_SetPwm(MOTOR_A, 0);
        }
        else
        {
            /* M2 速度环（增量式）：把"速度指令"变成 PWM */
            u = PidInc_Update(&s_sp2, s_vel_cmd - v2);
            Motor_SetPwm(MOTOR_B, (int16_t)u);

            /* M1 滑行：手才转得动（占空比 0，IN1=IN2=0） */
            Motor_SetPwm(MOTOR_A, 0);
        }
    }
    else
    {
        /* OFF（手动）：两路都给开环占空比，用来验证各自的转向/编码器方向。
         * M1PWM/M2PWM 给正值时，M1Cnt/M2Cnt 都应该变大——这一步是跟随之类
         * 闭环能不能用的前提，两个电机都要单独确认过。 */
        Motor_SetPwm(MOTOR_A, (int16_t)(MotApp_CfgM1Pwm * 10));
        Motor_SetPwm(MOTOR_B, (int16_t)(MotApp_CfgM2Pwm * 10));

        st->err2    = 0;
        st->tgt2    = 0;
        st->vel_cmd = 0.0f;
        s_vel_cmd   = 0.0f;
        s_err_cnt   = 0U;
    }

    /* ---- 4. 方向保护：要它往一个方向转、实测却持续往反方向转 -> 接反了 ---- */
    if (mode == MOT_APP_SPEED)
    {
        uint8_t wrong = 0U;

        wrong |= MotApp_DirBad((float)MotApp_CfgM1Vel, v1, Motor_GetPwm(MOTOR_A));
        wrong |= MotApp_DirBad((float)MotApp_CfgM2Vel, v2, Motor_GetPwm(MOTOR_B));

        if (wrong != 0U)
        {
            if (s_dir_cnt < 0xFFFFU)
            {
                s_dir_cnt++;
            }
        }
        else
        {
            s_dir_cnt = 0U;
        }

        if (s_dir_cnt >= MOT_APP_DIR_MS)
        {
            MotApp_Fault(MOT_APP_FAULT_LOST);   /* 方向和编码器相反，停机 */
            mode = MOT_APP_OFF;
        }
    }
    else
    {
        s_dir_cnt = 0U;
    }

    /* ---- 5. 堵转保护 ---- */
    MotApp_StallWatch(mode, cnt1, cnt2);

    /* ---- 6. 更新状态（菜单显示用） ---- */
    st->cnt1 = cnt1;
    st->cnt2 = cnt2;
    st->spd1 = v1;
    st->spd2 = v2;
    st->pwm1 = Motor_GetPwm(MOTOR_A);
    st->pwm2 = Motor_GetPwm(MOTOR_B);
}

/**
  * @brief  读状态
  */
const MotApp_Status_t *MotApp_GetStatus(void)
{
    return &s_st;
}

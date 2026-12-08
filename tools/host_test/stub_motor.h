/**
  ******************************************************************************
  * @file    tools/host_test/stub_motor.h
  * @brief   motor_app.c 的 PC 测试桩：把 bsp_motor.h（STM32 相关）换成假的
  *
  *          用法（编译 motor_app.c 时强制先包含本文件）：
  *
  *              gcc -std=c99 -Wall -Wextra -O2 ^
  *                  -Isource/bsp -Isource/user -Isource/lib/pid ^
  *                  -include tools/host_test/stub_motor.h ^
  *                  tools/host_test/pid_test.c source/user/motor_app.c ^
  *                  source/lib/pid/pid.c -lm -o tools/host_test/pid_test
  *
  *          原理和 stub_hal.h 一样：先把 bsp_motor.h 的 include guard 定义掉，
  *          这样 motor_app.c 里 #include "bsp_motor.h" 整个文件被跳过，
  *          只留下这里声明的最小接口。
  *          好处是**测的是仓库里真实的 motor_app.c**，不是复制品。
  *
  *          假电机的实现（一阶机械模型 + 静摩擦 + 编码器量化）在
  *          tools/host_test/pid_test.c 里，那里也能直接注入"手转 M1"。
  ******************************************************************************
  */

#ifndef HOST_TEST_STUB_MOTOR_H
#define HOST_TEST_STUB_MOTOR_H

#include <stdint.h>

/* 屏蔽真实的 bsp_motor.h（guard 与源文件一致） */
#define __BSP_MOTOR_H

/* ---- 与 bsp_motor.h 保持一致的几个宏 ---- */
#define MOTOR_A             0U
#define MOTOR_B             1U
#define MOTOR_NUM           2U
#define MOTOR_PWM_MAX       1000
#define MOT_SPEED_TAU_MS    20.0f   /* 与 bsp_motor.h 默认值保持一致 */

/* ---- motor_app.c 用到的最小接口 ---- */
void    Motor_Init(void);
void    Motor_Poll1ms(void);
void    Motor_SetPwm(uint8_t Id, int16_t Permille);
int16_t Motor_GetPwm(uint8_t Id);
void    Motor_Coast(uint8_t Id);
int32_t Motor_GetCount(uint8_t Id);
float   Motor_GetSpeed(uint8_t Id);
void    Motor_ZeroCount(uint8_t Id);
void    Motor_SetSpeedTau(float TauMs);

/* ---- 测试注入点（假的电机/手转/编码器故障，实现在 pid_test.c）---- */
void    Fake_SetHandSpeed(float CountsPerSec);  /* M1 被手带着转的速度 */
void    Fake_StopHand(void);                    /* 手松开 */
void    Fake_SetEncoderDead(uint8_t Id, uint8_t Dead); /* 1 = 该编码器不计数 */
void    Fake_SetEncoderInvert(uint8_t Id, uint8_t Inv); /* 1 = 该编码器方向反了 */
void    Fake_ResetPlant(void);

#endif /* HOST_TEST_STUB_MOTOR_H */

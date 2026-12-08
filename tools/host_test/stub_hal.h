/**
  ******************************************************************************
  * @file    tools/host_test/stub_hal.h
  * @brief   bsp_attitude.c 的 PC 测试桩：把 STM32 / BMI088 / 时钟换成假的
  *
  *          用法（编译 bsp_attitude.c 时强制先包含本文件）：
  *
  *              gcc ... -include tools/host_test/stub_hal.h ^
  *                  -Isource/bsp -Isource/cmsis -Isource/lib/attitude ...
  *
  *          原理：先把 BSP 头文件的 include guard 定义掉，
  *          这样 bsp_attitude.c 里 #include "bsp_bmi088.h" / "bsp_clock.h" /
  *          "stm32f4xx.h" 全部被跳过，只留下这里声明的最小接口。
  *          这样测的就是**仓库里真实的 bsp_attitude.c**，不是复制品。
  ******************************************************************************
  */

#ifndef HOST_TEST_STUB_HAL_H
#define HOST_TEST_STUB_HAL_H

#include <stdint.h>

/* 屏蔽真实头文件（guard 与各文件开头一致） */
#define __STM32F4xx_H
#define __BSP_BMI088_H
#define __BSP_CLOCK_H

/** @brief 与 bsp_bmi088.h 里同名结构，字段顺序保持一致 */
typedef struct
{
    float acc_x;
    float acc_y;
    float acc_z;
    float gyro_x;
    float gyro_y;
    float gyro_z;
    float temp_c;
} BMI088_Scaled_t;

/* bsp_attitude.c 用到的全部外部接口 */
void     BMI088_ReadScaled(BMI088_Scaled_t *Out);
uint8_t  BMI088_AccelOk(void);
uint8_t  BMI088_GyroOk(void);
uint32_t BSP_Tick_Get(void);

#endif /* HOST_TEST_STUB_HAL_H */

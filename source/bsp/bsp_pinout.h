/**
  ******************************************************************************
  * @file    bsp/bsp_pinout.h
  * @brief   板级引脚映射表（docs/pinout.txt 的代码化版本）
  *
  *          所有外设驱动只从这里取引脚，禁止在驱动里直接写 GPIOA/Pin_4 之类的
  *          裸引脚，方便改板 / 改线时一处修改。
  *
  *          主控  : STM32F401RET6  LQFP64   （docs/hardware.txt）
  *          HSE   : 8 MHz 无源晶振          （BOM: X1 XC53G2-8.000）
  *          引脚来源: docs/pinout.txt + docs/pinout/pinout.ioc
  *
  * @note    文件编码 UTF-8。若 Keil 里显示乱码，把 Edit->Configuration->
  *          Encoding 设为 UTF-8（不影响编译）。
  ******************************************************************************
  */

#ifndef __BSP_PINOUT_H
#define __BSP_PINOUT_H

#include "stm32f4xx.h"

/*==============================================================================
 * 0. 引脚冲突说明（务必先看）
 *
 *   PA15 在 docs/pinout.txt 里被写了两次：
 *       "2.4G NRF24L01 : PA15 IRQ"      —— 作为 NRF24L01 的 IRQ 输入
 *       "BUZZ          : PA15 PWM"      —— 作为蜂鸣器 PWM 输出
 *   同一个引脚不可能同时做输入和输出，参考 pinout.ioc 的 CubeMX 配置
 *   （PA15 = S_TIM2_CH1_ETR, PWM Generation1 CH1），本工程把 PA15 判给
 *   **蜂鸣器**。NRF24L01 的 IRQ 需要改板（或改成软件查询 STATUS 寄存器，
 *   NRF24L01 不接 IRQ 也能工作）。
 *============================================================================*/

/*==============================================================================
 * 1. I2C3 —— OLED (SSD1306 128x64)
 *      PA8  I2C3_SCL
 *      PC9  I2C3_SDA
 *    本工程 OLED 驱动使用"软件模拟 I2C"，直接操作这两个引脚；
 *    若以后要换成硬件 I2C3，AF 编号见下面的 *_AF 宏。
 *============================================================================*/
#define OLED_SCL_GPIO_CLK       RCC_AHB1Periph_GPIOA
#define OLED_SCL_PORT           GPIOA
#define OLED_SCL_PIN            GPIO_Pin_8
#define OLED_SCL_PIN_SRC        GPIO_PinSource8
#define OLED_SCL_AF             GPIO_AF_I2C3

#define OLED_SDA_GPIO_CLK       RCC_AHB1Periph_GPIOC
#define OLED_SDA_PORT           GPIOC
#define OLED_SDA_PIN            GPIO_Pin_9
#define OLED_SDA_PIN_SRC        GPIO_PinSource9
#define OLED_SDA_AF             GPIO_AF_I2C3

#define OLED_HW_I2C             I2C3
#define OLED_HW_I2C_CLK         RCC_APB1Periph_I2C3

/*==============================================================================
 * 2. 按键（4 键，上拉输入 / 按下接地）
 *      PA5  UP
 *      PA4  DOWN
 *      PC5  BACK
 *      PC4  OK
 *
 *    ★ 当前映射：UP=PA5 / DOWN=PA4（这两个和 docs/pinout.txt 相反，按实测改的），
 *      OK=PC4 / BACK=PC5（这两个已按原文档**改回来了**）。
 *
 *    跑起来发现"按上键却往下走、按 OK 却等于 BACK"就是这里对不上，
 *    交换对应的 KEY_xx_PIN 即可，驱动的其它部分不用改。
 *
 *    引脚在 CubeMX 里是纯 GPIO_Input，板上无外部上下拉电阻，
 *    因此由 MCU 内部上拉提供默认电平（见 bsp_key.h 的 KEY_ACTIVE_LOW）。
 *============================================================================*/
#define KEY_UP_GPIO_CLK         RCC_AHB1Periph_GPIOA
#define KEY_UP_PORT             GPIOA
#define KEY_UP_PIN              GPIO_Pin_5

#define KEY_DOWN_GPIO_CLK       RCC_AHB1Periph_GPIOA
#define KEY_DOWN_PORT           GPIOA
#define KEY_DOWN_PIN            GPIO_Pin_4

#define KEY_OK_GPIO_CLK         RCC_AHB1Periph_GPIOC
#define KEY_OK_PORT             GPIOC
#define KEY_OK_PIN              GPIO_Pin_4

#define KEY_BACK_GPIO_CLK       RCC_AHB1Periph_GPIOC
#define KEY_BACK_PORT           GPIOC
#define KEY_BACK_PIN            GPIO_Pin_5

/*==============================================================================
 * 3. 蜂鸣器 —— PA15 / TIM2_CH1，PWM 驱动 S8050(Q1) 三极管
 *    器件: 2.8kHz 无源蜂鸣器(BUZ1) + NPN 三极管，高电平导通。
 *    注意: TIM2_CH2 是电机 B 通道 PWM(PA1)，TIM2 时基被蜂鸣器占用，
 *          电机驱动不要再 TIM_TimeBaseInit(TIM2, ...)。
 *============================================================================*/
#define BUZZ_GPIO_CLK           RCC_AHB1Periph_GPIOA
#define BUZZ_PORT               GPIOA
#define BUZZ_PIN                GPIO_Pin_15
#define BUZZ_PIN_SRC            GPIO_PinSource15
#define BUZZ_AF                 GPIO_AF_TIM2

#define BUZZ_TIM                TIM2
#define BUZZ_TIM_CLK            RCC_APB1Periph_TIM2
#define BUZZ_TIM_CH             TIM_Channel_1

/*==============================================================================
 * 4. SPI2 —— BMI088 / NRF24L01 共用（各自独立 CS）
 *      PC2  SPI2_MISO
 *      PC3  SPI2_MOSI
 *      PB10 SPI2_SCK
 *============================================================================*/
#define SPI2_MISO_GPIO_CLK      RCC_AHB1Periph_GPIOC
#define SPI2_MISO_PORT          GPIOC
#define SPI2_MISO_PIN           GPIO_Pin_2
#define SPI2_MISO_PIN_SRC       GPIO_PinSource2
#define SPI2_MISO_AF            GPIO_AF_SPI2

#define SPI2_MOSI_GPIO_CLK      RCC_AHB1Periph_GPIOC
#define SPI2_MOSI_PORT          GPIOC
#define SPI2_MOSI_PIN           GPIO_Pin_3
#define SPI2_MOSI_PIN_SRC       GPIO_PinSource3
#define SPI2_MOSI_AF            GPIO_AF_SPI2

#define SPI2_SCK_GPIO_CLK       RCC_AHB1Periph_GPIOB
#define SPI2_SCK_PORT           GPIOB
#define SPI2_SCK_PIN            GPIO_Pin_10
#define SPI2_SCK_PIN_SRC        GPIO_PinSource10
#define SPI2_SCK_AF             GPIO_AF_SPI2

#define BSP_SPI2                SPI2
#define BSP_SPI2_CLK            RCC_APB1Periph_SPI2

/*------------------ BMI088（陀螺/加速度计，SPI2 + 双 CS）------------------*/
/**
  * @brief  ★ 陀螺片选"换脚"开关
  * @note   实测现象：模块在 103 板上每次都能读 1E/0F，但在本板上
  *         "整个会话全好"或"整个会话全坏"（ChipID = 1E/FF、GyroStat = 0/300）。
  *         加速度计走的是同一根 SDO/SCK/MOSI，它一直正常 ⇒ 只可能是
  *         **CSG 这一路（PB0 → 座子 → 模块 CSG 脚）接触不良**。
  *
  *         把下面这个开关改成 1，再用一根飞线 PC7 → 模块 CSG 焊盘
  *         （直接焊在模块上，绕过座子和 PB0），就能整条绕过去。
  */
#ifndef BMI_GYRO_CS_ON_PC7
#define BMI_GYRO_CS_ON_PC7      0
#endif

#if (BMI_GYRO_CS_ON_PC7 != 0)
#define BMI_CSG_GPIO_CLK        RCC_AHB1Periph_GPIOC
#define BMI_CSG_PORT            GPIOC
#define BMI_CSG_PIN             GPIO_Pin_7     /* 原来当 INT3 用，驱动没用到 */
#else
#define BMI_CSG_GPIO_CLK        RCC_AHB1Periph_GPIOB
#define BMI_CSG_PORT            GPIOB
#define BMI_CSG_PIN             GPIO_Pin_0
#endif

#define BMI_CSA_GPIO_CLK        RCC_AHB1Periph_GPIOB
#define BMI_CSA_PORT            GPIOB     /* 加速度计片选 */
#define BMI_CSA_PIN             GPIO_Pin_1

#define BMI_INT1_GPIO_CLK       RCC_AHB1Periph_GPIOC
#define BMI_INT1_PORT           GPIOC     /* INT3 -> PC7 */
#define BMI_INT1_PIN            GPIO_Pin_7

#define BMI_INT2_GPIO_CLK       RCC_AHB1Periph_GPIOC
#define BMI_INT2_PORT           GPIOC     /* INT4 -> PC8 */
#define BMI_INT2_PIN            GPIO_Pin_8

/*------------------ NRF24L01（2.4G，SPI2 + CE/CSN）----------------------*/
#define NRF_CE_GPIO_CLK         RCC_AHB1Periph_GPIOC
#define NRF_CE_PORT             GPIOC
#define NRF_CE_PIN              GPIO_Pin_11

#define NRF_CSN_GPIO_CLK        RCC_AHB1Periph_GPIOB
#define NRF_CSN_PORT            GPIOB
#define NRF_CSN_PIN             GPIO_Pin_2

/*  PA15 已被蜂鸣器占用，NRF IRQ 无引脚可用（详见文件头冲突说明） */

/*==============================================================================
 * 5. UART2 —— 主串口（PA2 TX / PA3 RX）
 *============================================================================*/
#define UART_TX_GPIO_CLK        RCC_AHB1Periph_GPIOA
#define UART_TX_PORT            GPIOA
#define UART_TX_PIN             GPIO_Pin_2
#define UART_TX_PIN_SRC         GPIO_PinSource2
#define UART_TX_AF              GPIO_AF_USART2

#define UART_RX_GPIO_CLK        RCC_AHB1Periph_GPIOA
#define UART_RX_PORT            GPIOA
#define UART_RX_PIN             GPIO_Pin_3
#define UART_RX_PIN_SRC         GPIO_PinSource3
#define UART_RX_AF              GPIO_AF_USART2

#define BSP_UART                USART2
#define BSP_UART_CLK            RCC_APB1Periph_USART2

/*==============================================================================
 * 6. BM16（无线/蓝牙模块，走 UART2 + 电源控制/状态）
 *      PD2  PWRC  —— 模块电源开关
 *      PC12 STAT  —— 模块状态输入
 *============================================================================*/
#define BM_PWRC_GPIO_CLK        RCC_AHB1Periph_GPIOD
#define BM_PWRC_PORT            GPIOD
#define BM_PWRC_PIN             GPIO_Pin_2

#define BM_STAT_GPIO_CLK        RCC_AHB1Periph_GPIOC
#define BM_STAT_PORT            GPIOC
#define BM_STAT_PIN             GPIO_Pin_12

/*==============================================================================
 * 7. 八路灰度传感器（上拉输入，未压线为高）
 *      PA9/A10/A11/A12 -> 1~4
 *      PB15/B14/B13/B12 -> 5~8
 *    （pinout.txt 写的是 PA12~PA9 与 PB15~PB12）
 *============================================================================*/
#define GRAY_GPIO_CLK_ABCD      (RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOB)

#define GRAY1_PORT              GPIOA
#define GRAY1_PIN               GPIO_Pin_9
#define GRAY2_PORT              GPIOA
#define GRAY2_PIN               GPIO_Pin_10
#define GRAY3_PORT              GPIOA
#define GRAY3_PIN               GPIO_Pin_11
#define GRAY4_PORT              GPIOA
#define GRAY4_PIN               GPIO_Pin_12

#define GRAY5_PORT              GPIOB
#define GRAY5_PIN               GPIO_Pin_15
#define GRAY6_PORT              GPIOB
#define GRAY6_PIN               GPIO_Pin_14
#define GRAY7_PORT              GPIOB
#define GRAY7_PIN               GPIO_Pin_13
#define GRAY8_PORT              GPIOB
#define GRAY8_PIN               GPIO_Pin_12

/*==============================================================================
 * 8. 电机 TB6612FNG
 *      A 通道: PB8 AIN1 / PB9 AIN2 / PA0 PWMA(TIM5_CH1)
 *      B 通道: PC0 BIN1 / PC1 BIN2 / PA1 PWMB(**TIM5_CH2**，见下面说明)
 *      PB5  STBY（待机，双边共用）
 *      编码器: A -> PB6/PB7 = TIM4_CH1/CH2
 *              B -> PA6/PA7 = TIM3_CH1/CH2
 *
 *   ★ PA1 的 PWM 从 TIM2_CH2 改成 TIM5_CH2（bsp_motor 用）：
 *      docs/pinout.txt 和 pinout.ioc 里 PA1 写的是 TIM2_CH2，但 TIM2 的**时基**
 *      已经给蜂鸣器了（PA15=TIM2_CH1，发声时要按 2.8kHz 改 PSC/ARR）。
 *      时基是两路共用的：蜂鸣器一改 ARR，CH2 的占空比就跟着跑，
 *      而且推挽输出的 PWM 频率会变成 2.8kHz —— 那声音能听出来，电机还会抖。
 *
 *      PA1 在 F401 上同时可以复用成 TIM5_CH2（AF2），于是两路 PWM 都挂 TIM5：
 *          PA0 = TIM5_CH1
 *          PA1 = TIM5_CH2
 *      一个时基（固定 20kHz）、两个通道，互相不打扰，蜂鸣器照旧用 TIM2。
 *      ⚠ 以后若用 CubeMX 重新生成 pinout.ioc，记得把 PA1 从 S_TIM2_CH2
 *        改成 S_TIM5_CH2，否则生成出来的 MX_TIM_Init 会把 PA1 抢回 TIM2。
 *============================================================================*/
#define MOT_AIN1_PORT           GPIOB
#define MOT_AIN1_PIN            GPIO_Pin_8

#define MOT_AIN2_PORT           GPIOB
#define MOT_AIN2_PIN            GPIO_Pin_9

#define MOT_BIN1_PORT           GPIOC
#define MOT_BIN1_PIN            GPIO_Pin_0

#define MOT_BIN2_PORT           GPIOC
#define MOT_BIN2_PIN            GPIO_Pin_1

#define MOT_STBY_PORT           GPIOB
#define MOT_STBY_PIN            GPIO_Pin_5

#define MOT_PWMA_PORT           GPIOA     /* TIM5_CH1 */
#define MOT_PWMA_PIN            GPIO_Pin_0
#define MOT_PWMA_PIN_SRC        GPIO_PinSource0
#define MOT_PWMA_AF             GPIO_AF_TIM5

#define MOT_PWMB_PORT           GPIOA     /* TIM5_CH2（不用 TIM2_CH2，见上面说明） */
#define MOT_PWMB_PIN            GPIO_Pin_1
#define MOT_PWMB_PIN_SRC        GPIO_PinSource1
#define MOT_PWMB_AF             GPIO_AF_TIM5

/* 两路 PWM 共用一个定时器/时基：固定 20kHz，CH1/CH2 各自调占空比 */
#define MOT_PWM_TIM             TIM5
#define MOT_PWM_TIM_CLK         RCC_APB1Periph_TIM5
#define MOT_PWMA_CH             TIM_Channel_1
#define MOT_PWMB_CH             TIM_Channel_2
#define MOT_PWM_GPIO_CLK        RCC_AHB1Periph_GPIOA

/* 编码器：A -> TIM4，B -> TIM3（都是从模式 TI12 = 四倍频） */
#define MOT_ENC_A_TIM           TIM4
#define MOT_ENC_A_TIM_CLK       RCC_APB1Periph_TIM4
#define MOT_ENC_A_CH1           TIM_Channel_1   /* PB6 = TIM4_CH1 */
#define MOT_ENC_A_CH2           TIM_Channel_2   /* PB7 = TIM4_CH2 */
#define MOT_ENC_A_GPIO_CLK      RCC_AHB1Periph_GPIOB

#define MOT_ENC_B_TIM           TIM3
#define MOT_ENC_B_TIM_CLK       RCC_APB1Periph_TIM3
#define MOT_ENC_B_CH1           TIM_Channel_1   /* PA6 = TIM3_CH1 */
#define MOT_ENC_B_CH2           TIM_Channel_2   /* PA7 = TIM3_CH2 */
#define MOT_ENC_B_GPIO_CLK      RCC_AHB1Periph_GPIOA

#define MOT_ENC_A_B_PORT        GPIOB     /* TIM4_CH2 */
#define MOT_ENC_A_B_PIN         GPIO_Pin_6
#define MOT_ENC_A_A_PORT        GPIOB     /* TIM4_CH1 */
#define MOT_ENC_A_A_PIN         GPIO_Pin_7

#define MOT_ENC_B_B_PORT        GPIOA     /* TIM3_CH2 */
#define MOT_ENC_B_B_PIN         GPIO_Pin_6
#define MOT_ENC_B_A_PORT        GPIOA     /* TIM3_CH1 */
#define MOT_ENC_B_A_PIN         GPIO_Pin_7

#define MOT_ENC_A_B_PIN_SRC     GPIO_PinSource6
#define MOT_ENC_A_A_PIN_SRC     GPIO_PinSource7
#define MOT_ENC_B_B_PIN_SRC     GPIO_PinSource6
#define MOT_ENC_B_A_PIN_SRC     GPIO_PinSource7
#define MOT_ENC_A_AF            GPIO_AF_TIM4
#define MOT_ENC_B_AF            GPIO_AF_TIM3

#define MOT_GPIO_CLK            (RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOB | \
                                 RCC_AHB1Periph_GPIOC)

/*==============================================================================
 * 9. 调试口 SWD（PA13 SWDIO / PA14 SWCLK，不要挪作它用）
 *    这里的宏只是"记录引脚"，固件**不会**去配置 PA13/PA14：
 *    F4 复位后 PA13=AF0+上拉、PA14=AF0+下拉，SWD 本来就是通的，
 *    改了只会增加扰动风险（详见 bsp_debug.h）。
 *
 *    ⚠ PA15 是 JTAG 的 JTDI，本工程给了蜂鸣器(TIM2_CH1)，
 *      所以调试器必须用 SWD 模式，不能用 JTAG。
 *============================================================================*/
#define SWD_GPIO_CLK            RCC_AHB1Periph_GPIOA
#define SWD_SWDIO_PORT          GPIOA
#define SWD_SWDIO_PIN           GPIO_Pin_13
#define SWD_SWDIO_PIN_SRC       GPIO_PinSource13
#define SWD_SWCLK_PORT          GPIOA
#define SWD_SWCLK_PIN           GPIO_Pin_14
#define SWD_SWCLK_PIN_SRC       GPIO_PinSource14

/*-------------------------- 被释放的 JTAG 引脚 -----------------------------
 * PA13/PA14 留着给 SWD，剩下三个 JTAG 脚要"释放"成普通 IO：
 *      PA15 JTDI   -> 蜂鸣器 TIM2_CH1（Buzzer 驱动负责，默认高阻输入）
 *      PB3  JTDO   -> 本板未使用，配成输入+下拉
 *      PB4  NJTRST -> 本板未使用，配成输入+下拉
 * STM32F4 没有 AFIO，把脚从 AF0 改成普通 IO/别的复用功能 就等于释放 JTAG；
 * 详见 BSP_Debug_ReleaseJtag() / BSP_Debug_JtagReleased()。
 *--------------------------------------------------------------------------*/
#define JTAG_GPIO_CLK           RCC_AHB1Periph_GPIOB
#define JTAG_JTDO_PORT          GPIOB      /* PB3  JTDO  */
#define JTAG_JTDO_PIN           GPIO_Pin_3
#define JTAG_JTDO_POS           3U
#define JTAG_NJTRST_PORT        GPIOB      /* PB4  NJTRST */
#define JTAG_NJTRST_PIN         GPIO_Pin_4
#define JTAG_NJTRST_POS         4U

/* JTDI（PA15）归蜂鸣器，这里只记录位置给"JTAG 是否已释放"的自检用 */
#define SWD_JTDI_PORT           GPIOA
#define SWD_JTDI_PIN            GPIO_Pin_15
#define SWD_JTDI_POS            15U

#endif /* __BSP_PINOUT_H */

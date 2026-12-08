/**
  ******************************************************************************
  * @file    Project/STM32F4xx_StdPeriph_Templates/stm32f4xx_it.c 
  * @author  MCD Application Team
  * @version V1.8.1
  * @date    27-January-2022
  * @brief   Main Interrupt Service Routines.
  *          This file provides template for all exceptions handler and 
  *          peripherals interrupt service routine.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2016 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_it.h"
#include "main.h"

#include "bsp_clock.h"
#include "bsp_uart2.h"
#include "bsp_motor.h"
#include "motor_app.h"

/** @addtogroup Template_Project
  * @{
  */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* Private function prototypes -----------------------------------------------*/
/* Private functions ---------------------------------------------------------*/

/******************************************************************************/
/*            Cortex-M4 Processor Exceptions Handlers                         */
/******************************************************************************/

/**
  * @brief  This function handles NMI exception.
  * @param  None
  * @retval None
  */
void NMI_Handler(void)
{
}

/**
  * @brief  This function handles Hard Fault exception.
  * @param  None
  * @retval None
  */
void HardFault_Handler(void)
{
  /* Go to infinite loop when Hard Fault exception occurs */
  while (1)
  {
  }
}

/**
  * @brief  This function handles Memory Manage exception.
  * @param  None
  * @retval None
  */
void MemManage_Handler(void)
{
  /* Go to infinite loop when Memory Manage exception occurs */
  while (1)
  {
  }
}

/**
  * @brief  This function handles Bus Fault exception.
  * @param  None
  * @retval None
  */
void BusFault_Handler(void)
{
  /* Go to infinite loop when Bus Fault exception occurs */
  while (1)
  {
  }
}

/**
  * @brief  This function handles Usage Fault exception.
  * @param  None
  * @retval None
  */
void UsageFault_Handler(void)
{
  /* Go to infinite loop when Usage Fault exception occurs */
  while (1)
  {
  }
}

/**
  * @brief  This function handles SVCall exception.
  * @param  None
  * @retval None
  */
void SVC_Handler(void)
{
}

/**
  * @brief  This function handles Debug Monitor exception.
  * @param  None
  * @retval None
  */
void DebugMon_Handler(void)
{
}

/**
  * @brief  This function handles PendSVC exception.
  * @param  None
  * @retval None
  */
void PendSV_Handler(void)
{
}

/**
  * @brief  This function handles SysTick Handler.
  * @param  None
  * @retval None
  * @note   ★ 这里同时是**电机 1kHz 控制节拍**：
  *
  *             BSP_Tick_Inc()      先走，系统节拍/超时/按键去抖保持准
  *             MotApp_ControlIsr() 采样编码器 + 速度环/位置环 + 写 PWM
  *
  *         为什么不用单独开一个定时器：
  *           1) 本工程最早用 TIM6 —— 但 **STM32F401 没有 TIM6/TIM7**
  *              （没有 DAC 就没有这两个基本定时器），写它的寄存器不报错、
  *              中断也永远不来，表现就是"Loop 一直是 0、电机和编码器都不动"；
  *           2) SysTick 本来就以 1kHz 在跑（按键、蜂鸣器、各种超时都靠它），
  *              复用它最稳，少一个外设就少一类问题。
  *
  *         控制循环跑在最低优先级（SysTick=15），会被 UART 中断抢占几微秒，
  *         对机械闭环完全无所谓；换来的是"一定跑得起来"。
  */
void SysTick_Handler(void)
{
  /* 1ms 系统节拍，供按键去抖 / 蜂鸣器计时 / 应用计时使用 */
  BSP_Tick_Inc();

  /* 电机闭环：内部第一句是 Motor_Poll1ms()，全工程只在这里调一次 */
  MotApp_ControlIsr();
}

/******************************************************************************/
/*                 STM32F4xx Peripherals Interrupt Handlers                   */
/*  Add here the Interrupt Handler for the used peripheral(s) (PPP), for the  */
/*  available peripheral interrupt handler's name please refer to the startup */
/*  file (startup_stm32f4xx.s).                                               */
/******************************************************************************/

/**
  * @brief  USART2 接收中断（BM16 模块 / 上位机数据都从这里进环形缓冲）
  * @note   具体处理在 bsp_uart2.c 的 UART2_IrqHandler() 里
  */
void USART2_IRQHandler(void)
{
    UART2_IrqHandler();
}

/**
  * @brief  This function handles PPP interrupt request.
  * @param  None
  * @retval None
  */
/*void PPP_IRQHandler(void)
{
}*/

/**
  * @}
  */ 



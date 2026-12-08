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
#include "Uart5.h"
#include "Usart6.h"
#include "app_Imu.h"
#include "Usart3.h"
#include "app_Net.h"
#include "DHT11.h"
#include "Usart2.h"

/* 注意：SysTick / PendSV / SVC 三个异常已整套交给 FreeRTOS 端口（T009/V1）。
 * User/FreeRTOSConfig.h 把 vPortSVCHandler -> SVC_Handler、
 * xPortPendSVHandler -> PendSV_Handler、xPortSysTickHandler -> SysTick_Handler
 * 直接映射，三个处理函数由 Middlewares/OS/port/port.c 定义并覆盖启动文件中的
 * [WEAK] 向量符号。本文件中的原模板实现按用户要求**注释保留**（不删除、不参与
 * 编译），理由与"不得取消注释"的说明写在这三处代码上方；内核节拍由端口在
 * xPortStartScheduler() 内配置，本文件不再调用 SysTick_ISR()。 */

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

/* ---------------------------------------------------------------------------
 * SVC / PendSV / SysTick：原模板实现按用户要求**注释保留**，不删除。
 * T009/V1 起这三个向量由 FreeRTOS 端口独占：User/FreeRTOSConfig.h 把
 *   vPortSVCHandler -> SVC_Handler、xPortPendSVHandler -> PendSV_Handler、
 *   xPortSysTickHandler -> SysTick_Handler 直接映射，port.c 因此给出强定义并
 * 覆盖启动文件中的 [WEAK] 符号。
 * 注意：下列代码**不得取消注释**——一旦编译，会与 port.c 形成重复强定义
 * （链接期 symbol multiply defined），且 SysTick_ISR() 会与内核节拍争用。
 * 若将来确实要回到裸机节拍，须同时恢复 #include "SysTick.h"、删除
 * FreeRTOSConfig.h 第 9 段的三个映射，并显式调用 SysTick_Init()。
 * ------------------------------------------------------------------------- */

/**
  * @brief  This function handles SVCall exception.
  * @param  None
  * @retval None
  * @note   已注释；SVC 现由 FreeRTOS 端口的 vPortSVCHandler 处理。
  */
/*
void SVC_Handler(void)
{
}
*/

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
  * @note   已注释；PendSV 现由 FreeRTOS 端口的 xPortPendSVHandler 处理（上下文切换）。
  */
/*
void PendSV_Handler(void)
{
}
*/

/**
  * @brief  This function handles SysTick Handler.
  * @param  None
  * @retval None
  * @note   已注释；SysTick 现由端口的 xPortSysTickHandler 处理，
  *         节拍在 xPortStartScheduler() 内配置（1 tick = 1 ms）。
  */
/*
void SysTick_Handler(void)
{
    SysTick_ISR();
}
*/

/******************************************************************************/
/*                 STM32F4xx Peripherals Interrupt Handlers                   */
/*  Add here the Interrupt Handler for the used peripheral(s) (PPP), for the  */
/*  available peripheral interrupt handler's name please refer to the startup */
/*  file (startup_stm32f4xx.s).                                               */
/******************************************************************************/

/**
  * @brief  This function handles UART5 interrupt request.
  * @param  None
  * @retval None
  * @note   G60 GNSS 原始 NMEA 接收。本文件只做集中声明与转交，
  *         取字节、入 FIFO、错误与计数处理全部在 Uart5_IrqHandler 内完成。
  */
void UART5_IRQHandler(void)
{
    Uart5_IrqHandler();
}

/**
  * @brief  This function handles USART6 interrupt request.
  * @param  None
  * @retval None
  * @note   T019/V1：IMU 接收。USART6 向量只处理 IDLE 与 ORE/FE/NE/PE；
  *         数据搬运与 DMA 事件在 DMA2_Stream1 向量里，两边共用
  *         Usart6_IrqHandler() 的同一个"已消费位置"，重复进入不会重复搬运。
  *         返回非 0 表示有新字节写入 FIFO，这时才需要唤醒解析任务。
  */
void USART6_IRQHandler(void)
{
    if (Usart6_IrqHandler() != 0U)
    {
        App_Imu_IsrNotify();
    }
}

/**
  * @brief  This function handles DMA2 Stream1 interrupt request.
  * @param  None
  * @retval None
  * @note   T019/V1：USART6_RX 的 HT/TC/TE/DME/FE。与 USART6 同抢占/子优先级
  *         (6/0)，两者不会互相嵌套；FromISR 通知在 App_Imu_IsrNotify() 内完成。
  */
void DMA2_Stream1_IRQHandler(void)
{
    if (Usart6_IrqHandler() != 0U)
    {
        App_Imu_IsrNotify();
    }
}

/**
  * @brief  This function handles USART3 interrupt request.
  * @param  None
  * @retval None
  * @note   T021/V1：ESP-01S（PB10 TX / PB11 RX）。USART3 向量只处理 IDLE 与
  *         ORE/FE/NE/PE；数据搬运与 DMA 事件在 DMA1_Stream1 向量里，两边共用
  *         Usart3_IrqHandler() 的同一个"已消费位置"，重复进入不会重复搬运。
  *         返回非 0 表示有新字节写入 FIFO，这时才唤醒网络任务去搬（AT.2 要求
  *         中断里不做解析、不 printf、不分配）。
  */
void USART3_IRQHandler(void)
{
    if (Usart3_IrqHandler() != 0U)
    {
        App_Net_IsrNotify();
    }
}

/**
  * @brief  This function handles DMA1 Stream1 interrupt request.
  * @param  None
  * @retval None
  * @note   T021/V1：USART3_RX 的 HT/TC/TE/DME/FE，Channel4。与 USART3 同抢占/
  *         子优先级 (6/0)，两者不会互相嵌套；FromISR 通知在 App_Net_IsrNotify()
  *         内完成（任务未创建时不通知，避免写无效句柄）。
  */
void DMA1_Stream1_IRQHandler(void)
{
    if (Usart3_IrqHandler() != 0U)
    {
        App_Net_IsrNotify();
    }
}

/**
  * @brief  This function handles USART2 global interrupt request.
  * @param  None
  * @retval None
  * @note   T0xx/V1：上位机链路接收。中断里只把 1 个字节和它的 DWT->CYCCNT
  *         一起压进 FIFO（协议层 500 ms 超时要按字节真实到达时刻算），
  *         不解析、不组包、不打印、不调用 FreeRTOS API。
  *         与 DMA1_Stream6 同抢占/子优先级 (6/0)。
  */
void USART2_IRQHandler(void)
{
    (void)Usart2_IrqHandler();
}

/**
  * @brief  This function handles DMA1 Stream6 interrupt request.
  * @param  None
  * @retval None
  * @note   T0xx/V1：USART2_TX 的 TC/TE/DME/FE（Channel4）。发送是"一帧一次
  *         搬运、TC 即释放槽位并启动下一帧"，中断里只做槽位状态机与寄存器，
  *         不做任何协议解析，避免 10 ms 控制拍被 TX 阻塞吃掉。
  */
void DMA1_Stream6_IRQHandler(void)
{
    Usart2_TxDmaIrqHandler();
}

/**
  * @brief  This function handles EXTI line[9:5] interrupt request.
  * @param  None
  * @retval None
  * @note   T026：DHT11 数据线 PG9 的双边沿捕获。中断里只记 DWT 时间戳并
  *         推进状态机，不做解析、不打印、不调用 FreeRTOS API。
  */
void EXTI9_5_IRQHandler(void)
{
    DHT11_ExtiIrqHandler();
}

/**
  * @brief  This function handles TIM6 global interrupt request.
  * @param  None
  * @retval None
  * @note   T026：DHT11 的硬件计时——起始低电平 20 ms 到点释放总线，以及
  *         应答与帧尾的静默看门狗。只置状态、动 GPIO，不做解析。
  */
void TIM6_DAC_IRQHandler(void)
{
    DHT11_TimIrqHandler();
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



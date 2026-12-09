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
 * @brief  NMI 不可屏蔽中断向量：空实现，本工程不使用该异常。
 *
 * @note   空函数，不清任何标志、不返回信息；真被触发说明存在硬件级故障
 *         （时钟/电源/看门狗），现场无法由此恢复，需外部复位。
 */
void NMI_Handler(void)
{
}

/**
 * @brief  HardFault 异常向量：原地死循环，保留现场给调试器。
 *
 * @note   不清任何标志、不返回；不打印（此时栈指针与串口都可能不可信），
 *         上板排查时应在此处下断点看 LR/PSP/MSP。
 */
void HardFault_Handler(void)
{
  /* 临时跟踪：直发 USART1，区分 HardFault 与看门狗复位。定位后删除。 */
  extern void Usart1_SendString(const char *str);
  extern void Usart1_Flush(void);
  Usart1_SendString("!! HF\r\n");
  Usart1_Flush();

  /* Go to infinite loop when Hard Fault exception occurs */
  while (1)
  {
  }
}

/**
 * @brief  MemManage 异常向量（MPU 访问违规）：原地死循环。
 *
 * @note   不清标志、不返回；本工程未启用 MPU，正常不应进入。
 */
void MemManage_Handler(void)
{
  /* Go to infinite loop when Memory Manage exception occurs */
  while (1)
  {
  }
}

/**
 * @brief  BusFault 异常向量（总线访问错误）：原地死循环。
 *
 * @note   不清标志、不返回；常见诱因是访问了未映射地址或外设时钟未开。
 */
void BusFault_Handler(void)
{
  /* Go to infinite loop when Bus Fault exception occurs */
  while (1)
  {
  }
}

/**
 * @brief  UsageFault 异常向量（非法指令/未对齐/除零）：原地死循环。
 *
 * @note   不清标志、不返回；若在跳转 APP 后立刻进入，优先怀疑向量表或栈顶配置。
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
 * @brief  SVCall 异常向量：模板实现已注释，SVC 由 FreeRTOS 端口接管。
 *
 * @note   已注释（不参与编译）；SVC 现由 port.c 的 vPortSVCHandler 处理，
 *         取消注释会造成重复强定义，详见本段上方的说明。
 */
/*
void SVC_Handler(void)
{
}
*/

/**
 * @brief  DebugMon 异常向量：空实现，本工程不使用调试监视器异常。
 *
 * @note   空函数，不清标志、不返回；仅当 DEMCR 打开 MON_EN 才会进入。
 */
void DebugMon_Handler(void)
{
}

/**
 * @brief  PendSV 异常向量：模板实现已注释，由 FreeRTOS 端口做上下文切换。
 *
 * @note   已注释（不参与编译）；现由 port.c 的 xPortPendSVHandler 处理，
 *         取消注释会与端口重复定义并破坏任务切换。
 */
/*
void PendSV_Handler(void)
{
}
*/

/**
 * @brief  SysTick 异常向量：模板实现已注释，节拍由 FreeRTOS 端口提供。
 *
 * @note   已注释（不参与编译）；现由 xPortSysTickHandler 处理，
 *         1 tick = 1 ms，在 xPortStartScheduler() 内配置；
 *         取消注释会重复定义，并让 SysTick_ISR() 与内核节拍争用。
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
 * @brief  UART5 中断向量：G60 GNSS 原始 NMEA 接收，转交 Uart5_IrqHandler()。
 *
 * @note   本文件只做集中声明与转交；取字节、入 FIFO 以及 ORE/FE/NE/PE
 *         错误标志的读取与清零全部在 Uart5_IrqHandler()（Uart5.c）内完成。
 */
void UART5_IRQHandler(void)
{
    Uart5_IrqHandler();
}

/**
 * @brief  USART6 中断向量：IMU 串口，处理 IDLE 与 ORE/FE/NE/PE，必要时通知解析任务。
 *
 * @note   T019/V1：标志清除与搬运在 Usart6_IrqHandler() 内完成，本向量不直接写
 *         USART6 寄存器；返回非 0 表示有新字节写入 FIFO，这时才调用
 *         App_Imu_IsrNotify()。与 DMA2_Stream1 共用同一个“已消费位置”，重复进入不会重复搬运。
 */
void USART6_IRQHandler(void)
{
    if (Usart6_IrqHandler() != 0U)
    {
        App_Imu_IsrNotify();
    }
}

/**
 * @brief  DMA2 Stream1 中断向量：USART6_RX 的 HT/TC/TE/DME/FE，转交同一处理函数。
 *
 * @note   T019/V1：DMA 标志清除在 Usart6_IrqHandler() 内完成；与 USART6 同抢占/
 *         子优先级 (6/0)，两者不会互相嵌套；FromISR 通知在 App_Imu_IsrNotify() 内。
 */
void DMA2_Stream1_IRQHandler(void)
{
    if (Usart6_IrqHandler() != 0U)
    {
        App_Imu_IsrNotify();
    }
}

/**
 * @brief  USART3 中断向量：ESP-01S（PB10 TX / PB11 RX），处理 IDLE 与 ORE/FE/NE/PE。
 *
 * @note   T021/V1：标志清除与搬运在 Usart3_IrqHandler() 内完成，本向量只负责判断
 *         返回值并唤醒网络任务；中断里不做解析、不 printf、不分配内存（AT.2 要求）。
 */
void USART3_IRQHandler(void)
{
    if (Usart3_IrqHandler() != 0U)
    {
        App_Net_IsrNotify();
    }
}

/**
 * @brief  DMA1 Stream1 中断向量：USART3_RX 的 HT/TC/TE/DME/FE（Channel4）。
 *
 * @note   T021/V1：DMA 标志清除在 Usart3_IrqHandler() 内完成；与 USART3 同抢占/
 *         子优先级 (6/0)，两者不会互相嵌套；任务未创建时 App_Net_IsrNotify() 不通知，
 *         避免写无效句柄。
 */
void DMA1_Stream1_IRQHandler(void)
{
    if (Usart3_IrqHandler() != 0U)
    {
        App_Net_IsrNotify();
    }
}

/**
 * @brief  USART2 中断向量：上位机链路接收，把字节与时间戳压进 FIFO。
 *
 * @note   T0xx/V1：中断里只把 1 个字节和它的 DWT->CYCCNT 一起入队（协议层 500 ms
 *         超时要按字节真实到达时刻算），不解析、不组包、不打印、不调用 FreeRTOS API；
 *         标志清除在 Usart2_IrqHandler() 内完成。与 DMA1_Stream6 同抢占/子优先级 (6/0)。
 */
void USART2_IRQHandler(void)
{
    (void)Usart2_IrqHandler();
}

/**
 * @brief  DMA1 Stream6 中断向量：USART2_TX 的 TC/TE/DME/FE（Channel4）。
 *
 * @note   T0xx/V1：发送是“一帧一次搬运、TC 即释放槽位并启动下一帧”，槽位状态机与
 *         标志清除都在 Usart2_TxDmaIrqHandler() 内完成；中断里不做协议解析，
 *         避免 10 ms 控制拍被 TX 阻塞吃掉。
 */
void DMA1_Stream6_IRQHandler(void)
{
    Usart2_TxDmaIrqHandler();
}

/**
 * @brief  EXTI line[9:5] 中断向量：DHT11 数据线 PG9 的双边沿捕获。
 *
 * @note   T026：EXTI pending 位与时间戳、状态机推进都在 DHT11_ExtiIrqHandler() 内处理；
 *         中断里不做解析、不打印、不调用 FreeRTOS API。
 */
void EXTI9_5_IRQHandler(void)
{
    DHT11_ExtiIrqHandler();
}

/**
 * @brief  TIM6 全局中断向量：DHT11 的硬件计时（起始低电平 20 ms 与静默看门狗）。
 *
 * @note   T026：TIM6 的 SR 中断标志在 DHT11_TimIrqHandler() 内清除；本处理只置状态、
 *         动 GPIO，不做解析。
 */
void TIM6_DAC_IRQHandler(void)
{
    DHT11_TimIrqHandler();
}

/**
 * @brief  PPP 中断向量：模板占位，本工程未使用，已注释。
 *
 * @note   不参与编译；工程接入 PPP 外设时再按实际中断源补实现与标志清除。
 */
/*void PPP_IRQHandler(void)
{
}*/

/**
  * @}
  */ 



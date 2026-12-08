/**
  ******************************************************************************
  * @file    boot_usart.h
  * @brief   Bootloader 自己的最小 USART1 驱动（PA9 = TX / PA10 = RX，接 CH340）
  * @author  DSH
  * @date    2026-12-08
  *
  * 只服务 Boot 阶段：115200/8N1、无流控、阻塞发送、接收只留最小接口，
  * 不使用 APP 的 Usart1.c，也不依赖 DWT/FreeRTOS。printf 走 MicroLIB + fputc。
  ******************************************************************************
  */

#ifndef __BOOT_USART_H
#define __BOOT_USART_H

#include "stm32f4xx.h"
#include <stdio.h>

/* 与 APP、PC 侧保持一致：115200 / 8-N-1 / 无流控 */
#define BOOT_USART_BAUDRATE   115200U

/**
  * @brief  以指定波特率初始化 USART1（8N1、无流控、阻塞收发）
  * @param  baudrate 波特率，Boot 传 BOOT_USART_BAUDRATE
  */
void    Boot_Usart_Init(uint32_t baudrate);
void    Boot_Usart_Deinit(void);        /* 关中断、关外设、清 pending，跳转前调用 */
void    Boot_Usart_PutByte(uint8_t byte);
void    Boot_Usart_Puts(const char *str);
void    Boot_Usart_Flush(void);         /* 等最后一位移出（TC = 1） */
uint8_t Boot_Usart_RxReady(void);       /* 1 = 有字节可读（P1 只用于将来 P2 复用） */
uint8_t Boot_Usart_ReadByte(uint8_t *byte);

#endif /* __BOOT_USART_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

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
 * @brief  以指定波特率初始化 USART1（8N1、无流控、阻塞收发）。
 *
 * @param[in]  baudrate  波特率，Boot 固定传 BOOT_USART_BAUDRATE（115200）。
 */
void    Boot_Usart_Init(uint32_t baudrate);

/**
 * @brief  关 USART1 中断与外设、清 NVIC pending，跳转 APP 前调用。
 */
void    Boot_Usart_Deinit(void);

/**
 * @brief  阻塞发送一个字节。
 *
 * @param[in]  byte  待发送字节。
 */
void    Boot_Usart_PutByte(uint8_t byte);

/**
 * @brief  发送以 '\0' 结尾的字符串。
 *
 * @param[in]  str  待发送字符串；NULL 直接返回。
 */
void    Boot_Usart_Puts(const char *str);

/**
 * @brief  等待发送移位寄存器空（TC = 1），保证最后一位已移出。
 */
void    Boot_Usart_Flush(void);

/**
 * @brief  查询接收寄存器是否有数据。
 *
 * @return 1 有字节可读；0 无数据（P1 仅预留给 P2 复用）。
 */
uint8_t Boot_Usart_RxReady(void);

/**
 * @brief  读取一个字节。
 *
 * @param[out]  byte  输出缓冲；NULL 时只把数据取走丢弃。
 * @return 1 读到；0 当前无数据。
 */
uint8_t Boot_Usart_ReadByte(uint8_t *byte);

#endif /* __BOOT_USART_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

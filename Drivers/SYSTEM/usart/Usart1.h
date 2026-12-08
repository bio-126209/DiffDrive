/**
  ******************************************************************************
  * @file    Usart1.h
  * @brief   USART1 驱动（PA9 = TX / PA10 = RX，接板载 CH340C）
  * @author  DSH
  * @date    2026-12-08
  *          - 波特率默认 115200-8-N-1
  *          - 提供 printf / scanf 重定向（AC5 / 标准库；开 MicroLIB 也能编）
  *          - 发送为阻塞式，接收为非阻塞轮询
  *
  * 硬件依赖（探索者 V3）：
  *   PA9  -> USART1_TX -> P10 跳线 -> CH340C 的 RXD -> USB Type-C
  *   PA10 <- USART1_RX <- P10 跳线 <- CH340C 的 TXD
  *   !! P10 必须插上跳线帽，否则串口与 CH340 断开 !!
  *
  * T012/V1：普通 C 模块，端口/脚号/复用编号与串口配置都在 Usart1.c，
  * 回显开关与 CR 状态为文件内 static；头文件只给默认参数与函数声明。
  ******************************************************************************
  */

#ifndef __USART1_H
#define __USART1_H

#include "stm32f4xx.h"
#include <stdio.h>

/* 默认波特率 */
#define USART1_BAUDRATE   115200U

/* 回显开关的默认值：1 = 上电即回显（scanf 测试用），0 = 不回显
 * 运行中可随时用 Usart1_SetEcho() 切换；串口助手若开了"本地回显"就置 0，否则会重影 */
#define USART1_SCANF_ECHO 1

/* 行输入缓冲上限（Usart1_ReadLine 用） */
#define USART1_LINE_MAX   64U

/* 日志互斥开关：1 = printf / SendString / SendBuf 以整行为单位互斥；0 = 关闭（不引用 RTOS）
 * 多任务同时 printf 时，fputc 逐字符写 DR 会让两行互相穿插；
 * 打开后由内部互斥量在行首取锁、fputc 遇到 '\n' 才释放，一行作为一个原子单位发出。 */
#ifndef USART1_RTOS_LOG_LOCK
#define USART1_RTOS_LOG_LOCK 1
#endif

void    Usart1_Init(uint32_t baudrate);      /* baudrate = 0 时回落到 USART1_BAUDRATE */

/* 创建日志互斥量：调度器启动前调用一次即可，重复调用无副作用；
 * USART1_RTOS_LOG_LOCK = 0 时是空函数 */
void     Usart1_LockInit(void);
/* 取锁等待超时的累计次数：长时间增长说明有 printf 缺少 '\n'（锁没机会释放） */
uint32_t Usart1_GetLockTimeouts(void);
void    Usart1_SendByte(uint8_t byte);
void    Usart1_SendBuf(const uint8_t *buf, uint16_t len);
void    Usart1_SendString(const char *str);
uint8_t Usart1_ReceiveByte(uint8_t *byte);   /* 非阻塞：1 = 取到，0 = 暂无数据 */
uint8_t Usart1_ReceiveByteWait(void);        /* 阻塞：死等一个字节（勿在中断里调用） */
void    Usart1_Flush(void);                  /* 等最后一位真正移出（TC=1） */

/* 回显控制：1 = fgetc/ReadLine 把收到的字符回显回去（\r 自动补 \n） */
void    Usart1_SetEcho(uint8_t enable);
uint8_t Usart1_GetEcho(void);

/* 丢弃当前已收到/正在到达的字符（scanf 解析失败后清残留用，约 5 ms 忙等） */
void    Usart1_Drain(void);

/* 阻塞读一整行：自带回显、退格（0x08/0x7F）、\r 或 \n 结束（回显 CRLF）
 * 返回实际字符数（不含 '\0'）；buf 不足时多余字符丢弃 */
uint16_t Usart1_ReadLine(char *buf, uint16_t size);

#endif /* __USART1_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

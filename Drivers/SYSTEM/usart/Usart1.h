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

/**
 * @brief  初始化 USART1 的 GPIO 与串口参数（8N1）。
 *
 * @param[in]  baudrate  波特率，单位 bit/s；传 0 时回落到 USART1_BAUDRATE
 * @note   会打开 GPIOA 与 USART1 时钟；PA9/PA10 需 P10 跳线帽接通 CH340C。
 */
void    Usart1_Init(uint32_t baudrate);

/**
 * @brief  创建日志行互斥量，供 printf 整行互斥使用。
 *
 * @note   调度器启动前后都可调用，重复调用无副作用；创建失败时退化为不加锁直发。
 *         USART1_RTOS_LOG_LOCK = 0 时是空函数。
 */
void     Usart1_LockInit(void);
/**
 * @brief  读取取锁等待超时的累计次数。
 *
 * @return 累计超时次数，单位次；长时间增长说明有 printf 缺少 '\n'，锁没机会释放
 */
uint32_t Usart1_GetLockTimeouts(void);
/**
 * @brief  向调试串口发送一个字节。
 *
 * @param[in]  byte  待发送字节，取值 0x00..0xFF
 * @note   阻塞等 TXE，单字节约 87 us@115200；printf 内部逐字节调用，不取日志锁。
 */
void    Usart1_SendByte(uint8_t byte);

/**
 * @brief  向调试串口发送一段连续字节。
 *
 * @param[in]  buf  数据首址，NULL 或 len 为 0 时直接返回
 * @param[in]  len  字节数，0 表示不发送
 * @note   整段发送期间持有日志锁，取锁最多等 500 ms；调用方不得在中断里长时间等待。
 */
void    Usart1_SendBuf(const uint8_t *buf, uint16_t len);
/**
 * @brief  发送以 '\0' 结尾的字符串。
 *
 * @param[in]  str  字符串首址，NULL 时直接返回
 * @note   整串持有日志锁，取锁最多等 500 ms。
 */
void    Usart1_SendString(const char *str);
/**
 * @brief  非阻塞读取一个字节。
 *
 * @param[out]  byte  读到时回填字节
 * @return 1 = 读到数据；0 = 暂无数据或 byte 为 NULL
 */
uint8_t Usart1_ReceiveByte(uint8_t *byte);
/**
 * @brief  阻塞等待并读取一个字节。
 *
 * @return 读到的字节，取值 0x00..0xFF
 * @note   死等 RXNE，无数据就停在这里，勿在中断里调用。
 */
uint8_t Usart1_ReceiveByteWait(void);
/**
 * @brief  等待最后一个字节真正移位完成（TC = 1）。
 *
 * @note   复位、掉电或切换下载前调用，避免末字符被截断。
 */
void    Usart1_Flush(void);

/**
 * @brief  设置是否回显收到的字符。
 *
 * @param[in]  enable  1 = fgetc/ReadLine 把收到的字符回显回去（'\r' 自动补 '\n'）；0 = 关闭
 */
void    Usart1_SetEcho(uint8_t enable);
/**
 * @brief  查询当前回显开关。
 *
 * @return 1 = 回显打开；0 = 关闭
 */
uint8_t Usart1_GetEcho(void);

/**
 * @brief  丢弃接收缓冲中已到与在途的字符。
 *
 * @note   scanf 解析失败后清残留用，忙等约 5 ms（200000 次空转），勿在时序敏感处调用。
 */
void    Usart1_Drain(void);

/**
 * @brief  阻塞读一整行到缓冲区，自带回显与退格处理。
 *
 * @param[out]  buf   接收缓冲区，写入以 '\0' 结尾的行
 * @param[in]   size  缓冲区容量（含结尾 '\0'）；0 或 buf 为 NULL 时返回 0
 * @return 实际写入的字符数（不含 '\0'）
 * @note   遇 '\r' 或 '\n' 结束并回显 CRLF；buf 不足时多余字符丢弃。
 */
uint16_t Usart1_ReadLine(char *buf, uint16_t size);

#endif /* __USART1_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

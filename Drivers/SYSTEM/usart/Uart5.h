/**
  ******************************************************************************
  * @file    Uart5.h
  * @brief   UART5 接收驱动（PD2 = RX，9600-8-N-1，仅接收）
  * @author  DSH
  * @date    2026-12-08
  *
  * 用途：接外部设备/模块的串口数据，接收中断 + 1024 字节 FIFO，上层轮询取。
  *       本模块不实现发送（PC12 为原预留用途，本版本不启用 TX）。
  *
  * 硬件（探索者 V3）：
  *   PD2  = UART5_RX  <- 外部模块 TX
  *   PC12 = UART5_TX  -> 预留，本版本不启用
  *
  * T012/V1：普通 C 模块。引脚、串口参数、中断优先级与 FIFO 全部在 Uart5.c，
  * 文件内 static 保存 FIFO 与统计；头文件只给数据类型和接口。
  ******************************************************************************
  */

#ifndef __UART5_H
#define __UART5_H

#ifdef __cplusplus
 extern "C" {
#endif

#include <stdint.h>

/* 默认波特率（与外部模块一致） */
#define UART5_BAUDRATE      9600U

/* FIFO 容量（实际可用 N-1 字节：满/空靠留一个空位区分） */
#define UART5_FIFO_SIZE     1024U

/* 单次读取上限，避免上层一次拷贝过长阻塞中断写入 */
#define UART5_READ_MAX      64U

/* 接收统计（中断里累加，Uart5_GetStats 里在临界区整体拷贝出来） */
typedef struct
{
    uint32_t rx_bytes;      /* 收到的字节总数（含随后因 FIFO 满被丢弃的） */
    uint32_t rx_buffered;   /* 成功写入 FIFO 的字节数 */
    uint32_t drop_full;     /* 因 FIFO 满而丢弃的字节数（丢新保旧） */
    uint32_t err_ore;       /* 溢出错误次数 */
    uint32_t err_fe;        /* 帧错误次数 */
    uint32_t err_ne;        /* 噪声错误次数 */
    uint32_t err_pe;        /* 校验错误次数 */
    uint32_t err_bytes;     /* 出错时读出的字节数（用于核对错误确实被清掉） */
    uint32_t irq_count;     /* 中断进入次数 */
    uint32_t buffered;      /* 当前 FIFO 中可读字节数（取统计那一刻的快照） */
} Uart5_Stats_t;

/* 配置 PD2 为 UART5_RX、启动 9600-8-N-1 接收中断；baudrate 传 0 用默认值。
 * 须在 NVIC_PriorityGroupConfig 之后调用；重复调用会先关中断再重新初始化。 */
void     Uart5_Init(uint32_t baudrate);

/* 从 FIFO 取数据：返回实际取到的字节数（0 表示暂无数据，最多 UART5_READ_MAX）。
 * dst 为 NULL 或 cap 为 0 时返回 0。 */
uint16_t Uart5_Read(uint8_t *dst, uint16_t cap);

/* 取统计快照（临界区内拷贝，buffered 填当前 FIFO 可读字节数）。
 * stats 为 NULL 时直接返回。 */
void     Uart5_GetStats(Uart5_Stats_t *stats);

/* 接收中断服务函数本体，由 User/stm32f4xx_it.c 的 UART5_IRQHandler 调用。 */
void     Uart5_IrqHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* __UART5_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

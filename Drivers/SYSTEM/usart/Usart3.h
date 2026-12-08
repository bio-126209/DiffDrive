/**
  ******************************************************************************
  * @file    Usart3.h
  * @brief   USART3 收发驱动：RX 循环 DMA + 软件 FIFO，TX 非阻塞 TXE 中断（T021/V1）
  * @author  DSH
  * @date    2026-12-08
  *
  * 硬件（探索者 V3 / STM32F407）：
  *   PB10 = USART3_TX -> ESP-01S RXD（AF7）
  *   PB11 = USART3_RX <- ESP-01S TXD（AF7，内部上拉）
  *   串口参数：115200 - 8 - N - 1，无硬件流控（ESP-01S 只有 TX/RX 两线）
  *   RX 通道：DMA1_Stream1 / Channel4，外设->内存、字节宽度、内存自增、循环模式
  *   中断：DMA1_Stream1（HT/TC/TE/DME/FE）+ USART3（IDLE/ERR/TXE），抢占 6、子优先级 0
  *   板上 P2 的 RS232 侧不参与：必须从 P2/跳线区的 MCU TTL 端引出，
  *   经 SP3232 会变成 ±12 V 且逻辑反相，不能接 ESP-01S。
  *
  * 数据通路（收）：
  *   USART3 -> s_rx_dma_buf[USART3_DMA_BUF_SIZE]（循环）
  *          -> HT/TC/IDLE 中断按 NDTR 算出新增跨度 -> CircleBuffer[USART3_FIFO_SIZE]
  *          -> Usart3_Read()（任务侧，单次最多 USART3_READ_MAX 字节）-> AT 解析
  *
  * 数据通路（发）：
  *   Usart3_Write()（任务侧，短临界区拷贝进 s_tx_buf）-> 打开 TXEIE
  *          -> USART3 中断逐字节写 DR -> 缓冲空时关闭 TXEIE（不产生空转中断）
  *
  * 线程模型：
  *   - 收：生产者只有中断。DMA1_Stream1 与 USART3 两个 ISR 同抢占/子优先级，
  *     不会互相嵌套；"已消费位置" s_rx_pos 因此不需要额外保护。
  *   - 发：生产者是任务（Usart3_Write 内 PRIMASK 短临界区），消费者是 USART3 中断；
  *     消费者不需要保护，任务侧只碰 head/used。
  *   - 本文件不依赖 FreeRTOS / APP / ESP 协议层。需要唤醒任务时由上层的中断包装完成：
  *     Usart3_IrqHandler() 返回非 0 即表示"有新字节进入 FIFO"。
  *
  * 已知限制（与 Usart6 相同）：NDTR 只反映当前写指针，若一整圈
  *   （512 B @115200 8N1 约 44.4 ms）内两个中断都没被服务，这段数据会被覆盖且不可检测；
  *   正常 20 ms 轮询 + 2048 B FIFO（约 177 ms 余量）下不会发生。
  *
  * 与 Usart6 的差异（T021 明确要求）：
  *   STM32F407 没有 USART ICR 寄存器（0x20 偏移为保留地址，写它不清任何标志）。
  *   本驱动只用"读 SR 再读 DR"清除 ORE/FE/NE/PE 与 IDLECF，不复制 Usart6.c 里的
  *   伪 ICR 写法和 USART6_BASE + 0x20 的地址。
  ******************************************************************************
  */

#ifndef __USART3_H
#define __USART3_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 默认参数：改这里即可整体切换 ---------------------------------------------- */
#define USART3_BAUDRATE                 115200U  /* 8N1，ESP-01S 出厂默认 */
#define USART3_DMA_BUF_SIZE             512U     /* 循环 DMA 缓冲，115200 下约 44.4 ms 一圈 */
#define USART3_FIFO_SIZE                2048U    /* 软件 FIFO，可用 2047 字节，约 177 ms 余量 */
#define USART3_READ_MAX                 128U     /* 任务侧单次最多取走多少字节（短临界区） */
#define USART3_TX_BUF_SIZE              512U     /* 发送环缓冲；单条 AT 命令 < 256 B，留余量 */

/**
  * @brief  收发统计与可观察量（全部 uint32，Keil Watch 可直接展开）
  * @note   中断里累加；Usart3_GetStats() 在临界区内整体拷贝，保证同一时刻的快照。
  */
typedef struct
{
    uint32_t dma_bytes;      /* 从 DMA 缓冲搬出的字节数（累计） */
    uint32_t fifo_bytes;     /* 实际写进 FIFO 的字节数（累计） */
    uint32_t drop_full;      /* FIFO 满导致丢弃的字节数（应为 0） */
    uint32_t ev_ht;          /* DMA 半满事件次数 */
    uint32_t ev_tc;          /* DMA 全满事件次数 */
    uint32_t ev_idle;        /* 总线空闲事件次数（IDLE 来自 DMA 跨度，不是报文边界） */
    uint32_t ev_idle_busy;   /* IDLE 时 RXNE 仍置位、为避免与 DMA 抢字节而延后清标志的次数 */
    uint32_t err_ore;        /* USART 溢出错误（ORE） */
    uint32_t err_fe;         /* 帧错误 */
    uint32_t err_ne;         /* 噪声错误 */
    uint32_t err_pe;         /* 校验错误（8N1 下不应出现） */
    uint32_t dma_te;         /* DMA 传输错误（已自动重启） */
    uint32_t dma_dme;        /* DMA 直接模式错误 */
    uint32_t dma_fe;         /* DMA FIFO 错误（非 FIFO 模式不应出现） */
    uint32_t dma_restart;    /* DMA 重启次数 */
    uint32_t tx_bytes;       /* 已送进 DR 的发送字节数（累计） */
    uint32_t tx_irq;         /* TXE 中断次数 */
    uint32_t tx_drop;        /* 因发送缓冲不足被拒的字节数（调用方看到的短写） */
    uint32_t buffered;       /* 当前 FIFO 中待读字节数 */
    uint32_t tx_pending;     /* 当前发送缓冲中待发字节数 */
} Usart3_Stats_t;

/* 可观察量：定义在 Usart3.c，供 Keil Watch 直接展开，无需调用接口 ---------- */
extern Usart3_Stats_t g_usart3_stats;

/**
  * @brief  初始化 USART3 + DMA1_Stream1 + NVIC（收发双向）
  * @param[in] baudrate 波特率，0 表示用 USART3_BAUDRATE
  * @note   依赖 NVIC 分组为 NVIC_PriorityGroup_4（main.c 已设置）；
  *         必须在任务创建之前调用（中断随时可能到来，FIFO 与统计已就绪）。
  *         初始化顺序：先关中断/停 DMA -> 清 FIFO 与游标 -> 配 GPIO/USART/DMA
  *         -> 开 DMA 与 USART -> 最后才打开 IDLEIE/EIE，避免配置期间产生误中断。
  */
void Usart3_Init(uint32_t baudrate);

/**
  * @brief  驱动是否已初始化完成
  * @retval 1 已初始化；0 未初始化（此时 Read/Write 均返回 0）
  */
uint8_t Usart3_IsReady(void);

/**
  * @brief  从接收 FIFO 取数据（任务上下文）
  * @param[out] dst 目标缓冲
  * @param[in] cap 目标容量
  * @retval 实际取到的字节数，0 ~ min(cap, USART3_READ_MAX)
  * @note   内部用 PRIMASK 短临界区保护，可与中断写入并发安全调用。
  */
uint16_t Usart3_Read(uint8_t *dst, uint16_t cap);

/**
  * @brief  非阻塞发送：把数据整体拷进发送环缓冲，返回前立即打开 TXEIE 由中断发出
  * @param[in] src 数据源
  * @param[in] len 期望发送的字节数
  * @retval 实际接受的字节数（0 ~ len）；< len 即空间不足，调用方须按短写处理
  * @note   本函数不等待发送完成、不阻塞、不关全局中断（只有一次 PRIMASK 短临界区）。
  *         "同一时刻只允许一条命令在途"是 ESP 事务层（ESP01S）的约定，不在驱动里做。
  */
uint16_t Usart3_Write(const uint8_t *src, uint16_t len);

/**
  * @brief  发送缓冲中尚未送进 DR 的字节数
  * @retval 0 表示硬件已取完缓冲内容（不保证最后一位已经移出，移出用 USART_FLAG_TC 判断）
  */
uint16_t Usart3_TxPending(void);

/**
  * @brief  读取统计快照（临界区内整体拷贝）
  */
void Usart3_GetStats(Usart3_Stats_t *stats);

/**
  * @brief  统计清零（与中断写入互斥）；不清 FIFO 中已有的数据
  */
void Usart3_ResetStats(void);

/**
  * @brief  中断服务统一入口（DMA1_Stream1 与 USART3 两个向量都调用它）
  * @retval 非 0 表示本次有新字节写入 FIFO，上层可据此唤醒网络任务
  * @note   只做：清标志、计数、按 NDTR 搬运、必要时重启 DMA、推进发送一个字节；
  *         不解析、不 printf、不调用任何 RTOS API。
  */
uint32_t Usart3_IrqHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* __USART3_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

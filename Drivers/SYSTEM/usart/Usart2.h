/**
  ******************************************************************************
  * @file    Usart2.h
  * @brief   USART2 驱动层：RK3588 上位机底盘控制链路（PA2=TX / PA3=RX）
  * @author  DSH
  * @date    2026-12-08
  *
  * @note    1) 接收：RXNE 字节中断，每个字节在中断里记 DWT->CYCCNT 并与字节
  *             一起写入 FIFO（硬约束 3：500 ms 超时必须从字节实际到达时刻算）。
  *             不用 DMA 循环接收——DMA 只能给出块级时间，拿不到逐字节到达时刻。
  *          2) 发送：DMA1 Stream6 / Channel4，固定帧槽 + 非阻塞投递。
  *             80 B 在 115200 下要 6.9 ms，阻塞发送会吃掉 10 ms 控制拍
  *             （硬约束 4）。中断里只搬字节，不解析、不组包、不 printf。
  *          3) 本驱动不做任何协议解析，帧头/长度/CRC 全在 app_Link.c。
  ******************************************************************************
  */

#ifndef __USART2_H
#define __USART2_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* --------------------------------------------------------------------------- */
/* 容量与默认参数                                                               */
/* --------------------------------------------------------------------------- */

#define USART2_BAUDRATE             115200U

/* FIFO 存的是记录（1 B 数据 + 4 B CYCCNT），不是裸字节，
 * 所以按"记录条数"配置，实际字节容量由 app_LinkCfg.h 换算后传入。 */
#define USART2_FIFO_RECORDS         512U
#define USART2_FIFO_STORAGE         (USART2_FIFO_RECORDS * 5U)

#define USART2_TX_SLOT_NUM          4U      /* 与 LINK_TX_SLOT_NUM 对应 */
#define USART2_TX_SLOT_BYTES        96U

/* 发送优先级：ACK 抢在反馈前面。DMA 正在发的帧不会被打断，
 * 只是在"下一帧选谁"时高优先级先出队。 */
#define USART2_TX_PRIO_HIGH         0U      /* ACK */
#define USART2_TX_PRIO_LOW          1U      /* FEEDBACK */

/* --------------------------------------------------------------------------- */
/* 统计（非 static，Watch 可直接展开）                                           */
/* --------------------------------------------------------------------------- */

typedef struct
{
    uint32_t rx_bytes;          /* 收到的字节总数 */
    uint32_t rx_drop_full;      /* FIFO 满丢弃的字节数（溢出证据） */
    uint32_t err_ore;           /* 溢出错误 */
    uint32_t err_fe;            /* 帧错误 */
    uint32_t err_ne;            /* 噪声错误 */
    uint32_t err_pe;            /* 校验错误 */
    uint32_t tx_frames;         /* 成功投递到 DMA 的帧数 */
    uint32_t tx_reject_full;    /* 没有空槽被拒的帧数 */
    uint32_t tx_dma_te;         /* DMA 传输错误次数 */
    uint32_t tx_dma_stuck;      /* 关流时 EN 位迟迟不清、放弃本次启动的次数 */
    uint32_t tx_busy;           /* 1 = DMA 正在发送 */
    uint32_t buffered;          /* 当前 FIFO 里的记录条数 */
} Usart2_Stats_t;

extern Usart2_Stats_t g_usart2_stats;

/* --------------------------------------------------------------------------- */
/* 公开接口                                                                     */
/* --------------------------------------------------------------------------- */

/**
  * @brief  初始化 USART2：PA2/PA3、115200 8N1、无流控、RXNE 中断、TX DMA。
  * @param[in] baud  波特率，0 表示用默认 115200
  * @retval 无
  * @note   必须在 Dwt_Init() 之后调用（中断里要读 CYCCNT 打时间戳）。
  *         可重复调用：每次都回到停止态并清空 FIFO。
  */
void     Usart2_Init(uint32_t baud);

/**
  * @brief  查询是否已完成初始化。
  * @retval 1 = 就绪；0 = 未初始化
  */
uint8_t  Usart2_IsReady(void);

/**
  * @brief  非阻塞发送：把整帧交给 DMA，立刻返回。
  * @param[in] buf  帧首地址（调用返回后即可复用，内部已拷贝）
  * @param[in] len  帧长（1..USART2_TX_SLOT_BYTES）
  * @retval 1 = 已入队；0 = 未就绪 / 参数非法 / 没有空槽
  * @note   默认按低优先级（反馈）投递；ACK 用 Usart2_SendAsyncEx()。
  */
uint8_t  Usart2_SendAsync(const uint8_t *buf, uint16_t len);

/**
  * @brief  带优先级的非阻塞发送。
  * @param[in] buf   帧首地址
  * @param[in] len   帧长
  * @param[in] prio  USART2_TX_PRIO_HIGH（ACK）/ USART2_TX_PRIO_LOW（反馈）
  * @retval 1 = 已入队；0 = 拒绝（原因见 g_usart2_stats）
  */
uint8_t  Usart2_SendAsyncEx(const uint8_t *buf, uint16_t len, uint8_t prio);

/**
  * @brief  从 FIFO 取一个字节及其到达时刻。
  * @param[out] b           输出：字节；NULL 时只查询不出队
  * @param[out] arrive_cyc  输出：该字节到达瞬间的 DWT->CYCCNT；可为 NULL
  * @retval 1 = 取到；0 = FIFO 空或未就绪
  * @note   只允许在任务上下文调用（内部用 PRIMASK 临界区）。
  */
uint16_t Usart2_ReadByte(uint8_t *b, uint32_t *arrive_cyc);

/**
  * @brief  读统计副本（临界区内整块拷贝）。
  * @param[out] stats  输出；NULL 时为空操作
  * @retval 无
  */
void     Usart2_GetStats(Usart2_Stats_t *stats);

/**
  * @brief  清统计（不清 FIFO）。
  * @retval 无
  */
void     Usart2_ResetStats(void);

/**
  * @brief  USART2 中断服务（RXNE / 错误），由 USART2_IRQHandler 转交。
  * @retval 1 = 本次取到了新字节；0 = 无新字节
  * @note   中断里只做：读 SR/DR、取 CYCCNT、写 5 字节记录、计数。
  *         不解析、不组包、不 printf（硬约束 4）。
  */
uint32_t Usart2_IrqHandler(void);

/**
  * @brief  DMA1 Stream6（TX）中断服务，由 DMA1_Stream6_IRQHandler 转交。
  * @retval 无
  * @note   TC 后释放槽并启动下一帧；TE/DME/FE 记数并复位 DMA。
  */
void     Usart2_TxDmaIrqHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* __USART2_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

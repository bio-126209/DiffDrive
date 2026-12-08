/**
  ******************************************************************************
  * @file    Usart6.h
  * @brief   USART6 循环 DMA 接收驱动（IMU / YIS 私有协议，T019/V1）
  * @author  DSH
  * @date    2026-12-08
  *
  * 硬件（探索者 V3 / STM32F407）：
  *   PC7 = USART6_RX <- H30 模块 TX（AF8）
  *   PC6 = USART6_TX -> 预留，本版本不初始化（不发配置命令，不改模块参数）
  *   串口参数：460800 - 8 - N - 1（模块侧须一致）
  *   RX 通道：DMA2_Stream1 / Channel5，外设->内存、字节宽度、内存自增、循环模式
  *   中断：DMA2_Stream1（HT/TC/TE/DME/FE）+ USART6（IDLE/ERR），抢占 6、子优先级 0
  *
  * 数据通路：
  *   USART6 -> s_rx_dma_buf[USART6_DMA_BUF_SIZE]（循环）
  *          -> HT/TC/IDLE 中断按 NDTR 算出新增跨度 -> CircleBuffer[USART6_FIFO_SIZE]
  *          -> Usart6_Read()（任务侧，单次最多 USART6_READ_MAX 字节）-> 协议解析
  *
  * 线程模型：
  *   - 生产者只有中断：DMA2_Stream1 与 USART6 两个 ISR 同抢占/子优先级，
  *     不会互相嵌套，因此"已消费位置"无需额外保护
  *   - 消费者是任务：Usart6_Read() 内用 PRIMASK 短临界区做一次内存拷贝
  *   - 本文件不依赖 FreeRTOS / APP / LVGL。需要唤醒任务时由上层的中断包装完成：
  *     Usart6_IrqHandler() 返回非 0 即表示"有新字节进入 FIFO"
  *
  * 已知限制（见 Usart6.c 文件头）：NDTR 只能反映当前写指针，若两次服务之间
  *   DMA 恰好绕满一整圈（512 B @460800 8N1 约 11.1 ms），写指针会回到与上次
  *   相同的值，本驱动按"无新数据"处理，这段数据被覆盖且不可检测。
  ******************************************************************************
  */

#ifndef __USART6_H
#define __USART6_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 默认参数：与 H30 出厂配置一致；改这里即可整体切换 ------------------------ */
#define USART6_BAUDRATE                 460800U  /* 8N1；462.5 kbps 上限 46.08 kB/s */
#define USART6_DMA_BUF_SIZE             512U     /* 循环 DMA 缓冲，满速约 11.11 ms 一圈 */
#define USART6_FIFO_SIZE                2048U    /* 软件 FIFO，可用 2047 字节，约 44.4 ms 余量 */
#define USART6_READ_MAX                 128U     /* 任务侧单次最多取走多少字节（短临界区） */

/**
  * @brief  接收统计与可观察量（全部 uint32，Keil Watch 可直接展开）
  * @note   中断里累加；Usart6_GetStats() 在临界区内整体拷贝，保证同一时刻的快照。
  */
typedef struct
{
    uint32_t dma_bytes;      /* 从 DMA 缓冲搬出的字节数（累计） */
    uint32_t fifo_bytes;     /* 实际写进 FIFO 的字节数（累计） */
    uint32_t drop_full;      /* FIFO 满导致丢弃的字节数（应为 0） */
    uint32_t ev_ht;          /* DMA 半满事件次数 */
    uint32_t ev_tc;          /* DMA 全满事件次数 */
    uint32_t ev_idle;        /* 总线空闲事件次数 */
    uint32_t err_ore;        /* USART 溢出错误（ORE） */
    uint32_t err_fe;         /* 帧错误 */
    uint32_t err_ne;         /* 噪声错误 */
    uint32_t err_pe;         /* 校验错误（8N1 下不应出现） */
    uint32_t err_rxne;       /* RXNE 中断命中次数：DMA 模式下应为 0，非 0 即配置异常 */
    uint32_t dma_te;         /* DMA 传输错误（已自动重启） */
    uint32_t dma_dme;        /* DMA 直接模式错误 */
    uint32_t dma_fe;         /* DMA FIFO 错误（非 FIFO 模式不应出现） */
    uint32_t dma_restart;    /* DMA 重启次数 */
    uint32_t buffered;       /* 当前 FIFO 中待读字节数 */
} Usart6_Stats_t;

/* 可观察量：定义在 Usart6.c，供 Keil Watch 直接展开，无需调用接口 ---------- */
extern Usart6_Stats_t g_usart6_stats;

/**
  * @brief  初始化 USART6 + DMA2_Stream1 + NVIC（只接收，不发送）
  * @param  baudrate 波特率，0 表示用 USART6_BAUDRATE
  * @note   依赖 NVIC 分组为 NVIC_PriorityGroup_4（main.c 已设置）；
  *         必须在任务创建之前调用（中断随时可能到来，FIFO 与统计已就绪）。
  */
void Usart6_Init(uint32_t baudrate);

/**
  * @brief  驱动是否已初始化完成
  * @retval 1 已初始化；0 未初始化（此时 Usart6_Read 返回 0）
  */
uint8_t Usart6_IsReady(void);

/**
  * @brief  从接收 FIFO 取数据（任务上下文）
  * @param  dst 目标缓冲
  * @param  cap 目标容量
  * @retval 实际取到的字节数，0 ~ min(cap, USART6_READ_MAX)
  * @note   内部用 PRIMASK 短临界区保护，可与中断写入并发安全调用；
  *         单次上限 USART6_READ_MAX 是为了让临界区时长可控。
  */
uint16_t Usart6_Read(uint8_t *dst, uint16_t cap);

/**
  * @brief  读取统计快照（临界区内整体拷贝）
  */
void Usart6_GetStats(Usart6_Stats_t *stats);

/**
  * @brief  统计清零（与中断写入互斥）；不清 FIFO 中已有的数据
  */
void Usart6_ResetStats(void);

/**
  * @brief  中断服务统一入口（DMA2_Stream1 与 USART6 两个向量都调用它）
  * @retval 非 0 表示本次有新字节写入 FIFO，上层可据此唤醒解析任务
  * @note   只做：清标志、计数、按 NDTR 搬运、必要时重启 DMA；不解析、不浮点、
  *         不 printf、不调用任何 RTOS API。
  */
uint32_t Usart6_IrqHandler(void);

/**
  * @brief  关闭 USART6 的错误中断（FE/NE/ORE），保留 DMA 事件与 IDLE 中断
  * @param  无
  * @retval 无
  * @note   仅供 T024 阶段 7 的 A/B 对照使用。DMA 接收模式下若接收脚悬空、线缆过长
  *         或对端波特率不匹配，CR3.EIE 会按"每字节一次"连续触发中断；SysTick 优先级
  *         最低，被反复压后即丢 tick，所有基于 tick 的延时被同比拉长。
  *         生产代码不宜盲目使能 EIE，ORE/FE 应并入 DMA 事件处理或按需轮询。
  */
void Usart6_ErrorIrqDisable(void);

/**
  * @brief  关死 USART6 接收链路全部中断（IDLEIE/EIE/DMA 事件/NVIC 两个向量）
  * @param  无
  * @retval 无
  * @note   外设与 DMA 配置保持不变，仅用于 T024 阶段 9 判定 tick 丢失是否来自接收中断。
  */
void Usart6_RxIrqDisableAll(void);

/**
  * @brief  只放开 DMA2_Stream1 事件中断（USART6 向量保持屏蔽），用于中断二分
  * @param  无
  * @retval 无
  */
void Usart6_RxIrqEnableDmaOnly(void);

/**
  * @brief  只放开 USART6 向量（IDLEIE+EIE，DMA 事件与向量屏蔽），用于中断二分
  * @param  无
  * @retval 无
  */
void Usart6_RxIrqEnableUsartOnly(void);

#ifdef __cplusplus
}
#endif

#endif /* __USART6_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

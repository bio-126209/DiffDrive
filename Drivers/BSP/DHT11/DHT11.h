/**
  ******************************************************************************
  * @file    DHT11.h
  * @brief   DHT11 单总线温湿度驱动接口（PG9，TIM6 + EXTI9 非阻塞事务）
  * @author  DSH
  * @date    2026-12-08
  *
  * 实现方式（2026-12-06 重做，对应审查 T026-R01/R02/R03）：
  *   - 起始低电平不靠软件延时：拉低后启动 TIM6 一次性计时，20 ms 到点由
  *     TIM6 中断把 DQ 释放，物理脉宽由硬件保证，与任务调度、抢占无关；
  *   - 40bit 接收不关中断、不挂起调度：PG9 走 EXTI9 双边沿，中断里只记
  *     DWT 时间戳，解析放到任务上下文做；UART/USART 的中断照常响应；
  *   - DHT11_Read() 自身只做“发起 + 轮询 + 解析”，轮询期间通过 SetWaitFn
  *     注册的回调让出 CPU（RTOS 下传 vTaskDelay 包装），不忙等、不抢占。
  *
  * 调用前提（由调用者负责，驱动不代做）：
  *   1) 先初始化 DWT（Dwt_Init），再调 DHT11_Init()；
  *   2) 上电后至少等 1 s 才发起第一次读取；
  *   3) 相邻两次读取间隔大于 2 s（失败后的重试同样遵守）；
  *   4) 单实例，DHT11_Read() 不可重入、不可在中断里调用。
  *
  * 已知限制：
  *   - 读到的是传感器【前一次】测量结果，不是当场转换的新值；
  *   - 一次事务最坏约 20 ms（起始）+ 12 ms（等应答）+ 5 ms（帧）；
  *   - 不初始化/重置 DWT，也不改动系统时钟。
  ******************************************************************************
  */

#ifndef __DHT11_H
#define __DHT11_H

#ifdef __cplusplus
 extern "C" {
#endif

#include <stdint.h>

/* 读取状态：只有 DHT11_STATUS_OK 表示 *out 已被更新，
 * 其余情况一律不改写调用方原有的数据。 */
typedef enum
{
    DHT11_STATUS_OK = 0,        /* 成功：40bit 收齐、校验通过、已解析 */
    DHT11_STATUS_TIMEOUT,       /* 事务超时 / 静默超时：没收满 40bit */
    DHT11_STATUS_CHECKSUM,      /* 40bit 收齐但校验和不符，整帧丢弃 */
    DHT11_STATUS_INVALID_ARG,   /* out 为 NULL */
    DHT11_STATUS_NOT_READY,     /* DWT 未初始化，或上一次事务尚未结束 */
    DHT11_STATUS_PROBE,         /* 起始信号后 12 ms 内没有任何下降沿：模块未接、无供电或已损坏 */
    DHT11_STATUS_BITFLOW        /* 应答正常但 40bit 边沿不足/顺序异常 */
} DHT11_Status_t;

/* 测量结果：定点整数（×10），不依赖浮点 printf。
 *   temperature_x10 = 244  -> 24.4 ℃
 *   temperature_x10 = -101 -> -10.1 ℃
 *   humidity_x10    = 530  -> 53.0 %RH */
typedef struct
{
    int16_t  temperature_x10;
    uint16_t humidity_x10;
} DHT11_Data_t;

/* 诊断快照：只在每次事务结束（成功或失败）时更新一次，读取时不与采样竞争。 */
typedef struct
{
    DHT11_Data_t   last;            /* 最近一次成功结果 */
    uint32_t       ok_count;        /* 成功次数 */
    uint32_t       error_count;     /* 失败次数（含参数/未就绪） */
    DHT11_Status_t last_status;     /* 最近一次读取的返回码 */
    uint8_t        raw[5];          /* 最近一次尝试收到的原始 5 字节（失败时保留已收到部分） */
    uint8_t        raw_len;         /* raw 中的有效字节数 0..5 */
    uint8_t        bit_index;       /* 已解出的位数 0..40 */
    uint8_t        stage;           /* 失败阶段：1 = 12 ms 内无应答下降沿；2 = 位流不完整/应答宽度非法；
                                   3 = 校验失败；4 = 事务超时终止（含完成时刻越过截止），未解析 */
    uint16_t       critical_us_last;/* 本版本不再屏蔽中断，恒为 0（保留字段兼容旧记录） */
    uint16_t       critical_us_max; /* 同上，恒为 0 */
    uint32_t       ack_delay_us;    /* 释放总线 → 应答下降沿 的实测延迟（us）；等于 DHT11_ACK_WAIT_US 表示没等到 */
    uint32_t       start_low_us;    /* 起始低电平的硬件实测时长（us），在释放瞬间由 TIM6 中断记录 */
    uint16_t       frame_us;        /* 从拉低到收到最后一个边沿的实测时长（us） */
    uint16_t       ack_low_us;      /* 应答低电平宽度（us，标准 80） */
    uint16_t       ack_high_us;     /* 应答高电平宽度（us，标准 80） */
    uint8_t        fall_count;      /* 本次捕获的下降沿数：41 = 末位为 1，42 = 末位为 0 */
    uint8_t        rise_count;      /* 本次捕获的上升沿数 */
    uint16_t       tim_per_us;      /* TIM6 分频后每 us 的计数：正确值应为 1（诊断用） */
} DHT11_Stats_t;

/* 轮询等待函数原型：ms 为需要让出 CPU 的毫秒数（实现里通常直接 vTaskDelay）。 */
typedef void (*Dht11_WaitMsFn_t)(uint32_t ms);

/* 配置 PG9 + EXTI9 + TIM6；可重复调用，不采样、不打印、不动共享 DWT。 */
void           DHT11_Init(void);

/**
  * @brief  注册事务轮询期间的让出函数，替掉内部 DWT 忙等。
  *
  * @note   RTOS 下传入 vTaskDelay 的包装即可；传 NULL 恢复忙等（仅裸机调试用）。
  *         只影响 DHT11_Read() 的轮询间隔，不影响任何硬件时序。
  *
  * @param  fn  等待函数，NULL 表示恢复内部忙等
  *
  * @retval 无
  */
void           DHT11_SetWaitFn(Dht11_WaitMsFn_t fn);

/* 读取一帧：发起事务 → 让出 CPU 轮询 → 解析。有界等待（60 ms），失败时不改写 *out。 */
DHT11_Status_t DHT11_Read(DHT11_Data_t *out);

/* 读取诊断快照；stats 为空时为空操作。 */
void           DHT11_GetStats(DHT11_Stats_t *stats);

/**
  * @brief  总线电气自检：释放后回读电平、主动拉低后回读电平，用于上电诊断。
  *
  * @note   只做电平回读，不发起 DHT11 协议交互，不改变统计；调用前必须先
  *         `DHT11_Init()`。`high_level == 0` 说明总线被外部拉死；
  *         `high_level == 1 且 low_level == 0` 说明引脚电气通路正常。
  *
  * @param  low_level   输出：主动拉低期间读回的电平，0 = 被拉低，1 = 仍为高
  * @param  high_level  输出：释放期间读回的电平，1 = 上拉正常，0 = 被外部拉死
  *
  * @retval 1 = 电气正常；0 = 异常
  */
uint8_t        DHT11_BusSelfTest(uint8_t *low_level, uint8_t *high_level);

/**
  * @brief  EXTI9_5 中断入口，由 stm32f4xx_it.c 的 EXTI9_5_IRQHandler 调用。
  * @param  无
  * @retval 无
  */
void           DHT11_ExtiIrqHandler(void);

/**
  * @brief  TIM6 中断入口，由 stm32f4xx_it.c 的 TIM6_DAC_IRQHandler 调用。
  * @param  无
  * @retval 无
  */
void           DHT11_TimIrqHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* __DHT11_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

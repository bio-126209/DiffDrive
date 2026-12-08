/**
 ******************************************************************************
 * @file    Dwt.h
 * @brief   DWT(Data Watchpoint and Trace) 周期计数器延时驱动
 * @author  DSH
 * @date    2026-12-08
 *          - 用 Cortex-M4 内核的 DWT->CYCCNT，不占用任何定时器外设
 *          - 微秒级、忙等精度；全程不加中断、不关中断
 *          - 计数器 32 位，@168 MHz 约 25.6 s 回绕；驱动内部按
 *            0x40000000 周期分块比较，回绕安全
 *
 * 用途分工：
 *      Dwt.c      -> 微秒/亚毫秒级精确延时、周期测量、性能打点
 *      SysTick.c  -> 1 ms 系统节拍、毫秒级延时（后续任务调度用）
 *
 * 用法：
 *      Dwt_Init();
 *      Dwt_DelayUs(10U);       // 10 us
 *      Dwt_DelayMs(500U);      // 500 ms
 *
 * 注意：
 *      1. DWT 依赖 CoreDebug 的 TRCENA 位，Dwt_Init() 里已打开；
 *      2. 调试器停止内核时 CYCCNT 也停，所以只能在运行时计时；
 *      3. 上电后 SystemCoreClock 必须是真实主频，否则 us 会按比例偏。
 ******************************************************************************
 */

#ifndef __DWT_H
#define __DWT_H

#include "stm32f4xx.h"

/* 单次忙等的最大周期数：0x40000000 = 2^30，@168 MHz 约 6.4 s。
 * 可在工程 Define 里覆盖（如需要更长单次等待就调大，但不要超过 0x7FFFFFFF）。 */
#ifndef DWT_DELAY_MAX_CYCLES
#define DWT_DELAY_MAX_CYCLES    0x40000000U
#endif

/* Exported functions --------------------------------------------------------*/

/* 使能 DWT 周期计数器（可重复调用，重复调用会清零计数器） */
void     Dwt_Init(void);

/* 是否已初始化（1 = 已初始化） */
uint8_t  Dwt_IsReady(void);

/* 读取当前周期计数值（32 位，会回绕；用无符号差值算经过的周期） */
uint32_t Dwt_GetCycles(void);

/* 当前计数值换算成 us（32 位，约 25.6 s 回绕一次 @168 MHz） */
uint32_t Dwt_GetUs(void);

/* 把周期数换算成 us */
uint32_t Dwt_CyclesToUs(uint32_t cycles);

/* 忙等指定周期数（自动分块，支持大于 2^30 的周期数） */
void     Dwt_DelayCycles(uint32_t cycles);

/* 忙等微秒 */
void     Dwt_DelayUs(uint32_t us);

/* 忙等毫秒（内部按 us 分块，支持大数值） */
void     Dwt_DelayMs(uint32_t ms);

/* Exported macros -----------------------------------------------------------
 * 函数式宏：参数自动转 uint32_t，写法上不用再强转。
 *   DWT_DELAY_MS(500);           延时 500 ms（忙等，不释放 CPU）
 *   DWT_DELAY_US(20);            延时 20 us
 *   DWT_DELAY_CYCLES(168000);    延时 168000 个内核周期（@168 MHz = 1 ms）
 *   DWT_GET_CYCLES()             读当前周期计数
 *   DWT_GET_US()                 读上电至今 us（32 位，约 25.6 s 回绕）
 *   DWT_CYCLES_TO_US(c)          周期数换算 us
 * ------------------------------------------------------------------------- */
#define DWT_DELAY_MS(ms)        Dwt_DelayMs((uint32_t)(ms))
#define DWT_DELAY_US(us)        Dwt_DelayUs((uint32_t)(us))
#define DWT_DELAY_CYCLES(c)     Dwt_DelayCycles((uint32_t)(c))
#define DWT_GET_CYCLES()        Dwt_GetCycles()
#define DWT_GET_US()            Dwt_GetUs()
#define DWT_CYCLES_TO_US(c)     Dwt_CyclesToUs((uint32_t)(c))

/* 兼容 ALIENTEK 习惯的短名字（仅本模块用，别和 SysTick.h 的同名宏混用） */
#define dwt_delay_ms(ms)        Dwt_DelayMs((uint32_t)(ms))
#define dwt_delay_us(us)        Dwt_DelayUs((uint32_t)(us))

#endif /* __DWT_H */

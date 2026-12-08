/**
 ******************************************************************************
 * @file    SysTick.h
 * @brief   SysTick 1 ms 系统节拍 + 毫秒级延时驱动
 * @author  DSH
 * @date    2026-12-08
 *          - 用 Cortex-M4 内核自带的 SysTick，不占用任何定时器外设
 *          - 1 ms 中断节拍，提供 SysTick_GetTick()/SysTick_GetMs()
 *          - 毫秒延时基于节拍轮询（不关中断、不阻塞中断）
 *
 * 用途分工：
 *      SysTick.c  -> 系统节拍、毫秒延时（后续任务调度/超时判断用）
 *      Dwt.c      -> 微秒/亚毫秒级精确延时（SysTick 分辨率只有 1 ms，微秒请用 Dwt_DelayUs）
 *
 * 中断挂接（遵守 PROJECT.md 6.8：中断统一放 User/stm32f4xx_it.c）：
 *      User/stm32f4xx_it.c 里
 *          void SysTick_Handler(void) { SysTick_ISR(); }
 *      本驱动不自己定义 SysTick_Handler，避免链接期重复符号。
 *
 * 注意：
 *      SysTick_Config() 由 core_cm4.h 提供，重装载值 = SystemCoreClock/1000，
 *      @168 MHz 为 168000（< 2^24，合法）。SystemCoreClock 必须是真实主频。
 ******************************************************************************
 */

#ifndef __SYSTICK_H
#define __SYSTICK_H

#include "stm32f4xx.h"

/* 节拍频率：1 kHz = 1 ms 一 tick */
#define SYSTICK_TICK_HZ     1000U

/* 微秒延时的单次分块上限（余数部分 < 1 ms，靠 SysTick->VAL 精确等待） */
#define SYSTICK_US_PER_MS   1000U

/* Exported functions --------------------------------------------------------*/

/* 配置 SysTick 为 1 ms 中断节拍并启动（会清零已累计的节拍） */
void     SysTick_Init(void);

/* 读取自 SysTick_Init() 起累计的节拍数（单位 1/SYSTICK_TICK_HZ 秒） */
uint32_t SysTick_GetTick(void);

/* 读取自 SysTick_Init() 起经过的毫秒数（= tick，因为 1 tick = 1 ms） */
uint32_t SysTick_GetMs(void);

/* 毫秒级阻塞延时（基于节拍轮询，不关中断） */
void     SysTick_DelayMs(uint32_t ms);

/* 微秒级阻塞延时（>=1 ms 的部分走节拍，余数用 SysTick->VAL 精确等待） */
void     SysTick_DelayUs(uint32_t us);

/* 把节拍计数清零（不影响 SysTick 运行） */
void     SysTick_Reset(void);

/* 节拍中断服务内容：在 User/stm32f4xx_it.c 的 SysTick_Handler 里调用 */
void     SysTick_ISR(void);

/* Exported macros -----------------------------------------------------------
 * 函数式宏：参数自动转 uint32_t，写法上不用再强转，也不会因负数隐式转换炸掉。
 *   SYSTICK_DELAY_MS(500);        延时 500 ms
 *   SYSTICK_DELAY_US(20);         延时 20 us
 *   SYSTICK_GET_MS()              上电至今毫秒数
 *   SYSTICK_GET_TICK()            上电至今节拍数
 * ------------------------------------------------------------------------- */
#define SYSTICK_DELAY_MS(ms)    SysTick_DelayMs((uint32_t)(ms))
#define SYSTICK_DELAY_US(us)    SysTick_DelayUs((uint32_t)(us))
#define SYSTICK_GET_MS()        SysTick_GetMs()
#define SYSTICK_GET_TICK()      SysTick_GetTick()
#define SYSTICK_RESET()         SysTick_Reset()

/* 兼容 ALIENTEK 习惯的短名字（仅本模块用，别和 Dwt.h 的同名宏混用） */
#define systick_delay_ms(ms)    SysTick_DelayMs((uint32_t)(ms))
#define systick_delay_us(us)    SysTick_DelayUs((uint32_t)(us))

#endif /* __SYSTICK_H */

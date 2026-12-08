/**
  ******************************************************************************
  * @file    app_Led.h
  * @brief   双灯应用任务（红 500 ms / 绿 200 ms，互斥切换）
  * @author  DSH
  * @date    2026-12-08
  *
  * 职责：
  *   只创建并持有两个 LED 任务；不初始化硬件（App_Bsp_Init 负责）、不启动调度器
  *   （main 负责）、不碰寄存器（只用 Led1/Led2 接口）。
  *
  * 互斥规则（联调 4.1 E.5/E.6）：
  *   红任务每次：Led2_Off() → Led1_Toggle()
  *   绿任务每次：Led1_Off() → Led2_Toggle()
  *   两步整体在 taskENTER_CRITICAL()/taskEXIT_CRITICAL() 内，等待在临界区外，
  *   因此任意时刻至多一颗可控灯亮；500/200 ms 是动作触发周期，不是亮灯时长。
  *
  * 周期实现：xTaskDelayUntil + pdMS_TO_TICKS —— 固定时间表，误差不累积，
  *   1000 ms 时两任务必然同刻到期（对应 4.1 F 的观察场景）。
  ******************************************************************************
  */

#ifndef __APP_LED_H
#define __APP_LED_H

#ifdef __cplusplus
extern "C" {
#endif

#include "FreeRTOS.h"
#include "task.h"

#include <stdint.h>

/* 任务参数（对外可见，便于与联调 4.1 核对；改这些值等于改验收条件） */
#define APP_LED_RED_PERIOD_MS       500U
#define APP_LED_GREEN_PERIOD_MS     200U
#define APP_LED_TASK_STACK_WORDS    256U    /* 字（4 字节/字）= 1024 字节 */
#define APP_LED_TASK_PRIORITY       1U

/* 隔离测试（T024/V1）专用参数 -------------------------------------------------
 * 只在 APP_TIMING_TEST_ENABLE != 0 时生效：该配置下 App_Led_Create() 不被调用，
 * 改由 App_Led_TimingTestCreate() 建一个任务，只翻转 PF9(DS0)，周期取下面的值。
 * 优先级与栈沿用上面的 APP_LED_TASK_PRIORITY / APP_LED_TASK_STACK_WORDS，
 * 不提高优先级、不加栈。10 ms ↔ 1000 Hz tick 下正好 10 tick，无取整误差。 */
#define APP_LED_TIMING_TEST_PERIOD_MS   10U
#define APP_LED_TIMING_TEST_TASK_NAME   "TST"

/**
  * @brief  创建红、绿两个 LED 任务。
  * @note   调用前必须已完成 App_Bsp_Init()（两灯已配置且熄灭），且不得已启动调度器。
  *         创建成功时两个句柄非 NULL；失败时不删除已建任务、句柄与返回码原样保留，
  *         由调用方决定是否启动调度器（APP.c 会记录故障并返回非 pdPASS）。
  * @retval pdPASS                    两项都创建成功
  * @retval errCOULD_NOT_ALLOCATE_…   失败（返回实际错误码）
  */
BaseType_t App_Led_Create(void);

/**
  * @brief  创建隔离测试用的单 GPIO 翻转任务（仅 APP_TIMING_TEST_ENABLE != 0 时存在）。
  * @note   只建一个用户任务：10 ms 周期翻转 PF9（DS0 红灯），复用红灯句柄
  *         g_app_led_red_task 与动作计数 g_app_led_red_count，优先级 1。
  *         不建绿灯任务（g_app_led_green_task 保持 NULL，App_Bsp_Init 已把 PF10 钉在灭电平）；
  *         不建日志/电机/屏幕/GUI/IMU/网络/遥测任务。等待用 vTaskDelayUntil，
  *         不使用 DWT 忙等，不调整时钟、SysTick 与任何任务优先级。
  *         正常配置（开关为 0）下不创建该任务，原双灯行为不变。
  * @retval pdPASS                    创建成功
  * @retval errCOULD_NOT_ALLOCATE_…   失败（同时写入 g_app_led_red_create_ret）
  */
BaseType_t App_Led_TimingTestCreate(void);

/**
  * @brief  阶段 3：启动 TIM14 更新中断，由硬件定时器定拍翻转 PF9（仅开关 == 3 时存在）。
  * @note   84 MHz 定时器时钟 / (PSC+1 = 8400) / (ARR+1 = 100) = 100 Hz = 10 ms。
  *         中断里只做四件事：清标志、Led1_Toggle()、两个计数自增、DWT 周期差求 min/max；
  *         不调用任何 FreeRTOS API、不打印、不延时，因此不会被任务抢占拖慢，只受中断
  *         延迟（毫秒级以下）影响。调度器启动前调用安全。
  *         调用前 PF9 必须已由 Led1_Init() 配成推挽输出（App_Bsp_Init 已完成）。
  *         本函数不创建任务：运行时用户任务只有 GUI 任务 + Idle。
  * @retval 无
  */
void App_Led_TimingIrqStart(void);

/* 可观察量（定义在 app_Led.c，供 Keil Watch / 调试读取） ------------------- */
extern TaskHandle_t      g_app_led_red_task;          /* 红任务句柄 */
extern TaskHandle_t      g_app_led_green_task;        /* 绿任务句柄 */
extern volatile int32_t  g_app_led_red_create_ret;    /* 红任务 xTaskCreate 返回码 */
extern volatile int32_t  g_app_led_green_create_ret;  /* 绿任务 xTaskCreate 返回码 */
extern volatile uint32_t g_app_led_red_count;         /* 红任务动作次数（约每 500 ms +1） */
extern volatile uint32_t g_app_led_green_count;       /* 绿任务动作次数（约每 200 ms +1） */

/* 隔离测试观测（T024/V1）：只由测试任务在每次唤醒后更新，供 Keil Watch 读取，
 * 不参与定拍、不打印。1000 Hz 下 delta 正常恒为 10；min/max 用来看有没有被拖长。 */
extern volatile uint32_t g_app_led_timing_tick_delta;      /* 最近一次相邻唤醒的 tick 差 */
extern volatile uint32_t g_app_led_timing_tick_delta_min;  /* 上述差值的最小值（初值 0xFFFFFFFF） */
extern volatile uint32_t g_app_led_timing_tick_delta_max;  /* 上述差值的最大值 */

/* 阶段 3 观测（T024）：TIM14 中断里用 DWT 周期差算出的实际周期（µs），供屏显 / Watch 读取。
 * 只由中断写、只读展示；正常配置与阶段 1/2 下保持初值，不影响任何业务逻辑。 */
extern volatile uint32_t g_app_led_irq_period_us;      /* 最近一次中断周期（µs，标称 10000） */
extern volatile uint32_t g_app_led_irq_period_min_us;  /* 周期最小值（初值 0xFFFFFFFF） */
extern volatile uint32_t g_app_led_irq_period_max_us;  /* 周期最大值 */
extern volatile uint32_t g_app_led_irq_count;          /* 中断累计次数 */

#ifdef __cplusplus
}
#endif

#endif /* __APP_LED_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

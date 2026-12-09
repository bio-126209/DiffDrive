/**
  ******************************************************************************
  * @file    app_Wdg.h
  * @brief   独立看门狗（IWDG）：任务级心跳汇总 + 条件喂狗
  * @author  DSH
  * @date    2026-12-08
  *
  * 定位：
  *   本模块不判断业务对错，只回答一个问题——**关键任务是否还在跑**。
  *   慢节拍或事件驱动的任务（遥测 1 s、DHT11 5 s、日志按行）不纳入监视：
  *   2 s 的窗口容不下它们的自然间隔，纳进来只会产生误复位。
  *
  * 喂狗条件（两条同时成立才重装计数器）：
  *   1) g_app_fault == APP_FAULT_NONE。故障停机后不再喂狗，让硬件在 2 s 内
  *      自行复位；这一点取代了 app_Tasks 里"关中断原地等待"的永久停机行为。
  *   2) 被监视的每个任务在最近一轮里都调用过 App_Wdg_CheckIn()。任一任务卡死，
  *      任一任务超过自己的截止时间，本模块就不喂狗，2 s 后复位。
  *
  * 时间基准：
  *   LSI ≈ 32 kHz（datasheet 范围 17~47 kHz），预分频 64 → 计数频率 500 Hz，
  *   重装 1000 → 标称 2000 ms。LSI 偏慢 30% 时实际约 2.9 s，偏快时约 1.4 s；
  *   LSI 偏差只影响超时长度，不影响"卡死必复位"这条结论。
  *
  * 与启动顺序的关系：
  *   IWDG 一旦使能无法关闭，因此 App_Wdg_Init() 必须放在 App_Init() 的最末尾
  *   （所有外设、LVGL、LCD 初始化之后、vTaskStartScheduler() 之前），
  *   避免把几秒的初始化时间算进 2 s 窗口。
  *
  * 调试注意：
  *   内核被调试器 halt 时 IWDG 仍在计数，会在断点处复位。需要单步调试时
  *   在 Keil 的 Debug 设置里勾选 "DBGMCU: DBG_IWDG_STOP"，或临时不调用
  *   App_Wdg_Init()。
  ******************************************************************************
  */

#ifndef __APP_WDG_H
#define __APP_WDG_H

#ifdef __cplusplus
extern "C" {
#endif

#include "FreeRTOS.h"
#include "task.h"

#include <stdint.h>

#include "APP.h"        /* 用 APP_*_ENABLE 推导被监视任务集合，避免两处各写一份 */

/* 被监视任务编号 ------------------------------------------------------------ */

/**
  * @brief  心跳编号。编号同时是 seen 掩码里的位序号，顺序变动会改变位含义，
  *         新增只能追加在 APP_WDG_ID_MAX 之前。
  */
typedef enum
{
    APP_WDG_ID_LED_RED = 0,     /* 红灯任务，500 ms */
    APP_WDG_ID_LED_GREEN,       /* 绿灯任务，200 ms */
    APP_WDG_ID_MOTOR_CTRL,      /* 电机闭环任务，10 ms */
    APP_WDG_ID_LVGL,            /* GUI 任务，5 ms */
    APP_WDG_ID_IMU,             /* IMU 解析任务，20 ms 超时轮询 */
    APP_WDG_ID_NET,             /* ESP-01S 网络任务，20 ms 超时轮询 */
    APP_WDG_ID_GNSS,            /* GNSS 接收任务，10 ms 超时轮询 */
    APP_WDG_ID_MAX
} App_Wdg_Id_t;

/* 参数 ---------------------------------------------------------------------- */

#define APP_WDG_TIMEOUT_MS      2000U   /* 标称超时：500 Hz × 1000 重装值 */
#define APP_WDG_RELOAD          1000U   /* IWDG 重装寄存器值（12 位上限 4095） */
#define APP_WDG_FEED_MS         200U    /* 喂狗任务周期：2 s 窗口内可容忍 9 次失约 */
/* 4：必须高于日志任务（3）。日志任务只要队列非空就一直就绪，网络/遥测每轮都打一行
 * 诊断，队列几乎不会空，优先级 1 的喂狗任务会被永久压制——表现为调度器起来后
 * 2 s 整被 IWDG 复位（日志里只看到 w: run，从未出现喂狗成功）。
 * 与电机任务同为 4，时间片轮转；本任务 200 ms 才醒一次、只做位图比较，开销可忽略。 */
#define APP_WDG_TASK_PRIORITY   4U
#define APP_WDG_TASK_STACK_WORDS 128U   /* 只用约 60 字，留余量 */

/* 被监视集合：按编译开关推导，未创建的任务不要求报到 ------------------------ */

#define APP_WDG_BIT(id)         (1UL << (uint32_t)(id))

/* 不含 LED_RED / LED_GREEN：
 * 1) 红灯任务周期 500 ms，本身就大于 200 ms 喂狗窗口，永远凑不齐；
 * 2) 两颗灯只标示运行状态，属于装饰任务，卡住也不该拖垮整机复位。
 * 保留的都是控制/通信路径上的周期任务，周期均 ≤ 20 ms。 */
#define APP_WDG_EXPECTED_MASK   (APP_WDG_BIT(APP_WDG_ID_MOTOR_CTRL) | \
                                 APP_WDG_BIT(APP_WDG_ID_LVGL) | \
                                 APP_WDG_BIT(APP_WDG_ID_IMU) | \
                                 APP_WDG_BIT(APP_WDG_ID_NET) | \
                                 APP_WDG_BIT(APP_WDG_ID_GNSS))

/* 接口 ---------------------------------------------------------------------- */

/**
  * @brief  配置并使能 IWDG，置"已启动"标志
  *
  * @note   调用点必须是 App_Init() 的最后一步；此后不能再回到长耗时初始化。
  * @note   重复调用无副作用（第二次起直接返回），便于异常路径重入。
  * @retval 无
  */
void App_Wdg_Init(void);

/**
  * @brief  创建喂狗任务（调度器启动前调用）
  *
  * @retval pdPASS 创建成功；其余为 xTaskCreate 的错误码
  */
BaseType_t App_Wdg_Create(void);

/**
  * @brief  任务报到：在任务主循环里每次迭代调用一次
  *
  * @param[in]  id  本任务的心跳编号
  *
  * @note   关中断只覆盖一条读改写，纳秒级；未初始化时直接返回，便于任务先于
  *         App_Wdg_Init() 创建的调试场景。
  * @retval 无
  */
void App_Wdg_CheckIn(App_Wdg_Id_t id);

/* 观察量（Keil Watch / 日志读取） ------------------------------------------- */

uint32_t App_Wdg_GetFeedCount(void);    /* 成功喂狗次数 */
uint32_t App_Wdg_GetMissCount(void);    /* 因心跳不全而放弃喂狗的次数 */
uint32_t App_Wdg_GetSeenMask(void);     /* 当前未超期的任务位图，缺位即卡死任务 */
uint32_t App_Wdg_GetExpectedMask(void); /* 期望报到的位图（编译期决定） */

#ifdef __cplusplus
}
#endif

#endif /* __APP_WDG_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

/**
  ******************************************************************************
  * @file    app_Wdg.c
  * @brief   独立看门狗（IWDG）：心跳汇总与条件喂狗的实现
  * @author  DSH
  * @date    2026-12-08
  *
  * 实现要点：
  *   - 心跳用 32 位掩码表示，报到只做一次"或"，喂狗任务每次成功后清零，
  *     因此一轮窗口里每个任务至少要到场一次，缺一个就不喂；
  *   - 喂狗任务与业务任务同优先级、200 ms 定拍，靠 vTaskDelayUntil 绝对定时，
  *     不会因为某次被抢占而累积偏移；
  *   - 放弃喂狗时只打一条日志（首次），避免在 2 s 倒计时里刷屏把日志队列塞满。
  ******************************************************************************
  */

#include "app_Wdg.h"

#include "stm32f4xx_iwdg.h"

#include "app_Tasks.h"
#include "app_Log.h"

/* 内部状态 ------------------------------------------------------------------ */

static volatile uint32_t s_seen       = 0U;  /* 本轮已报到任务的位图 */
static volatile uint32_t s_feed_count = 0U;  /* 成功重装 IWDG 的次数 */
static volatile uint32_t s_miss_count = 0U;  /* 心跳不全、放弃喂狗的次数 */
static volatile uint8_t  s_started    = 0U;  /* IWDG 已使能 */
static volatile uint8_t  s_miss_logged = 0U; /* 缺位日志只打一次 */

static TaskHandle_t s_task = NULL;           /* 喂狗任务句柄，供调试查看 */

/* 喂狗任务 ------------------------------------------------------------------ */

/**
  * @brief  喂狗任务主体：每 APP_WDG_FEED_MS 检查一轮心跳
  *
  * @param[in]  pv_parameters  未使用
  *
  * @note   故障态（g_app_fault != APP_FAULT_NONE）下直接跳过喂狗，让 IWDG 在
  *         2 s 内复位；这是"故障停机"与"看门狗"合并后的新行为。
  * @retval 无
  */
static void App_WdgTask(void *pv_parameters)
{
    TickType_t last_wake;   /* 绝对定时基准 */
    uint32_t   expected;    /* 期望报到掩码，编译期决定，运行期不变 */
    uint32_t   seen;        /* 本轮快照，避免在临界区里做判断 */
    uint32_t   missing;     /* 缺位的任务掩码，仅用于日志 */

    (void)pv_parameters;

    expected  = APP_WDG_EXPECTED_MASK;
    last_wake = xTaskGetTickCount();

    for (;;)
    {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_WDG_FEED_MS));

        /* 故障态：不再喂狗。app_Tasks 的故障停机路径关中断原地等待，
         * 这里单独判一次，是为了覆盖"故障码已置但停机路径尚未执行完"的短窗口。 */
        if (g_app_fault != APP_FAULT_NONE)
        {
            continue;
        }

        taskENTER_CRITICAL();
        seen = s_seen;
        if ((seen & expected) == expected)
        {
            s_seen = 0U;            /* 全部到齐：开新一轮 */
        }
        taskEXIT_CRITICAL();

        if ((seen & expected) == expected)
        {
            IWDG_ReloadCounter();
            s_feed_count++;
        }
        else
        {
            missing = expected & ~seen;
            s_miss_count++;

            /* 只在首次打印：2 s 倒计时内最多几十次，不打印会看不到现场，
             * 每次都打又会把 256 B 的行队列灌满。 */
            if (s_miss_logged == 0U)
            {
                s_miss_logged = 1U;
                App_Log_Printf("wdg: 任务未报到 mask=0x%08X，停止喂狗\r\n",
                               (unsigned int)missing);
            }
        }
    }
}

/* 公开接口 ------------------------------------------------------------------ */

/**
  * @brief  配置并使能 IWDG
  *
  * @note   LSI 由 IWDG 使能时自动打开，不需要先开 RCC_LSICmd。
  * @note   预分频 64 / 重装 1000 → 标称 2 s；LSI 偏差只改变实际时长。
  * @retval 无
  */
void App_Wdg_Init(void)
{
    if (s_started != 0U)
    {
        return;                     /* 已启动：IWDG 无法关闭，重复配置无意义 */
    }

    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_64);
    IWDG_SetReload(APP_WDG_RELOAD);
    IWDG_ReloadCounter();           /* 先装一次，避免使能瞬间就用完旧计数值 */
    IWDG_Enable();

    s_seen        = 0U;
    s_feed_count  = 0U;
    s_miss_count  = 0U;
    s_miss_logged = 0U;
    s_started     = 1U;
}

/**
  * @brief  创建喂狗任务
  *
  * @note   与其它任务一样在调度器启动前创建，返回 pdPASS 后才启动调度器。
  * @retval pdPASS 成功；其余为 xTaskCreate 错误码
  */
BaseType_t App_Wdg_Create(void)
{
    return xTaskCreate(App_WdgTask,
                       "Wdg",
                       APP_WDG_TASK_STACK_WORDS,
                       (void *)0,
                       APP_WDG_TASK_PRIORITY,
                       &s_task);
}

/**
  * @brief  任务报到：置自己那一位
  *
  * @param[in]  id  心跳编号
  *
  * @note   编号越界直接忽略，防止误传把无关位置起来掩盖卡死。
  * @retval 无
  */
void App_Wdg_CheckIn(App_Wdg_Id_t id)
{
    if ((uint32_t)id >= (uint32_t)APP_WDG_ID_MAX)
    {
        return;
    }

    if (s_started == 0U)
    {
        return;                     /* 未启动：不记录，避免误判为已报到 */
    }

    taskENTER_CRITICAL();
    s_seen |= APP_WDG_BIT(id);
    taskEXIT_CRITICAL();
}

/**
  * @brief  读成功喂狗次数
  * @retval 计数（上电以来）
  */
uint32_t App_Wdg_GetFeedCount(void)
{
    return s_feed_count;
}

/**
  * @brief  读放弃喂狗次数
  * @retval 计数（上电以来）
  */
uint32_t App_Wdg_GetMissCount(void)
{
    return s_miss_count;
}

/**
  * @brief  读本轮已报到掩码
  * @retval 位图；与 App_Wdg_GetExpectedMask() 相与比较即可定位缺位任务
  */
uint32_t App_Wdg_GetSeenMask(void)
{
    return s_seen;
}

/**
  * @brief  读期望报到掩码
  * @retval 编译期决定的位图
  */
uint32_t App_Wdg_GetExpectedMask(void)
{
    return APP_WDG_EXPECTED_MASK;
}

/************************ (C) COPYRIGHT *****END OF FILE****/

/**
  ******************************************************************************
  * @file    app_Wdg.c
  * @brief   独立看门狗（IWDG）：心跳汇总与条件喂狗的实现
  * @author  DSH
  * @date    2026-12-08
  *
  * 实现要点：
  *   - 每个任务报到时只记下自己的 tick（s_last[id]），喂狗任务每 200 ms 用
  *     "now - s_last" 判超期，截止时间按任务周期分档；只要没有任务真的停住
  *     就喂狗，调度抖动（低优先级被挤压）不再触发整机复位；
  *   - 喂狗任务与业务任务同优先级、200 ms 定拍，靠 vTaskDelayUntil 绝对定时，
  *     不会因为某次被抢占而累积偏移；
  *   - 放弃喂狗时只打一条日志（首次），避免在 2 s 倒计时里刷屏把日志队列塞满。
  ******************************************************************************
  */

#include <stdio.h>
#include <stdarg.h>
#include "app_Wdg.h"

#include "stm32f4xx_iwdg.h"

#include "app_Tasks.h"
#include "app_Log.h"


/* 内部状态 ------------------------------------------------------------------ */

static volatile uint32_t s_last[APP_WDG_ID_MAX];  /* 各任务最近一次报到的 tick */
static volatile uint32_t s_feed_count = 0U;  /* 成功重装 IWDG 的次数 */
static volatile uint32_t s_miss_count = 0U;  /* 心跳不全、放弃喂狗的次数 */
static volatile uint8_t  s_started    = 0U;  /* IWDG 已使能 */
static volatile uint8_t  s_miss_logged = 0U; /* 缺位日志只打一次 */

static TaskHandle_t s_task = NULL;           /* 喂狗任务句柄，供调试查看 */

/* 各任务的心跳截止时间（ms）：按任务周期留 10~60 倍余量，
 * 只用来识别"真的停了"，不把调度抖动当故障。 */
static uint32_t Wdg_Deadline(uint32_t id)
{
    switch (id)
    {
        case APP_WDG_ID_MOTOR_CTRL: return 100U;   /* 10 ms 周期 */
        case APP_WDG_ID_LVGL:       return 200U;   /* 5 ms 周期，渲染偶尔超时 */
        case APP_WDG_ID_IMU:        return 200U;   /* 20 ms 轮询 */
        case APP_WDG_ID_NET:        return 600U;   /* AT 交互有百毫秒级阻塞 */
        case APP_WDG_ID_GNSS:       return 600U;   /* 10 ms 轮询，但被 3 级任务挤压 */
        default:                    return 1000U;
    }
}

/* 喂狗任务 ------------------------------------------------------------------ */

/**
  * @brief  喂狗任务主体：每 APP_WDG_FEED_MS 检查一轮心跳
  *
  * @param[in]  pv_parameters  未使用
  *
  * @note   故障态（g_app_fault != APP_FAULT_NONE）下直接跳过喂狗，让 IWDG 在
  *         2 s 内复位；这是"故障停机"与"看门狗"合并后的新行为。
  */
static void App_WdgTask(void *pv_parameters)
{
    TickType_t last_wake;   /* 绝对定时基准 */
    uint32_t   expected;    /* 期望报到掩码，编译期决定，运行期不变 */
    uint32_t   missing;     /* 超期任务掩码，仅用于日志 */
    uint32_t   now;         /* 本轮采样时刻 */
    uint32_t   age;         /* 单个任务的空窗时长 */
    uint32_t   worst;       /* 最长的空窗，便于一眼看出严重程度 */
    uint32_t   id;          /* 遍历用 */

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

        now     = (uint32_t)xTaskGetTickCount();
        missing = 0U;
        worst   = 0U;

        for (id = 0U; id < (uint32_t)APP_WDG_ID_MAX; id++)
        {
            if ((expected & (1UL << id)) == 0U)
            {
                continue;
            }

            age = now - s_last[id];
            if (age > Wdg_Deadline(id))
            {
                missing |= (1UL << id);
                if (age > worst)
                {
                    worst = age;
                }
            }
        }

        if (missing == 0U)
        {
            IWDG_ReloadCounter();
            s_feed_count++;
        }
        else
        {
            s_miss_count++;

            if (s_miss_logged == 0U)
            {
                s_miss_logged = 1U;
                App_Log_Printf("wdg: 任务超期 mask=0x%08X age=%u ms，停止喂狗\r\n",
                               (unsigned int)missing, (unsigned int)worst);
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
  */
void App_Wdg_Init(void)
{
    uint32_t u;

    if (s_started != 0U)
    {
        return;                     /* 已启动：IWDG 无法关闭，重复配置无意义 */
    }

    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_64);
    IWDG_SetReload(APP_WDG_RELOAD);
    IWDG_ReloadCounter();           /* 先装一次，避免使能瞬间就用完旧计数值 */
    IWDG_Enable();

    for (u = 0U; u < (uint32_t)APP_WDG_ID_MAX; u++)
    {
        s_last[u] = 0U;
    }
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

    /* 32 位对齐字写，Cortex-M3 上单指令完成，不会撕裂，无需临界区 */
    s_last[(uint32_t)id] = (uint32_t)xTaskGetTickCount();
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
  * @brief  读当前未超期的任务掩码
  * @retval 位图；与 App_Wdg_GetExpectedMask() 相与比较即可定位超期任务
  */
uint32_t App_Wdg_GetSeenMask(void)
{
    uint32_t now  = (uint32_t)xTaskGetTickCount();
    uint32_t mask = 0U;
    uint32_t i;

    for (i = 0U; i < (uint32_t)APP_WDG_ID_MAX; i++)
    {
        if ((now - s_last[i]) <= Wdg_Deadline(i))
        {
            mask |= (1UL << i);
        }
    }

    return mask;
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

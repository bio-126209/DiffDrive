/**
  ******************************************************************************
  * @file    app_Dht.c
  * @brief   DHT11 单独采集任务实现（阶段 14：只有屏幕 + DHT11 的最小系统）。
  * @author  DSH
  * @date    2026-12-08
  *
  *          任务每 APP_DHT_PERIOD_MS 读一次，成功则更新快照、失败只累计计数，
  *          不打印、不重试、不影响其他任务。驱动内部用 TIM6 硬件计时释放起始
  *          低电平、用 EXTI9 捕获 40 bit，任务只需在轮询点让出 CPU（vTaskDelay）。
  ******************************************************************************
  */

#include <stddef.h>

#include "FreeRTOS.h"
#include "task.h"

#include "app_Dht.h"
#include "DHT11.h"
#include "Dwt.h"

/* ---------------- 可观察量 ---------------- */

TaskHandle_t      g_app_dht_task = NULL;        /**< 采集任务句柄，NULL = 未创建 */
volatile int32_t  g_app_dht_create_ret = 0;     /**< xTaskCreate 返回值，pdPASS(1) = 成功 */
volatile uint32_t g_app_dht_ok_count = 0U;      /**< 采集成功累计次数 */
volatile uint32_t g_app_dht_err_count = 0U;     /**< 采集失败累计次数（含校验错、超时） */
volatile uint8_t  g_app_dht_last_status = 0U;   /**< 最近一次 DHT11 状态码（DHT11_Status_t 取值） */
volatile uint16_t g_app_dht_stack_min = 0U;     /**< 任务栈高水位（字节），越小越紧张 */

/* ---------------- 模块内部状态 ---------------- */

static App_Dht_Sample_t s_sample;              /**< 最近一次成功样本，临界区内整块更新 */
static TickType_t       s_sample_tick;         /**< 该样本的采集时刻（tick），用于算 age_ms */

/**
  * @brief  事务轮询回调：让出 CPU 一个 tick
  * @param[in] ms 需要让出的毫秒数（驱动固定传 1）
  * @note   物理时序已由 TIM6（起始 20 ms）与 EXTI9（边沿捕获）保证，这里只
  *         负责把 CPU 交还给 GUI/电机/Idle，不再忙等、也不挂起调度器
  *         （T026-R01/R03 要求）。
  */
static void App_Dht_WaitMs(uint32_t ms)
{
    if (ms == 0U)
    {
        ms = 1U;
    }

    vTaskDelay(pdMS_TO_TICKS(ms));
}

/**
  * @brief  DHT11 采集任务：周期读、成功入库、失败计数
  * @param[in] pvParameters 未使用
  */
static void App_Dht_Task(void *pvParameters)
{
    DHT11_Data_t data;
    DHT11_Status_t status;
    TickType_t   last;

    (void)pvParameters;

    last = xTaskGetTickCount();                /* 周期基准 */

    for (;;)
    {
        status = DHT11_Read(&data);
        g_app_dht_last_status = (uint8_t)status;

        if (status == DHT11_STATUS_OK)
        {
            taskENTER_CRITICAL();
            s_sample.t_x10 = data.temperature_x10;
            s_sample.h_x10 = data.humidity_x10;
            s_sample.ok    = 1U;
            s_sample_tick  = xTaskGetTickCount();
            g_app_dht_ok_count++;
            taskEXIT_CRITICAL();
        }
        else
        {
            g_app_dht_err_count++;
        }

        g_app_dht_stack_min = (uint16_t)(uxTaskGetStackHighWaterMark(NULL) * (UBaseType_t)sizeof(StackType_t));

        vTaskDelayUntil(&last, pdMS_TO_TICKS(APP_DHT_PERIOD_MS));
    }
}

/**
  * @brief  初始化 DWT 与 DHT11，并注册非阻塞等待回调
  * @note   必须在调度器启动前调用；DWT 由电机任务/本模块共用，重复初始化无害
  */
void App_Dht_Init(void)
{
    s_sample.ok    = 0U;
    s_sample.t_x10 = 0;
    s_sample.h_x10 = 0U;
    s_sample_tick  = 0U;

    if (Dwt_IsReady() == 0U)                   /* 时基只初始化一次，避免清零他人计数 */
    {
        Dwt_Init();
    }

    DHT11_Init();                              /* PG9 开漏 + 上拉 + EXTI9 + TIM6 */
    DHT11_SetWaitFn(App_Dht_WaitMs);           /* 轮询点让出 CPU（物理时序在驱动内） */
}

/**
  * @brief  创建 DHT 采集任务
  * @retval pdPASS 成功；其它值失败（交由 APP 的任务创建错误处理）
  */
BaseType_t App_Dht_Create(void)
{
    BaseType_t ret;

    ret = xTaskCreate(App_Dht_Task,
                      APP_DHT_TASK_NAME,
                      (configSTACK_DEPTH_TYPE)APP_DHT_TASK_STACK_WORDS,
                      NULL,
                      (UBaseType_t)APP_DHT_TASK_PRIORITY,
                      &g_app_dht_task);

    g_app_dht_create_ret = (int32_t)ret;

    return ret;
}

/**
  * @brief  取最近一次成功采集的快照
  * @param[out] out 输出，不可为 NULL
  * @retval 1 = 有有效数据；0 = 从未成功
  */
uint8_t App_Dht_GetLatest(App_Dht_Sample_t *out)
{
    uint8_t ok;

    if (out == NULL)
    {
        return 0U;
    }

    taskENTER_CRITICAL();
    *out = s_sample;
    ok   = s_sample.ok;
    if (ok != 0U)
    {
        out->age_ms = (uint32_t)(xTaskGetTickCount() - s_sample_tick) * (uint32_t)portTICK_PERIOD_MS;
    }
    taskEXIT_CRITICAL();

    return (ok != 0U) ? 1U : 0U;
}

/************************ (C) COPYRIGHT *****END OF FILE****/

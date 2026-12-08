/**
  ******************************************************************************
  * @file    app_Dht.h
  * @brief   DHT11 单独采集任务（诊断用最小子系统，阶段 14 专用）。
  * @author  DSH
  * @date    2026-12-08
  *
  *          用途：当其他模块全部关闭、只保留屏幕与 DHT11 时，由本模块独立完成
  *          “读一次温湿度 -> 存快照 -> 屏幕显示”，用来判断采集失败到底是程序
  *          （任务干扰/时序被挤占）还是硬件（接线/器件）。
  *
  *          设计约束：
  *          - 只依赖 BSP 的 DHT11 驱动，不依赖遥测、网络、电机、IMU、GNSS；
  *          - 不打印任何日志（保持 USART1 静默）；
  *          - 读周期 2 s（DHT11 手册要求 >2 s，取 2 s 是下限，实际留 5 ms 余量由驱动保证）。
  ******************************************************************************
  */

#ifndef __APP_DHT_H
#define __APP_DHT_H

#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

/* 任务参数：优先级 3 高于 GUI(2)、低于电机(4)，单独跑时不与任何任务争 CPU */
#define APP_DHT_TASK_PRIORITY     3U
#define APP_DHT_TASK_STACK_WORDS  384U
#define APP_DHT_TASK_NAME         "DHT"

/* 读取周期（ms）：DHT11 手册要求采样间隔 >2 s */
#define APP_DHT_PERIOD_MS         2000U

/* 快照：屏幕与调试器只读这里，不直接碰总线 */
typedef struct
{
    uint8_t  ok;        /* 1 = 曾经读到过有效数据 */
    int16_t  t_x10;     /* 温度 ×10，单位 0.1 ℃ */
    uint16_t h_x10;     /* 湿度 ×10，单位 0.1 %RH */
    uint32_t age_ms;    /* 距最近一次成功读取的毫秒数 */
} App_Dht_Sample_t;

void          App_Dht_Init(void);
BaseType_t    App_Dht_Create(void);

/**
  * @brief  读最近一次成功采集的快照
  * @param  out 输出快照，不可为 NULL
  * @retval 1 = 有有效数据；0 = 从未成功
  */
uint8_t       App_Dht_GetLatest(App_Dht_Sample_t *out);

/* 调试器可观察量 */
extern TaskHandle_t       g_app_dht_task;
extern volatile int32_t   g_app_dht_create_ret;
extern volatile uint32_t  g_app_dht_ok_count;
extern volatile uint32_t  g_app_dht_err_count;
extern volatile uint8_t   g_app_dht_last_status;
extern volatile uint16_t  g_app_dht_stack_min;

#endif /* __APP_DHT_H */

/**
  ******************************************************************************
  * @file    app_Tasks.h
  * @brief   任务基础设施：故障记录、故障停机、FreeRTOS 内核钩子
  * @author  DSH
  * @date    2026-12-08
  *
  * 定位：
  *   "任务"这一层的地基——所有任务共用的故障观测与停机路径，以及内核要求
  *   应用实现的三个入口（断言、堆分配失败、任务栈溢出）。
  *   具体任务本体在各自模块：app_Led.c（现在）、app_Ui.c（后续 LVGL）。
  *
  * 故障处理约定：
  *   - 只记录**第一处**故障（后续故障不覆盖首个现场），码值见 APP_FAULT_*；
  *   - 记录后走全板关断（电机全停 + 两颗可控灯熄灭），然后进入明确的停机状态
  *     （关中断原地等待），使用的都是已初始化的内核能力，不依赖任何未启动外设；
  *   - 全程不打印、不延时、不返回，便于 Watch/调试器直接看现场。
  ******************************************************************************
  */

#ifndef __APP_TASKS_H
#define __APP_TASKS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "FreeRTOS.h"
#include "task.h"

#include <stdint.h>

/* 故障码：g_app_fault 的取值 ---------------------------------------------- */
#define APP_FAULT_NONE                  0U  /* 正常，未进入故障状态 */
#define APP_FAULT_TASK_CREATE           1U  /* xTaskCreate 失败（红/绿、电机测试或后续任务） */
#define APP_FAULT_SCHEDULER_RETURN      2U  /* vTaskStartScheduler 意外返回 */
#define APP_FAULT_STACK_OVERFLOW        3U  /* 任务栈溢出钩子 */
#define APP_FAULT_MALLOC_FAILED         4U  /* 堆分配失败钩子 */
#define APP_FAULT_ASSERT                5U  /* configASSERT 失败 */
#define APP_FAULT_MOTOR_CTRL            6U  /* 电机闭环路径故障：驱动未就绪/未使能/拒绝命令 */

/* 故障路径 ---------------------------------------------------------------- */

/**
  * @brief  记录故障并做全板关断（电机全停 + 两颗可控灯熄灭），然后返回
  *         （不进入死循环）。
  * @note   供"可返回"的失败路径使用，例如任务创建失败后由 APP.c 返回错误码。
  */
void App_Tasks_Fault(uint32_t code, const char *file, unsigned long line);

/**
  * @brief  记录故障、全板关断、关中断并原地停机（不返回）。
  * @note   供内核钩子、调度器意外返回与电机测试驱动失败等"不可继续"的路径使用。
  */
void App_Tasks_FaultStop(uint32_t code, const char *file, unsigned long line);

/* 可观察量（定义在 app_Tasks.c，供 Keil Watch / 调试读取） ----------------- */
extern volatile uint32_t g_app_fault;         /* 故障码，0 = 正常 */
extern volatile uint32_t g_app_fault_line;    /* 故障行号 */
extern const char *      g_app_fault_file;    /* 故障文件（__FILE__） */
extern const char *      g_app_fault_task;    /* 栈溢出任务名，其余故障为 NULL */

/* FreeRTOS 钩子（原型由 FreeRTOS.h / task.h 按配置给出，实现在 app_Tasks.c） */
void vApplicationMallocFailedHook(void);
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName);
void vAssertCalled(const char *pcFile, unsigned long ulLine);

#ifdef __cplusplus
}
#endif

#endif /* __APP_TASKS_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

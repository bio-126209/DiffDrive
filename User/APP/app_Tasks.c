/**
  ******************************************************************************
  * @file    app_Tasks.c
  * @brief   故障记录/停机与 FreeRTOS 内核钩子实现
  * @author  DSH
  * @date    2026-12-08
  *
  * 设计要点：
  *   1) 故障只保留第一处（首个现场最有价值），后续故障不覆盖码值与位置；
  *   2) 全板关断走 app_Bsp 的 App_Bsp_SafeOff()——先停电机（拉低共享 STBY 并清两路
  *      输出），再灭灯；由 BSP 判断各外设是否已初始化，这样内核启动早期（电机/灯都还
  *      没配好）触发钩子也不会去写未使能的外设；
  *   3) 停机用 __disable_irq() + 原地循环，只用 CMSIS 内核能力，不依赖 RTOS 状态，
  *      因此在调度器启动前/后、任务上下文/异常上下文里都能安全使用；
  *   4) 不打印、不延时，便于 Watch 直接看 g_app_fault / g_app_fault_file/line。
  ******************************************************************************
  */

#include "app_Tasks.h"
#include "app_Bsp.h"

#include "stm32f4xx.h"      /* __disable_irq()（CMSIS core_cm4.h）；也可经 app_Tasks.h 间接获得 */

/* 可观察量（声明见 app_Tasks.h） ------------------------------------------ */
volatile uint32_t g_app_fault          = APP_FAULT_NONE;  /* 首个故障码（APP_FAULT_xxx），为 0 表示尚未发生故障 */
volatile uint32_t g_app_fault_line     = 0U;  /* 首个故障的发生行号（__LINE__），配合 g_app_fault_file 定位 */
const char *      g_app_fault_file     = NULL;  /* 首个故障的发生文件名（__FILE__，静态字符串，不拷贝） */
const char *      g_app_fault_task     = NULL;  /* 栈溢出钩子记录的越界任务名（仅此一处写入，其余故障为 NULL） */

/**
  * @brief  记录首个故障码并关断执行机构，然后返回调用方（用于可继续的故障）。
  *  
  * @param[in] code  故障码，取 APP_FAULT_xxx
  * @param[in] file  触发位置的文件名，通常传 __FILE__
  * @param[in] line  触发位置的行号，通常传 __LINE__
  *   
  */
void App_Tasks_Fault(uint32_t code, const char *file, unsigned long line)
{
    if (g_app_fault == APP_FAULT_NONE)
    {
        g_app_fault      = code;
        g_app_fault_file = file;
        g_app_fault_line = (uint32_t)line;
    }

    App_Bsp_SafeOff();              /* 全板关断：电机全停 + 两颗可控灯都灭（初始化前调用也安全） */
}

/**
  * @brief  记录故障、关断执行机构后原地停机不再返回。
  *  
  * @param[in] code  故障码，取 APP_FAULT_xxx
  * @param[in] file  触发位置的文件名，通常传 __FILE__
  * @param[in] line  触发位置的行号，通常传 __LINE__
  *   
  * @retval 无（不返回）
  */
void App_Tasks_FaultStop(uint32_t code, const char *file, unsigned long line)
{
    App_Tasks_Fault(code, file, line);

    __disable_irq();

    for (;;)
    {
    }
}

/* FreeRTOS 钩子 ------------------------------------------------------------ */

/**
  * @brief  堆分配失败钩子（configUSE_MALLOC_FAILED_HOOK = 1）。
  * @retval 无（不返回）
  */
void vApplicationMallocFailedHook(void)
{
    App_Tasks_FaultStop(APP_FAULT_MALLOC_FAILED, __FILE__, __LINE__);
}

/**
  * @brief  任务栈溢出钩子（configCHECK_FOR_STACK_OVERFLOW = 2）。
  * @param[in] xTask       溢出任务句柄
  * @param[in,out] pcTaskName  溢出任务名（仅记录，不解引用其他字段）
  * @retval 无（不返回）
  */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    g_app_fault_task = (const char *)pcTaskName;

    App_Tasks_FaultStop(APP_FAULT_STACK_OVERFLOW, __FILE__, __LINE__);
}

/**
  * @brief  configASSERT 的实现（声明在 User/FreeRTOSConfig.h）。
  * @param[in] pcFile  触发断言的文件（__FILE__）
  * @param[in] ulLine  触发行号（__LINE__）
  * @retval 无（不返回）
  */
void vAssertCalled(const char *pcFile, unsigned long ulLine)
{
    App_Tasks_FaultStop(APP_FAULT_ASSERT, pcFile, ulLine);
}

/************************ (C) COPYRIGHT *****END OF FILE****/

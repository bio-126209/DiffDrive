/**
  * @file    app_Log.h
  * @brief   统一日志：静态环形队列 + 低优先级任务串行输出，各模块只投递不直接写串口。
  * @author  DSH
  * @date    2026-12-08
  *
  * 设计约束：
  *   1. 生产者（任意任务）只做一次格式化 + 入环，临界区只拷 256 B，不阻塞、不等待；
  *   2. 队列满时丢弃新消息并累加 g_app_log_dropped，日志任务随后补一行丢弃提示，
  *      绝不为了打日志把业务任务拖住；
  *   3. 输出由日志任务独占 Usart1，一条消息就是一行，天然整行原子，不再是逐字符交错；
  *   4. 环形缓冲是静态数组，不使用 FreeRTOS 堆，不增加 configTOTAL_HEAP_SIZE 压力；
  *   5. 日志任务创建前（上电早期）调用会自动退化为同步输出，启动信息不会丢。
  *
  * 用法：
  *   App_Log_Printf("[NET] 状态=%u\r\n", (unsigned)state);   // 现拼现发
  *   App_Log_Raw(s_line);                                    // 已经拼好的整行
  *   App_Log_Write(APP_LOG_LEVEL_ERROR, "TM", "...");         // 带等级与模块标签
  */

#ifndef __APP_LOG_H
#define __APP_LOG_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"

#ifdef __cplusplus
extern "C" {
#endif

/* --------------------------------------------------------------------------- */
/* 配置                                                                        */
/* --------------------------------------------------------------------------- */

#ifndef APP_LOG_ENABLE
#define APP_LOG_ENABLE              1       /* 0：整层退化为同步直发，接口签名不变 */
#endif

#define APP_LOG_TASK_PRIORITY       2U      /* 与 GNSS(2) 同级、低于 GUI(3)：
                                             * 串口行仍能排空，但不再压住优先级 1 的
                                             * 红绿灯/遥测/LCD 自检。曾用 3，结果是
                                             * 网络每轮写诊断把低优先级任务饿死，
                                             * 喂狗凑不齐心跳而 2 s 复位。 */
#define APP_LOG_TASK_STACK_WORDS    320U    /* 1.25 KB：256 B 行缓冲 + 64 B 丢弃提示 + vsnprintf 开销 */
#define APP_LOG_TASK_NAME           "LOG"
#define APP_LOG_QUEUE_LEN           12U     /* 环形槽数：12 × 256 B = 3 KB 静态 RAM */
#define APP_LOG_TEXT_MAX            256U    /* 单条上限，含结尾 NUL */
#define APP_LOG_WAIT_MS             100U    /* 空队列时的等待上限 */

/* 等级：只用于拼 [E]/[W]/[I]/[D] 前缀，不做过滤，避免运行期误关关键日志 */
typedef enum
{
    APP_LOG_LEVEL_ERROR = 0,
    APP_LOG_LEVEL_WARN  = 1,
    APP_LOG_LEVEL_INFO  = 2,
    APP_LOG_LEVEL_DEBUG = 3
} App_Log_Level_t;

/* --------------------------------------------------------------------------- */
/* 可观察量                                                                    */
/* --------------------------------------------------------------------------- */

extern TaskHandle_t      g_app_log_task;        /* 日志任务句柄，NULL 表示未创建 */
extern volatile uint32_t g_app_log_dropped;     /* 因队列满被丢弃的消息数 */
extern volatile uint32_t g_app_log_sent;        /* 已成功发出到串口的消息数 */

/* --------------------------------------------------------------------------- */
/* 接口                                                                        */
/* --------------------------------------------------------------------------- */

/**
  * @brief  初始化日志层：清环形队列与计数，必须在创建任务前调用。
  *
  *
  * @retval  1 成功（当前实现恒成功）
  */
uint8_t App_Log_Init(void);

/**
  * @brief  创建日志任务，须在调度器启动前调用。
  *
  *
  * @retval  pdPASS 创建成功；其它值表示堆不足，调用方按任务创建失败处理
  */
BaseType_t App_Log_Create(void);

/**
  * @brief  投递一条已经拼好的整行文本（内含 '\r\n'），不复制第二遍。
  *
  * @param[in] text  以 NUL 结尾的字符串，NULL 或空串直接忽略
  *
  * @retval  无
  */
void App_Log_Raw(const char *text);

/**
  * @brief  按 printf 语义格式化后投递，等价于 printf 的延迟版本。
  *
  * @param[in] fmt  格式串
  * @param  ...  与格式串匹配的参数
  *
  * @retval  无
  */
void App_Log_Printf(const char *fmt, ...);

/**
  * @brief  带等级与模块标签投递：输出形如 "[E][NET] xxx\r\n"。
  *
  * @param[in] level  等级，决定 [E]/[W]/[I]/[D] 前缀
  * @param[in] tag    模块短标签，如 "NET"、"IMU"、NULL 表示不加标签
  * @param[in] fmt    格式串
  * @param  ...    与格式串匹配的参数
  *
  * @retval  无
  */
void App_Log_Write(App_Log_Level_t level, const char *tag, const char *fmt, ...);

/**
  * @brief  读取被丢弃的消息数（诊断用）。
  *
  *
  * @retval  自初始化以来因队列满丢弃的条数
  */
uint32_t App_Log_GetDropped(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_LOG_H */

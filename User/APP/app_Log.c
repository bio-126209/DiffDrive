/**
  * @file    app_Log.c
  * @brief   统一日志实现：静态环形队列 + 低优先级任务串行输出。
  * @author  DSH
  * @date    2026-12-08
  *
  * 生产者视角：一次 strlen + 一次 256 B 拷贝（临界区内），不等待、不分配。
  * 消费者视角：日志任务独占 Usart1，逐条整行发出，行内不会再被别的任务插入。
  * 队列满时丢弃并计数，业务任务不会被日志拖慢。
  */

#include "app_Log.h"

#include <stdio.h>
#include <stdarg.h>
#include <string.h>

#include "Usart1.h"
#include "app_Bsp.h"   /* 只为读 APP_TIMING_TEST_ENABLE：隔离测试时日志层整体静默 */

/* --------------------------------------------------------------------------- */
/* 内部数据                                                                     */
/* --------------------------------------------------------------------------- */

#if (APP_LOG_ENABLE != 0)
static char s_ring[APP_LOG_QUEUE_LEN][APP_LOG_TEXT_MAX]; /**< 环形槽：每槽一整行，容量含结尾 NUL，静态分配 */

static volatile uint16_t s_head  = 0U;   /**< 生产者写入位置（环形下标 0~APP_LOG_QUEUE_LEN-1） */
static volatile uint16_t s_tail  = 0U;   /**< 消费者读取位置（环形下标 0~APP_LOG_QUEUE_LEN-1） */
static volatile uint16_t s_count = 0U;   /**< 当前待发条数（0~APP_LOG_QUEUE_LEN），临界区内读写 */
#endif /* APP_LOG_ENABLE */

TaskHandle_t      g_app_log_task    = 0;      /**< 日志任务句柄，0 = 任务尚未创建（Push 走同步直发） */
volatile uint32_t g_app_log_dropped = 0UL;    /**< 因队列满丢弃的累计行数 */
volatile uint32_t g_app_log_sent    = 0UL;    /**< 已发出（含同步直发）的累计行数 */

/* --------------------------------------------------------------------------- */
/* 内部函数                                                                     */
/* --------------------------------------------------------------------------- */

#if (APP_LOG_ENABLE != 0)
/**
 * @brief 把一条文本放进环形队列；日志任务未创建时退化为同步直发。
 *
 * @param[in]  text  以 NUL 结尾的文本，NULL 或空串直接忽略
 * @return 1 已入队或已同步发出；0 被丢弃（队列满）
 */
static uint8_t App_Log_Push(const char *text);

/**
 * @brief 从环形队列取出一条日志到调用者缓冲。
 *
 * @param[out]  dst  输出缓冲，容量至少 APP_LOG_TEXT_MAX 字节
 * @return 1 取到一行；0 队列为空
 */
static uint8_t App_Log_Pop(char *dst);

/**
 * @brief 日志任务：空则等通知，有则整行发出。
 *
 * @param[in]  arg  未使用，固定传 0
 * @return 无（任务不返回）
 */
static void App_Log_Task(void *arg);

/**
 * @brief 把一行文本压入环形队列，队列满则丢弃并计数。
 *
 * @param[in]  text  以 '\0' 结尾的整行文本，NULL 或空串直接忽略
 * @return 1 已入队（或日志任务未建时已同步发出）；0 丢弃
 * @note 任务上下文调用；日志任务未创建时退化为同步直发 USART1。
 */
static uint8_t App_Log_Push(const char *text)
{
    uint16_t len;
    uint8_t  queued = 0U;

    if ((text == 0) || (text[0] == '\0'))
    {
        return 0U;
    }

    /* 上电早期（日志任务还没建）直接同步发，保证启动信息不丢。 */
    if (g_app_log_task == 0)
    {
        Usart1_SendString(text);
        Usart1_Flush();
        g_app_log_sent++;
        return 1U;
    }

    len = (uint16_t)strlen(text);
    if (len > (uint16_t)(APP_LOG_TEXT_MAX - 1U))
    {
        len = (uint16_t)(APP_LOG_TEXT_MAX - 1U);
    }

    taskENTER_CRITICAL();
    if (s_count < (uint16_t)APP_LOG_QUEUE_LEN)
    {
        (void)memcpy(s_ring[s_head], text, (size_t)len);
        s_ring[s_head][len] = '\0';
        s_head = (uint16_t)((s_head + 1U) % (uint16_t)APP_LOG_QUEUE_LEN);
        s_count++;
        queued = 1U;
    }
    else
    {
        /* 满了就丢新的：旧消息在时间上更接近故障现场，优先保留。 */
        g_app_log_dropped++;
    }
    taskEXIT_CRITICAL();

    if ((queued != 0U) && (g_app_log_task != 0))
    {
        (void)xTaskNotifyGive(g_app_log_task);
    }

    return queued;
}

/**
 * @brief 从环形队列取出一行到调用者缓冲。
 *
 * @param[out]  dst  输出缓冲，容量须 >= APP_LOG_TEXT_MAX 字节
 * @return 1 取到一行；0 队列为空
 * @note 任务上下文调用；整槽拷贝在临界区内完成，不阻塞。
 */
static uint8_t App_Log_Pop(char *dst)
{
    uint8_t got = 0U;

    taskENTER_CRITICAL();
    if (s_count > 0U)
    {
        (void)memcpy(dst, s_ring[s_tail], (size_t)APP_LOG_TEXT_MAX);
        s_tail = (uint16_t)((s_tail + 1U) % (uint16_t)APP_LOG_QUEUE_LEN);
        s_count--;
        got = 1U;
    }
    taskEXIT_CRITICAL();

    return got;
}

/**
 * @brief 日志任务：无日志时阻塞等通知，有日志则整行发出。
 *
 * @param[in]  arg  未使用，固定传 0
 * @return 无（任务不返回）
 * @note 一次通知把队列里现有的行全部发完再回去等，避免每条日志一次唤醒；
 *       独占 USART1，行内不会被其他任务插入。
 */
static void App_Log_Task(void *arg)
{
    char line[APP_LOG_TEXT_MAX];

    (void)arg;

    for (;;)
    {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        while (App_Log_Pop(line) != 0U)
        {
            Usart1_SendString(line);
            Usart1_Flush();
            g_app_log_sent++;
        }
    }
}

#endif /* APP_LOG_ENABLE */

/**
 * @brief 复位环形队列读写指针与收发计数。
 *
 * @return 恒为 1（保留返回值以便上层统一处理）
 * @note 调度器启动前调用；不需要创建互斥量，临界区直接关中断。
 */
uint8_t App_Log_Init(void)
{
#if (APP_LOG_ENABLE != 0)
    taskENTER_CRITICAL();
    s_head = 0U;
    s_tail = 0U;
    s_count = 0U;
    g_app_log_dropped = 0UL;
    g_app_log_sent = 0UL;
    taskEXIT_CRITICAL();
#endif

    return 1U;
}

/**
 * @brief 创建低优先级日志任务。
 *
 * @return pdPASS 创建成功；pdFAIL 失败（堆不足）
 * @note 必须在调度器启动后、业务开始打日志前调用。
 */
BaseType_t App_Log_Create(void)
{
#if (APP_LOG_ENABLE != 0)
    return xTaskCreate(App_Log_Task,
                       APP_LOG_TASK_NAME,
                       APP_LOG_TASK_STACK_WORDS,
                       0,
                       APP_LOG_TASK_PRIORITY,
                       &g_app_log_task);
#else
    return pdPASS;
#endif
}

/**
 * @brief 不经队列直接输出一行（用于复位前最后一句话）。
 *
 * @param[in]  text  以 '\0' 结尾的文本，NULL 或空串自动忽略
 * @note 阻塞式发送，不要在中断里调用；APP_TIMING_TEST_ENABLE 打开时整层静默。
 */
void App_Log_Raw(const char *text)
{
#if (APP_TIMING_TEST_ENABLE != 0)
    /* T024/V1 隔离测试：日志层整体静默，文本直接丢弃。
     * 必须挡在最前面：没有日志任务时 App_Log_Push() 会退化为同步直发
     * Usart1_SendString()，而测试配置没有使能 USART1——写一个未开时钟的外设
     * 既没有意义，也可能在等 TC 标志时把任务拖住。函数语义（无返回、不阻塞）不变。 */
    (void)text;
#elif (APP_LOG_ENABLE != 0)
    (void)App_Log_Push(text);
#else
    if ((text != 0) && (text[0] != '\0'))
    {
        Usart1_SendString(text);
        Usart1_Flush();
    }
#endif
}

/**
 * @brief 格式化后按直发方式输出一行。
 *
 * @param[in]  fmt  printf 风格格式串，不可为 NULL；其后为可变参数
 * @note 格式化缓冲固定 APP_LOG_TEXT_MAX 字节，超长会被截断。
 */
void App_Log_Printf(const char *fmt, ...)
{
    char    line[APP_LOG_TEXT_MAX];
    va_list ap;

    if (fmt == 0)
    {
        return;
    }

    va_start(ap, fmt);
    (void)vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);

    App_Log_Raw(line);
}

/**
 * @brief 带级别与标签格式化一行日志并直发。
 *
 * @param[in]  level  日志级别（ERROR/WARN/INFO/DEBUG，决定前缀字符）
 * @param[in]  tag    模块标签，可为 NULL（输出 "-"）
 * @param[in]  fmt    printf 风格格式串，不可为 NULL；其后为可变参数
 * @note 行前缀占 4~8 字节，整行超过 APP_LOG_TEXT_MAX 时截断。
 */
void App_Log_Write(App_Log_Level_t level, const char *tag, const char *fmt, ...)
{
    char        line[APP_LOG_TEXT_MAX];
    const char *lv;
    int         used;
    va_list     ap;

    if (fmt == 0)
    {
        return;
    }

    switch (level)
    {
        case APP_LOG_LEVEL_ERROR: lv = "[E]"; break;
        case APP_LOG_LEVEL_WARN:  lv = "[W]"; break;
        case APP_LOG_LEVEL_DEBUG: lv = "[D]"; break;
        default:                  lv = "[I]"; break;
    }

    used = snprintf(line, sizeof(line), "%s[%s] ", lv, (tag != 0) ? tag : "-");
    if ((used < 0) || ((size_t)used >= sizeof(line)))
    {
        return;
    }

    va_start(ap, fmt);
    (void)vsnprintf(line + used, sizeof(line) - (size_t)used, fmt, ap);
    va_end(ap);

    App_Log_Raw(line);
}

/**
 * @brief 读取因队列满被丢弃的行数。
 *
 * @return 上电以来的累计丢弃行数（0 表示未丢过）
 * @note 读 32 位对齐变量，无需临界区。
 */
uint32_t App_Log_GetDropped(void)
{
    return g_app_log_dropped;
}

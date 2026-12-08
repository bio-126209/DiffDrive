/**
  ******************************************************************************
  * @file    app_Imu.c
  * @brief   IMU 应用任务实现（T019/V1）
  * @author  DSH
  * @date    2026-12-08
  *
  * 一个任务，一条流水线：
  *   通知/超时醒来 -> 循环 Usart6_Read(128) 直到空 -> Imu_Feed() 解析
  *   -> 取最新帧刷新可观察量 -> 更新在线状态与栈水位 ->（可选）限频日志
  *
  * 为什么解析放在任务里而不是中断里：
  *   中断只做"跨度计算 + 内存拷贝 + 通知"，时长与字节数线性相关且很短；
  *   解析涉及查表、浮点换算与重同步，放在优先级 3 的任务里，20 ms 一次的
  *   等待足以覆盖 100 Hz 的数据量，也不会挤占 GUI（优先级 2）与 LED 任务。
  *
  * 为什么 IsrNotify 要等任务首次运行：
  *   DMA/USART 中断在 App_Imu_Init() 里就打开了，此时任务句柄可能已创建但
  *   调度器尚未启动；在调度器未运行时调用 FromISR 接口会触发内核断言。
  *   任务首次运行即代表调度器已在跑，用 s_notify_enabled 挡住之前的窗口，
  *   期间到达的数据由任务启动后的第一轮 20 ms 超时轮询取走，不会丢。
  ******************************************************************************
  */

#include "app_Imu.h"

#include "Usart1.h"
#include "app_Log.h"
#include "app_Wdg.h"

#include <stdio.h>
#include <stdarg.h>
#include <string.h>

/* 可观察量 ---------------------------------------------------------------- */
TaskHandle_t      g_app_imu_task          = NULL;   /**< IMU 接收任务句柄，NULL = 未创建 */
volatile int32_t  g_app_imu_create_ret    = 0;      /**< xTaskCreate 返回值，pdPASS(1) = 成功 */
volatile uint32_t g_app_imu_frames        = 0U;     /**< 累计解析成功的数据帧数 */
volatile uint32_t g_app_imu_online        = 0U;     /**< 1 = 超时窗口内收到过合法帧 */
volatile uint32_t g_app_imu_rx_bytes      = 0U;     /**< 累计从 USART6 收到的字节数 */
volatile uint32_t g_app_imu_stack_min     = 0U;     /**< 任务栈高水位（字节），越小越紧张 */
volatile float    g_app_imu_gyro_z        = 0.0f;   /**< 最近一帧 Z 轴角速度（deg/s） */
volatile float    g_app_imu_yaw           = 0.0f;   /**< 最近一帧偏航角（deg，-180~180） */
volatile uint32_t g_app_imu_selftest      = 0U;     /**< 解析自检结果：1 = 通过，0 = 未跑或失败 */
volatile uint32_t g_app_imu_selftest_fail = 0U;     /**< 自检失败项位图，0 = 全部通过 */

/* 任务私有状态 ------------------------------------------------------------ */
static volatile uint8_t  s_notify_enabled = 0U;  /* 任务首次运行后置 1，之前不进 FromISR */
static volatile TickType_t s_last_rx_tick = 0U;  /* 最近一次收到字节的 tick */
/* 最近一次"解析出含欧拉角的新帧"的 tick：坏帧/噪声会刷 s_last_rx_tick，
   但不会刷这里，所以姿态新鲜度必须用它判断，不能用线路层时间。 */
static volatile TickType_t s_last_euler_tick = 0U;
/* 拍末发布的整块副本：写者只有 IMU 任务自己，读者在短临界区内整块拷走。
   这样"数值 + 有效性 + 年龄"来自同一次采集，不会出现帧是新的、年龄是旧的
   这类跨拍拼接（T026-R05）。 */
static App_Imu_Snapshot_t   s_imu_pub;

static void App_Imu_Publish(void);

#if (APP_IMU_LOG_CN != 0)
#define IMU_L_READY   "【IMU】接收就绪：USART6 %lu 8N1，每 %u ms 一行，自检=%u\r\n"
#define IMU_L_DIAG    "【IMU】在线=%u 帧=0 字节=%lu 缓冲=%lu 校验错=%lu 长度错=%lu 字段错=%lu 待收=%u\r\n"
#define IMU_L_HEAD    "【IMU】在线=%u 帧=%lu 序号=%lu 字段=%04lX"
#define IMU_L_EULER   " 欧拉角"
#define IMU_L_GYRO    " 角速度"
#define IMU_L_ACCEL   " 加速度"
#define IMU_L_TEMP    " 温度=%ld.%02ld"
#define IMU_L_NONE    " --"
#define IMU_L_SELFP   "【IMU】自检通过：95 字节示例帧，ax=-0.122565 wy=0.373242 yaw=-155.831760\r\n"
#define IMU_L_SELFF   "【IMU】自检失败：掩码=0x%08lX\r\n"
#else
#define IMU_L_READY   "[IMU] rx ready: USART6 %lu 8N1, log every %u ms, self-test=%u\r\n"
#define IMU_L_DIAG    "[IMU] on=%u fr=0 bytes=%lu fifo=%lu crc=%lu len=%lu tlv=%lu pend=%u\r\n"
#define IMU_L_HEAD    "[IMU] on=%u fr=%lu tid=%lu mask=%04lX"
#define IMU_L_EULER   " euler"
#define IMU_L_GYRO    " gyro"
#define IMU_L_ACCEL   " accel"
#define IMU_L_TEMP    " T=%ld.%02ld"
#define IMU_L_NONE    " --"
#define IMU_L_SELFP   "app: imu selftest PASS (95B frame, ax=-0.122565 wy=0.373242 yaw=-155.831760)\r\n"
#define IMU_L_SELFF   "app: imu selftest FAIL, mask=0x%08lX\r\n"
#endif

#if (APP_IMU_LOG_ENABLE != 0)
/**
  * @brief  把 float 拆成"整数 + 三位小数"，避免 AC5 链接浮点 printf（省 1~2 KB Flash）
  *  
  * @param[in] v   待拆分的浮点数
  * @param[out] ip  输出：整数部分，符号已带在此
  * @param[out] fp  输出：小数部分（0~999 的绝对值）
  *   
  *
  * @note   C 的除法向零截断，负数的余数也为负，这里取绝对值再交给 %03ld。
  */
static void App_Imu_Split3(float v, int32_t *ip, int32_t *fp)
{
    int32_t m = (int32_t)(v * 1000.0f);

    *ip = m / 1000;
    *fp = m % 1000;
    if (*fp < 0)
    {
        *fp = -*fp;
    }
}

/* 整行拼装缓冲：一条 IMU 日志由 HEAD + 三组数据 + 温度跨多次追加组成，
   先攒进这里再一次性投给日志任务，避免半行被别的模块插进来。 */
static char     s_log_line[APP_LOG_TEXT_MAX];   /**< 日志整行拼装缓冲，仅 IMU 任务写 */
static uint16_t s_log_used = 0U;                /**< s_log_line 已用字节数（0~APP_LOG_TEXT_MAX-1） */

/**
  * @brief  清空行缓冲，开始拼一条新日志。
  *
  *
  */
static void App_Imu_LineReset(void)
{
    s_log_used = 0U;
    s_log_line[0] = '\0';
}

/**
  * @brief  往行缓冲追加一段格式化文本，超长部分直接丢弃。
  *
  * @param[in] fmt  格式串
  * @param  ...  与格式串匹配的参数
  *
  */
static void App_Imu_LineAppend(const char *fmt, ...)
{
    va_list  ap;
    int      n;
    uint32_t next;

    if ((fmt == 0) || (s_log_used >= (uint16_t)(APP_LOG_TEXT_MAX - 1U)))
    {
        return;
    }

    va_start(ap, fmt);
    n = vsnprintf(&s_log_line[s_log_used],
                  (size_t)(APP_LOG_TEXT_MAX - s_log_used),
                  fmt, ap);
    va_end(ap);

    if (n > 0)
    {
        next = (uint32_t)s_log_used + (uint32_t)n;
        s_log_used = (next >= (uint32_t)APP_LOG_TEXT_MAX)
                     ? (uint16_t)(APP_LOG_TEXT_MAX - 1U)
                     : (uint16_t)next;
    }
}

/**
  * @brief  把行缓冲作为一整行投递给日志任务；缺 CRLF 时自动补齐。
  *
  *
  */
static void App_Imu_LineSend(void)
{
    if (s_log_used == 0U)
    {
        return;
    }

    if (s_log_line[s_log_used - 1U] != '\n')
    {
        if (s_log_used <= (uint16_t)(APP_LOG_TEXT_MAX - 3U))
        {
            s_log_line[s_log_used] = '\r';
            s_log_used++;
            s_log_line[s_log_used] = '\n';
            s_log_used++;
            s_log_line[s_log_used] = '\0';
        }
    }

    App_Log_Raw(s_log_line);
    s_log_used = 0U;
}

/**
  * @brief  按固定格式打印一组三轴数据，用整数拆分避免链接浮点 printf。
  *  
  * @param[in] tag  该组数据的标签文本
  * @param[in] v  指向 3 个元素的数组
  *   
  */
static void App_Imu_Log3(const char *tag, const float *v)
{
    int32_t i0, f0, i1, f1, i2, f2;

    App_Imu_Split3(v[0], &i0, &f0);
    App_Imu_Split3(v[1], &i1, &f1);
    App_Imu_Split3(v[2], &i2, &f2);

    App_Imu_LineAppend("%s %ld.%03ld %ld.%03ld %ld.%03ld",
                       tag,
                       (long)i0, (long)f0,
                       (long)i1, (long)f1,
                       (long)i2, (long)f2);
}

/**
  * @brief  限频打印一条 IMU 状态日志：有帧时打印三轴与计数，无帧时只打印链路诊断。
  *  
  *   
  */
static void App_Imu_Log(void)
{
    App_Imu_Snapshot_t s;
    uint32_t mask;

    App_Imu_GetSnapshot(&s);
    mask = s.frame.valid_mask;

    /* 每条日志从空缓冲开始拼，跨多次追加后整行一次投递 */
    App_Imu_LineReset();

    /* 还没解析出任何一帧：只打印链路诊断，方便判断是"没接线"还是"协议不对" */
    if (s.has_frame == 0U)
    {
        App_Imu_LineAppend(IMU_L_DIAG,
               (unsigned int)s.online,
               (unsigned long)s.uart.dma_bytes,
               (unsigned long)s.uart.fifo_bytes,
               (unsigned long)s.parse.err_crc,
               (unsigned long)s.parse.err_len,
               (unsigned long)s.parse.err_tlv,
               (unsigned int)s.parse.pending);
        App_Imu_LineSend();
        return;
    }

    App_Imu_LineAppend(IMU_L_HEAD,
           (unsigned int)s.online,
           (unsigned long)s.frames,
           (unsigned long)s.frame.tid,
           (unsigned long)mask);

    if ((mask & IMU_F_EULER) != 0UL)
    {
        App_Imu_Log3(IMU_L_EULER, s.frame.euler);      /* pitch roll yaw */
    }
    else
    {
        App_Imu_LineAppend(IMU_L_EULER IMU_L_NONE);
    }

    if ((mask & IMU_F_GYRO) != 0UL)
    {
        App_Imu_Log3(IMU_L_GYRO, s.frame.gyro);
    }
    else
    {
        App_Imu_LineAppend(IMU_L_GYRO IMU_L_NONE);
    }

    if ((mask & IMU_F_ACCEL) != 0UL)
    {
        App_Imu_Log3(IMU_L_ACCEL, s.frame.accel);
    }
    else
    {
        App_Imu_LineAppend(IMU_L_ACCEL IMU_L_NONE);
    }

    if ((mask & IMU_F_TEMP) != 0UL)
    {
        int32_t t  = (int32_t)s.frame.temp_c100;   /* 0.01 ℃ */
        int32_t ti = t / 100;
        int32_t tf = t % 100;

        if (tf < 0)
        {
            tf = -tf;
        }
        App_Imu_LineAppend(IMU_L_TEMP, (long)ti, (long)tf);
    }

    App_Imu_LineSend();
}
#endif /* APP_IMU_LOG_ENABLE */

/* 任务 -------------------------------------------------------------------- */

/**
  * @brief  IMU 任务：等中断通知、取串口数据、喂解析器、限频打印。
  *  
  * @param[in] pvParameters  FreeRTOS 传入的任务参数，未使用
  *   
  * @retval 无（任务不返回）
  */
static void App_Imu_Task(void *pvParameters)
{
    uint8_t    chunk[APP_IMU_READ_CHUNK];  /* 每次从 FIFO 取走的字节（临界区内只做这次拷贝） */
    TickType_t last_rx;                    /* 最近一次收到字节的 tick */
    uint32_t   last_frames = 0U;           /* 上一轮看到的有效帧计数，用于判断"有新帧" */
    TickType_t now;
#if (APP_IMU_LOG_ENABLE != 0)
    TickType_t last_log;
#endif

    (void)pvParameters;

    last_rx = xTaskGetTickCount();
    s_last_rx_tick = last_rx;

    /* 调度器已启动：允许中断侧通知；清掉建任务到此处之间积累的通知 */
    s_notify_enabled = 1U;
    (void)ulTaskNotifyTake(pdTRUE, 0U);

#if (APP_IMU_LOG_ENABLE != 0)
    last_log = last_rx;
#endif

    for (;;)
    {
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(APP_IMU_WAIT_MS));

        App_Wdg_CheckIn(APP_WDG_ID_IMU);

        /* 把 FIFO 读空：单次 128 字节，临界区只覆盖拷贝 */
        for (;;)
        {
            uint16_t n = Usart6_Read(chunk, (uint16_t)sizeof(chunk));

            if (n == 0U)
            {
                break;
            }

            Imu_Feed(chunk, n);
            g_app_imu_rx_bytes += (uint32_t)n;
            last_rx = xTaskGetTickCount();
        }
        s_last_rx_tick = last_rx;

        /* 有新帧才刷新可观察量，避免把旧值当成新值 */
        {
            Imu_Frame_t f;
            uint32_t    cnt;

            if ((Imu_GetLatest(&f, &cnt) != 0U) && (cnt != last_frames))
            {
                last_frames     = cnt;
                g_app_imu_frames = cnt;

                if ((f.valid_mask & IMU_F_GYRO) != 0UL)
                {
                    g_app_imu_gyro_z = f.gyro[2];
                }
                if ((f.valid_mask & IMU_F_EULER) != 0UL)
                {
                    g_app_imu_yaw     = f.euler[2];
                    s_last_euler_tick = xTaskGetTickCount();  /* 只在含欧拉角的有效新帧上更新 */
                }
            }
        }

        /* 在线判定与栈水位：每轮都更新，拔线后最多 500 ms 变 0 */
        now = xTaskGetTickCount();
        g_app_imu_online = ((now - last_rx) <= pdMS_TO_TICKS(APP_IMU_TIMEOUT_MS)) ? 1U : 0U;
        g_app_imu_stack_min = (uint32_t)uxTaskGetStackHighWaterMark(NULL) *
                              (uint32_t)sizeof(StackType_t);

        /* 本轮采集收尾：把数值、有效性与时间戳作为一块整体发布出去 */
        App_Imu_Publish();

#if (APP_IMU_LOG_ENABLE != 0)
        if ((now - last_log) >= pdMS_TO_TICKS(APP_IMU_LOG_PERIOD_MS))
        {
            last_log = now;
            App_Imu_Log();
        }
#endif
    }
}

/* 公开接口 ---------------------------------------------------------------- */

/**
  * @brief  在调度器启动前初始化 USART6 与 IMU 解析器（含可选的离线自检）。
  *  
  *   
  */
void App_Imu_Init(void)
{
#if (APP_IMU_SELFTEST_ENABLE != 0)
    uint32_t fail = 0U;
#endif

    s_notify_enabled = 0U;
    Imu_Init();
    Usart6_Init(USART6_BAUDRATE);
    s_last_rx_tick    = xTaskGetTickCount();
    s_last_euler_tick = s_last_rx_tick;

#if (APP_IMU_LOG_ENABLE != 0)
    /* 启动横幅：确认日志通道本身是通的（USART1 115200 8N1） */
    App_Log_Printf(IMU_L_READY,
           (unsigned long)USART6_BAUDRATE,
           (unsigned int)APP_IMU_LOG_PERIOD_MS,
           (unsigned int)APP_IMU_SELFTEST_ENABLE);
#endif

#if (APP_IMU_SELFTEST_ENABLE != 0)
    if (Imu_SelfTest(&fail) != 0U)
    {
        g_app_imu_selftest      = 1U;
        g_app_imu_selftest_fail = 0U;
        App_Log_Printf(IMU_L_SELFP);
    }
    else
    {
        g_app_imu_selftest      = 0U;
        g_app_imu_selftest_fail = fail;
        App_Log_Printf(IMU_L_SELFF, (unsigned long)fail);
    }
#endif
}

/**
  * @brief  创建 IMU 任务。
  *  
  *   
  * @retval pdPASS = 创建成功；其它值为失败原因
  */
BaseType_t App_Imu_Create(void)
{
    BaseType_t ret;

    ret = xTaskCreate(App_Imu_Task,
                      "IMU",
                      (configSTACK_DEPTH_TYPE)APP_IMU_TASK_STACK_WORDS,
                      NULL,
                      (UBaseType_t)APP_IMU_TASK_PRIORITY,
                      &g_app_imu_task);
    g_app_imu_create_ret = (int32_t)ret;

    return ret;
}

/**
  * @brief  在中断里唤醒 IMU 任务（任务未建好时不通知）。
  *  
  *   
  */
void App_Imu_IsrNotify(void)
{
    BaseType_t woken = pdFALSE;

    /* 调度器启动前不调用 FromISR 接口；数据仍留在 FIFO，任务起来后会读走 */
    if ((s_notify_enabled != 0U) && (g_app_imu_task != NULL))
    {
        vTaskNotifyGiveFromISR(g_app_imu_task, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

/**
 * @brief 采集一次 IMU 状态并发成整块快照。
 *
 * @note IMU 任务上下文调用；组装在临界区外，区内只做结构体赋值。
 *       "数值 + 有效性 + 年龄"来自同一次采集，不会出现跨拍拼接。
 */
static void App_Imu_Publish(void)
{
    App_Imu_Snapshot_t snap;
    TickType_t         now;

    /* 组装在临界区外完成：这里会访问 Imu/Usart6 的内部统计，它们各自取自己的临界区 */
    memset(&snap, 0, sizeof(snap));

    now = xTaskGetTickCount();

    snap.online    = (uint8_t)g_app_imu_online;
    snap.frames    = g_app_imu_frames;
    snap.rx_bytes  = g_app_imu_rx_bytes;
    snap.stack_min = g_app_imu_stack_min;
    snap.has_frame = Imu_GetLatest(&snap.frame, NULL);

    Imu_GetStats(&snap.parse);
    Usart6_GetStats(&snap.uart);

    /* 年龄按本拍时间戳算，随后整块发布：读者看到的最旧年龄只差一个采集周期 */
    snap.age_ms    = (uint32_t)((now - s_last_euler_tick) * (TickType_t)portTICK_PERIOD_MS);
    snap.rx_age_ms = (uint32_t)((now - s_last_rx_tick) * (TickType_t)portTICK_PERIOD_MS);

    /* 临界区只做结构体赋值，不解析、不格式化、不等待 */
    taskENTER_CRITICAL();
    s_imu_pub = snap;
    taskEXIT_CRITICAL();
}

/**
 * @brief 读取最近一次 IMU 姿态快照。
 *
 * @param[out]  out  输出加速度、角速度、欧拉角与有效性，不可为 NULL
 * @note 任意任务上下文可调用；只在短临界区内整块拷贝，不在读侧重算年龄。
 */
void App_Imu_GetSnapshot(App_Imu_Snapshot_t *out)
{
    if (out == NULL)
    {
        return;
    }

    /* 读者只取副本：不再分次读全局量、也不在这里重算年龄 */
    taskENTER_CRITICAL();
    *out = s_imu_pub;
    taskEXIT_CRITICAL();
}

/************************ (C) COPYRIGHT *****END OF FILE****/

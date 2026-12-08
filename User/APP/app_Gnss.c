/**
  ******************************************************************************
  * @file    app_Gnss.c
  * @brief   GNSS 接收任务与快照发布（T025/V1）。
  * @author  DSH
  * @date    2026-12-08
  *
  *          接收路径完全复用现有实现：
  *          UART5 RXNE 中断 -> Uart5_IrqHandler() -> 1024 B CircleBuffer
  *          -> 本任务每 10 ms 有界读取 -> Gnss_Feed() 解析 -> 快照发布
  *          本层不新增中断、不改 NVIC、不启用 DMA，也不做整句阻塞读取。
  ******************************************************************************
  */

#include "app_Gnss.h"
#include "app_Wdg.h"
#include <string.h>

/* --------------------------------- 对外可观测值 --------------------------------- */

TaskHandle_t      g_app_gnss_task = NULL;             /**< GNSS 接收任务句柄，NULL = 未创建 */
volatile int32_t  g_app_gnss_create_ret = 0;          /**< xTaskCreate 返回值，pdPASS(1) = 创建成功 */
volatile uint32_t g_app_gnss_bytes = 0U;              /**< 累计从 UART5 读出的字节数 */
volatile uint32_t g_app_gnss_sentences = 0U;          /**< 累计校验通过并完成解析的 NMEA 句数 */
volatile uint8_t  g_app_gnss_online = 0U;             /**< 1 = 过期窗口内收到过合法语句 */
volatile uint32_t g_app_gnss_stack_min = 0U;          /**< 任务栈高水位（字节），越小越紧张 */
volatile uint32_t g_app_gnss_pass_max_ms = 0U;        /**< 单轮读取+解析的最长耗时（ms），时序回归用 */
volatile uint8_t  g_app_gnss_selftest = 0U;           /**< 解析器自测结果：1 = 通过，0 = 未跑或失败 */
volatile uint32_t g_app_gnss_selftest_fail = 0U;      /**< 自测失败项位图，0 = 全部通过 */

/* 定位状态镜像：s_pub 是 static，Keil Watch 需 \\app_Gnss\\s_pub 才能展开；
 * 这几个全局量让“有没有定位”可以直接在 Watch 里看，无需限定语法。 */
volatile uint8_t  g_app_gnss_fix_valid = 0U;      /**< 1 = 当前有有效定位解 */
volatile uint8_t  g_app_gnss_fix_kind = 0U;       /**< 0 = 无解，1 = 卫星解，2 = 推算 */
volatile uint8_t  g_app_gnss_satellites = 0U;     /**< GGA 参与定位的卫星数（0~32） */
volatile uint16_t g_app_gnss_hdop_x100 = 0U;      /**< HDOP×100，25.5 -> 2550 */
volatile double   g_app_gnss_lat_deg = 0.0;       /**< 纬度（十进制度，南纬为负，-90~90） */
volatile double   g_app_gnss_lon_deg = 0.0;       /**< 经度（十进制度，西经为负，-180~180） */
volatile float    g_app_gnss_alt_m = 0.0f;        /**< 海拔（m）；altitude_valid=0 时不可用 */
volatile uint32_t g_app_gnss_rmc_ok = 0U;         /**< RMC 状态 A 的累计句数 */
volatile uint32_t g_app_gnss_rmc_invalid = 0U;    /**< RMC 状态 V 的累计句数 */
volatile uint32_t g_app_gnss_gga_ok = 0U;         /**< GGA 质量>=1 的累计句数 */
volatile uint32_t g_app_gnss_drop_checksum = 0U;  /**< 校验失败句数，正常应恒为 0 */
volatile uint32_t g_app_gnss_position_age_ms = 0U;/**< 距上次有效位置的时间（ms），渐增即失锁 */

/* 已发布的快照：单写（GNSS 任务）多读（Watch/后续显示与上传） */
static App_Gnss_Snapshot_t s_pub;                  /**< 已发布快照，读写都在短临界区内整块拷贝 */
/* 1=UART5 与解析器都已初始化。未初始化时不取 UART 统计：
 * 此时 CircleBuffer 尚未 Init（size=0），它的字段没有意义，直接给 0 更清楚。 */
static uint8_t s_inited = 0U;                      /**< 1 = UART5 与解析器已初始化，0 = 未初始化 */

/**
 * @brief 按当前时刻重建并发布一份 GNSS 快照。
 *
 * @note GNSS 任务上下文调用；解析与浮点换算在临界区外完成，区内只做整块拷贝。
 */
static void App_Gnss_Publish(void)
{
    App_Gnss_Snapshot_t snap;
    uint32_t now_ms = (uint32_t)xTaskGetTickCount();    /* 1 tick = 1 ms */

    (void)memset(&snap, 0, sizeof(snap));
    (void)Gnss_GetSnapshot(&snap.gnss, now_ms);
    Gnss_GetStats(&snap.parse);
    snap.online = snap.gnss.link_alive;
    snap.stack_min = g_app_gnss_stack_min;
    snap.pass_max_ms = g_app_gnss_pass_max_ms;

    taskENTER_CRITICAL();
    s_pub = snap;
    taskEXIT_CRITICAL();

    g_app_gnss_sentences = snap.parse.sentences;
    g_app_gnss_online = snap.online;

    /* 定位状态镜像：供 Watch 直接判读，不参与任何业务判断 */
    g_app_gnss_fix_valid = snap.gnss.fix_valid;
    g_app_gnss_fix_kind = snap.gnss.fix_kind;
    g_app_gnss_satellites = snap.gnss.satellites;
    g_app_gnss_hdop_x100 = (uint16_t)(snap.gnss.hdop * 100.0f);
    g_app_gnss_lat_deg = snap.gnss.latitude_deg;
    g_app_gnss_lon_deg = snap.gnss.longitude_deg;
    g_app_gnss_alt_m = snap.gnss.altitude_m;
    g_app_gnss_rmc_ok = snap.parse.rmc_ok;
    g_app_gnss_rmc_invalid = snap.parse.rmc_invalid;
    g_app_gnss_gga_ok = snap.parse.gga_ok;
    g_app_gnss_drop_checksum = snap.parse.drop_checksum;
    g_app_gnss_position_age_ms = snap.gnss.position_age_ms;
}

/**
 * @brief GNSS 接收任务：10 ms 阻塞等待，单轮最多读 APP_GNSS_PASS_BYTES_MAX 字节。
 *
 * @param[in]  pvParameters  未使用，固定传 NULL
 * @return 无（任务不返回）
 * @note 不忙等、不清空 FIFO：读完一轮即发布快照并让出 CPU，
 *       保证 PF9 基准任务的 10 ms 边沿不被这里拉长。
 */
static void App_Gnss_Task(void *pvParameters)
{
    uint8_t  chunk[APP_GNSS_READ_CHUNK];
    uint32_t pass_bytes;
    uint32_t t_start;
    uint32_t t_used;
    uint32_t now_ms;
    uint16_t n;

    (void)pvParameters;

    for (;;)
    {
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(APP_GNSS_WAIT_MS));

        App_Wdg_CheckIn(APP_WDG_ID_GNSS);

        t_start = (uint32_t)xTaskGetTickCount();
        pass_bytes = 0U;

        while (pass_bytes < APP_GNSS_PASS_BYTES_MAX)
        {
            n = Uart5_Read(chunk, (uint16_t)sizeof(chunk));
            if (n == 0U)
            {
                break;
            }
            now_ms = (uint32_t)xTaskGetTickCount();
            Gnss_Feed(chunk, n, now_ms);
            pass_bytes += (uint32_t)n;
            g_app_gnss_bytes += (uint32_t)n;
        }

        t_used = (uint32_t)xTaskGetTickCount() - t_start;
        if (t_used > g_app_gnss_pass_max_ms)
        {
            g_app_gnss_pass_max_ms = t_used;
        }
        g_app_gnss_stack_min = (uint32_t)uxTaskGetStackHighWaterMark(NULL) * (uint32_t)sizeof(StackType_t);

        App_Gnss_Publish();
    }
}

/**
 * @brief 初始化解析器与 UART5（9600/8N1，PD2 收脚，PC12 保留不发）。
 *
 * @note 调度器启动前调用；Uart5_Init 只在正常业务或阶段 13 执行，不会提前开串口。
 */
void App_Gnss_Init(void)
{
    s_inited = 0U;
    (void)memset(&s_pub, 0, sizeof(s_pub));
    Gnss_Init();
    Gnss_SetStaleMs(APP_GNSS_STALE_MS);

#if (APP_GNSS_SELFTEST_ENABLE != 0)
    g_app_gnss_selftest = App_Gnss_SelfTest();
#endif

    Uart5_Init(UART5_BAUDRATE);

    g_app_gnss_bytes = 0U;
    g_app_gnss_sentences = 0U;
    g_app_gnss_online = 0U;
    g_app_gnss_pass_max_ms = 0U;
    s_inited = 1U;
}

/**
 * @brief 创建 GNSS 接收任务。
 *
 * @return pdPASS 创建成功；pdFAIL 失败（失败由调用方按现有故障流程处理）
 * @note 调度器启动后调用；返回值同时镜像到 g_app_gnss_create_ret 供 Watch 观察。
 */
BaseType_t App_Gnss_Create(void)
{
    BaseType_t ret;

    ret = xTaskCreate(App_Gnss_Task,
                      "GNSS",
                      (configSTACK_DEPTH_TYPE)APP_GNSS_TASK_STACK_WORDS,
                      NULL,
                      (UBaseType_t)APP_GNSS_TASK_PRIORITY,
                      &g_app_gnss_task);
    g_app_gnss_create_ret = (int32_t)ret;
    return ret;
}

/**
 * @brief 取一份统一快照（含解析状态与 UART5 统计）。
 *
 * @param[out]  out  输出快照，不可为 NULL；有效性与年龄已按发布时刻算好
 * @note 任意任务上下文可调用；未初始化/未建任务时返回全零快照（online=0）。
 */
void App_Gnss_GetSnapshot(App_Gnss_Snapshot_t *out)
{
    if (out == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    *out = s_pub;
    taskEXIT_CRITICAL();

    /* UART 统计每次现取，能看到 FIFO 溢出与帧错误的最新值；
     * 未初始化就跳过：此时 CircleBuffer 未 Init，统计没有意义。 */
    if (s_inited != 0U)
    {
        Uart5_GetStats(&out->uart);
    }
    else
    {
        (void)memset(&out->uart, 0, sizeof(out->uart));
    }
}

/**
 * @brief 运行解析器自测并记录失败位图。
 *
 * @return 1 = 自测全部通过；0 = 存在失败项
 * @note 默认不自动运行，需要时把 APP_GNSS_SELFTEST_ENABLE 置 1；
 *       结果同时写到 g_app_gnss_selftest / g_app_gnss_selftest_fail。
 */
uint8_t App_Gnss_SelfTest(void)
{
    uint32_t fail_mask = 0U;
    uint8_t  pass;

    pass = Gnss_SelfTest(&fail_mask);
    g_app_gnss_selftest = pass;
    g_app_gnss_selftest_fail = fail_mask;
    return pass;
}

/************************ (C) COPYRIGHT *****END OF FILE****/

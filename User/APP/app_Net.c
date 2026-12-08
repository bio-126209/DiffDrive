/**
  ******************************************************************************
  * @file    app_Net.c
  * @brief   ESP-01S 联网与 MQTT 单任务（T021/V1）
  * @author  DSH
  * @date    2026-12-08
  *
  * 这个文件负责什么
  * ----------------
  *   Usart3 只提供字节流，ESP01S 只负责"把 AT 回包切成行/URC/SUB 载荷"，
  *   真正的"先做什么、失败了怎么办"全部在这里：一个任务、一条状态机、
  *   同一时刻只有一条 AT 命令在途。GUI、按键、电机、IMU 都不受它影响。
  *
  * 流程（失败就重试 2 次，再失败进入退避，退避到期从断点重来）
  * ---------------------------------------------------------------
  *   AT -> ATE0 -> AT+GMR(容忍失败) -> AT+SYSSTORE=0 -> AT+CWMODE=1
  *      -> AT+CWJAP="ssid","pass" -> AT+CIPSTA?(取 IP)
  *      -> AT+MQTTUSERCFG=0,1,... -> AT+MQTTCONNCFG=0,60,...(容忍失败)
  *      -> AT+MQTTCONN=0,"host",port,0 -> AT+MQTTSUB=0,"topic",1
  *      -> READY（此后只处理发布与 URC 重连）
  *
  * 为什么这样安排
  * --------------
  *   1. 所有等待都走 ulTaskNotifyTake，串口中断给任务发通知；任务不忙轮询，
  *      也不在中断里解析、不 printf、不分配内存。
  *   2. RAW 发布（AT+MQTTPUBRAW）分两段：先发命令等 '>'，再发精确长度的原始
  *      数据，最后等 +MQTTPUB:OK。初始的 OK 不算成功——bsp 里已区分，这里只在
  *      CmdState 变成 DONE_OK 时才认为发完。
  *   3. 发布请求用"单槽 + 复制"：调用者提交时立即返回，数据被拷进槽里，
  *      由本任务串行发出；槽被占用就返回 BUSY，绝不排队堆积。控制命令不自动重放。
  *   4. 空配置不硬连：SSID 为空停在 WAIT_WIFI_CFG，Broker 为空停在
  *      WAIT_BROKER_CFG，不会对着空 SSID 反复 AT+CWJAP 把模块拖死。
  *   5. 模块掉线分两级：Wi-Fi 掉了清 IP/MQTT/订阅并重新入网；只有 MQTT 掉了
  *      保留 Wi-Fi，只重连 MQTT。
  *
  * 资源
  * ----
  *   任务栈 512 words(2 KB)，优先级 1；静态缓冲约 1.3 KB（发布槽 + 最近一条
  *   下行 + 日志行）。串口自身的 512 B DMA + 2048 B FIFO + 512 B 发送缓冲在
  *   Usart3.c 里，都是主 SRAM 的静态变量，不进 CCM、不碰 heap_4 的 16 KB。
  *
  * 限制
  * ----
  *   App_Net_Publish 只能有一个调用者（不排队、不加锁），适合"当前只有一处发遥测"
  *   的场景；将来要多点提交，在这里加一个小队列即可，接口不用变。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"

#include <stdio.h>
#include <string.h>

#include "APP.h"
#include "app_Net_Cfg.h"
#include "app_Net.h"
#include "ESP01S.h"
#include "Usart1.h"
#include "app_Log.h"
#include "app_Wdg.h"
#include "Usart3.h"

/* 私有宏 --------------------------------------------------------------------*/
#if (APP_NET_LOG_CN != 0)
  #define NET_L_STATUS  "[NET] 状态=%u 步骤=%u ok=%lu fail=%lu 超时=%lu 重连=%lu 收=%lu 发=%lu/%lu ip=%s\r\n"
#else
  #define NET_L_STATUS  "[NET] st=%u step=%u ok=%lu fail=%lu to=%lu rec=%lu rx=%lu tx=%lu/%lu ip=%s\r\n"
#endif

/* 连接里程碑：状态跃迁时立即打印一次，不受 NET_L_STATUS 的限频影响 */
#if (APP_NET_LOG_CN != 0)
  #define NET_L_BOOT    "[NET] 启动 配置 SSID=%s Broker=%s:%u ClientID=%s\r\n"
  #define NET_L_WIFI_OK "[NET] Wi-Fi 已连接 SSID=%s\r\n"
  #define NET_L_IP_OK   "[NET] 已获取 IP=%s\r\n"
  #define NET_L_MQTT_OK "[NET] MQTT 已连接 %s:%u ClientID=%s\r\n"
  #define NET_L_READY   "[NET] 联网就绪 订阅=%s IP=%s\r\n"
  #define NET_L_WIFI_KO "[NET] Wi-Fi 断开，重新入网\r\n"
  #define NET_L_MQTT_KO "[NET] MQTT 断开，重新建连\r\n"
  #define NET_L_RST     "[NET] 模块重启，重新探测\r\n"
  #define NET_L_AT_OK   "[NET] 模块就绪 AT 应答 OK，开始连接 Wi-Fi\r\n"
  #define NET_L_AT_TRY  "[NET] 正在探测模块（AT）…\r\n"
  #define NET_L_JOIN_TRY "[NET] 连接 Wi-Fi 中 SSID=%s …\r\n"
  #define NET_L_MQTT_TRY "[NET] Wi-Fi 已连通，连接服务器 %s:%u …\r\n"
  #define NET_L_JOIN_FAIL "[NET] 加入 Wi-Fi 失败 SSID=%s，第 %lu 次重试\r\n"
  #define NET_L_MQTT_FAIL "[NET] 连接服务器失败 %s:%u，第 %lu 次重试\r\n"
#else
  #define NET_L_BOOT    "[NET] boot cfg ssid=%s broker=%s:%u client=%s\r\n"
  #define NET_L_WIFI_OK "[NET] wifi connected ssid=%s\r\n"
  #define NET_L_IP_OK   "[NET] got ip=%s\r\n"
  #define NET_L_MQTT_OK "[NET] mqtt connected %s:%u client=%s\r\n"
  #define NET_L_READY   "[NET] ready sub=%s ip=%s\r\n"
  #define NET_L_WIFI_KO "[NET] wifi lost, rejoin\r\n"
  #define NET_L_MQTT_KO "[NET] mqtt lost, reconnect\r\n"
  #define NET_L_RST     "[NET] module reboot, re-probe\r\n"
  #define NET_L_AT_OK   "[NET] module ready, AT answered OK, joining wifi\r\n"
  #define NET_L_AT_TRY  "[NET] probing module (AT) ...\r\n"
  #define NET_L_JOIN_TRY "[NET] joining wifi ssid=%s ...\r\n"
  #define NET_L_MQTT_TRY "[NET] wifi up, connecting server %s:%u ...\r\n"
  #define NET_L_JOIN_FAIL "[NET] join wifi failed ssid=%s, retry %lu\r\n"
  #define NET_L_MQTT_FAIL "[NET] mqtt connect failed %s:%u, retry %lu\r\n"
#endif

/* 诊断：每 NET_DIAG_PERIOD_MS 输出一行串口/解析统计。
   用途：区分「字节根本没到 MCU」（接线/模块未上电）与「收到了但解析不认」（波特率不符/自环）。*/
#define NET_DIAG_PERIOD_MS  5000U
#if (APP_NET_LOG_CN != 0)
  #define NET_L_DIAG    "[NET] 诊断 串口收=%lu 缓冲=%lu 解析=%lu 行=%lu 回显=%lu 未知=%lu 超长=%lu 迟到=%lu 送出=%lu 发失败=%lu 超时=%lu 需复位=%lu\r\n"
#else
  #define NET_L_DIAG    "[NET] diag uart_rx=%lu buf=%lu parsed=%lu lines=%lu echo=%lu unk=%lu toolong=%lu stale=%lu uart_tx=%lu txfail=%lu to=%lu reset=%lu\r\n"
#endif

/* 连接抖动窗口：刚报 WIFI GOT IP / MQTTCONNECTED 之后，模块可能补发一条旧连接的
   DISCONNECT。窗口内的 DISCONNECT 只计数不当真，窗口外才走掉线恢复，避免
   AT+CWJAP 期间的自激重连（现场现象：连上→断开→再连，一直重复）。 */
#define NET_SETTLE_MS  3000U

/* 步骤编号（失败重试与退避后按 s_step 续跑，不必从 AT 重新开始） */
enum
{
    NET_STEP_PROBE = 0,
    NET_STEP_ECHO_OFF,
    NET_STEP_GMR,
    NET_STEP_SYSSTORE,
    NET_STEP_CWMODE,
    NET_STEP_JOIN,
    NET_STEP_CIPSTA,
    /* 拿到 IP 后先把模块里可能残留的旧 MQTT 会话清掉：MCU 复位而 ESP 仍带
       电时旧连接还在，此时 AT+MQTTUSERCFG 会直接回 ERROR，步骤机就永久卡在
       建连前的配置步骤上（现场表现：步骤=7、fail 一路涨、服务器一直离线）。 */
    NET_STEP_MQTT_CLEAN,
    NET_STEP_MQTT_USERCFG,
    NET_STEP_MQTT_CONNCFG,
    NET_STEP_MQTT_CONN,
    NET_STEP_MQTT_SUB
};

/* 可观察量（Watch 里直接看，不必停 CPU） ------------------------------------*/
/** 网络任务句柄；创建成功后由 App_Net_Create 写入，Watch 里可见 */
TaskHandle_t           g_app_net_task      = NULL;
/** 联网状态机当前状态（APP_NET_STATE_*：OFF/WAIT_WIFI_CFG/WAIT_BROKER_CFG/PROBING/JOINING/MQTT_CONNECTING/MQTT_SUBSCRIBING/READY/BACKOFF/NEED_RESET） */
volatile uint8_t       g_app_net_state     = (uint8_t)APP_NET_STATE_OFF;
/** 当前 AT 步骤号（NET_STEP_*，0..11），步骤机与日志共用 */
volatile uint8_t       g_app_net_step      = 0U;
/** 最近取得的 IPv4 地址（网络字节序）；0 = 尚未取得 */
volatile uint32_t      g_app_net_ip        = 0U;
/** 1 = Wi-Fi 已加入（以 AT+CWJAP 的 OK 为准）；0 = 未加入 */
volatile uint8_t       g_app_net_wifi_ok   = 0U;
/** 1 = MQTT 已连接（以 AT+MQTTCONN 的 OK 为准）；0 = 未连接 */
volatile uint8_t       g_app_net_mqtt_ok   = 0U;
/** 累计收到的下行 MQTT 消息条数（16 位回绕后仍在 u32 内累加，仅统计用） */
volatile uint32_t      g_app_net_rx_msgs   = 0U;
/** 累计成功发布（等到的 +MQTTPUB:OK）条数 */
volatile uint32_t      g_app_net_tx_ok     = 0U;
/** 累计命令超时次数（含 RAW 半途超时） */
volatile uint32_t      g_app_net_timeouts  = 0U;
/** 网络任务栈历史最小剩余（words），由 Net_UpdateStack 周期刷新 */
volatile uint16_t      g_app_net_stack_min = 0U;

/* 私有变量 ------------------------------------------------------------------*/
/** 1 = App_Net_Start 已完成初始化（入口幂等保护） */
static uint8_t  s_inited      = 0U;
/** 当前步骤（NET_STEP_*）；失败重试与退避后从这里续跑，不从 AT 重来 */
static uint8_t  s_step        = (uint8_t)NET_STEP_PROBE;
/** 当前步骤已失败重试次数（0..APP_NET_RETRY_MAX，超过即进入退避） */
static uint8_t  s_retry       = 0U;
/** 1 = 已成功订阅 APP_NET_MQTT_SUB_TOPIC；0 = 未订阅 */
static uint8_t  s_sub_ok      = 0U;
/** 1 = 配置非法（SSID/Broker 为空或含 CR/LF），停在等待配置状态不硬连 */
static uint8_t  s_cfg_error   = 0U;
/** 当前退避秒数（1..30，指数增长），连接成功或重新启动流程时清零 */
static uint8_t  s_backoff_s   = 0U;
/** 1 = 发布事务进行中（等 '>' 或等 PUB OK），期间不插入其它 AT 命令 */
static uint8_t  s_pub_active  = 0U;
/** 1 = 发布槽里已有待发数据；最后置位，代表「数据已就绪、长度已定」 */
static volatile uint8_t s_pub_pending = 0U;
/** 待发数据字节数（<= APP_NET_PUB_PAYLOAD_MAX），s_pub_pending 置位前写入 */
static uint16_t s_pub_len     = 0U;

/** 当前 AT 事务的开始时刻（tick），Net_CheckTimeout 用它判超时 */
static TickType_t s_txn_start    = 0U;
/** 退避起点（tick）；退避未到期前 Net_CheckBackoff 不发命令 */
static TickType_t s_backoff_tick = 0U;

/** 命令事务成功标志：AT 层置 1，Net_HandleResult 取走后清 0 */
static volatile uint8_t s_txn_ok        = 0U;
/** 命令事务失败标志（ERROR/FAIL/RAW 半途失败）：AT 层置 1，任务取走后清 0 */
static volatile uint8_t s_txn_fail      = 0U;
/** READY URC 到达标志（模块重启后重新就绪） */
static volatile uint8_t s_evt_ready     = 0U;
/** Wi-Fi 掉线 URC 到达标志，由 Net_HandleEvents 折算成恢复动作 */
static volatile uint8_t s_evt_wifi_down = 0U;
/** MQTT 掉线 URC 到达标志，由 Net_HandleEvents 折算成恢复动作 */
static volatile uint8_t s_evt_mqtt_down = 0U;

/* 待恢复原因：掉线事件可能在旧事务（发布/命令）进行中到达，
   此时不能立刻发命令（会插进等 '>' 的 RAW 事务里），先记下来，
   等 AT 层空闲后再走恢复流程，避免事件被直接丢掉导致永久卡在 READY。 */
/** 1 = Wi-Fi 待恢复（掉线在事务进行中到达时先记下，空闲后再走恢复流程） */
static uint8_t s_recover_wifi = 0U;
/** 1 = MQTT 待恢复（同上，只重连 MQTT、不重新入网） */
static uint8_t s_recover_mqtt = 0U;

/* 延迟重试：超时后若 AT 层还处在迟到应答隔离窗口内，立刻重发会让旧应答
   顶掉新事务，所以先把重试挂起，等窗口过期（Net_ServiceRetry）再发。 */
/** 1 = 有一步被挂起，等迟到应答隔离窗口过期后再重发 */
static uint8_t    s_retry_pending = 0U;
/** 挂起重试的记录时刻（tick），供 Net_ServiceRetry 判窗口是否已过 */
static TickType_t s_retry_tick    = 0U;

/* 连接状态时间戳：记录 Wi-Fi / MQTT 最近一次"状态变化"的时刻（连上或掉线都算）。
   用途一：AT+CWJAP / AT+MQTTCONN 期间模块会先补一条 DISCONNECT（切换旧连接的
   尾巴），窗口内的这条 URC 不能触发立即重连，否则自激成"连上→断开→再连"。
   用途二：窗口过后若发现真的没连上，再发起一次恢复，保证不会永久卡住。 */
/** Wi-Fi 状态最近一次变化的时刻（tick），NET_SETTLE_MS 抖动窗口的起点 */
static uint32_t s_wifi_state_tick = 0U;
/** MQTT 状态最近一次变化的时刻（tick），NET_SETTLE_MS 抖动窗口的起点 */
static uint32_t s_mqtt_state_tick = 0U;

/** 累计成功完成的 AT 命令条数（日志用） */
static uint32_t s_cmds_ok      = 0U;
/** 累计失败的 AT 命令条数（日志用） */
static uint32_t s_cmds_fail    = 0U;
/** 累计 Wi-Fi 掉线次数 */
static uint32_t s_wifi_downs   = 0U;
/** 累计 MQTT 掉线次数 */
static uint32_t s_mqtt_downs   = 0U;
/** 累计发起的重连流程次数 */
static uint32_t s_reconnects   = 0U;
/** 累计收到的下行字节数 */
static uint32_t s_rx_bytes     = 0U;
/** 累计发送失败次数（Net_Tx 返回值小于请求长度） */
static uint32_t s_tx_fail      = 0U;
/** 发布槽被占用而丢弃的提交次数（返回 BUSY） */
static uint32_t s_tx_busy_drop = 0U;
/** 网络任务主循环累计圈数（判断任务是否在跑） */
static uint32_t s_loop_count   = 0U;

/* 发布槽：调用者写入，网络任务取走；s_pub_pending 最后置位代表"数据已就绪" */
/** 发布槽主题缓冲（APP_NET_PUB_TOPIC_MAX 字节，含结尾 '\0'），调用者提交时拷入 */
static char     s_pub_topic[APP_NET_PUB_TOPIC_MAX];
/** 发布槽载荷缓冲（APP_NET_PUB_PAYLOAD_MAX 字节），原始字节不做文本转换 */
static uint8_t  s_pub_data[APP_NET_PUB_PAYLOAD_MAX];

/* 最近一条下行消息（调试/后续业务扩展用，不参与协议） */
/** 最近一条下行消息的主题（APP_NET_PUB_TOPIC_MAX 字节），超出截断 */
static char     s_last_topic[APP_NET_PUB_TOPIC_MAX];
/** 最近一条下行消息的载荷（APP_NET_PUB_PAYLOAD_MAX 字节），超出截断 */
static uint8_t  s_last_msg[APP_NET_PUB_PAYLOAD_MAX];
/** 最近一条下行消息的有效载荷长度（byte，0..APP_NET_PUB_PAYLOAD_MAX） */
static uint16_t s_last_msg_len = 0U;

#if (APP_NET_LOG_ENABLE != 0)
/** 周期状态日志/诊断行缓冲（256 byte），只在网络任务内使用 */
static char s_log_line[256];
#endif
/* 里程碑日志专用缓冲：与 APP_NET_LOG_ENABLE 无关，
   否则关掉周期日志时这些 snprintf 会指向未声明的缓冲，直接编译不过。 */
/** 里程碑（状态跃迁）日志行缓冲（256 byte），与 APP_NET_LOG_ENABLE 无关 */
static char s_msg_line[256];

/* 私有函数声明 --------------------------------------------------------------*/
static void     Net_Task(void *pvParameters);
static void     Net_Start(void);
static void     Net_Log(uint8_t force);
static void     Net_PrintLine(const char *text);
static void     Net_LogDiag(void);
static void     Net_OnEspEvent(Esp01s_Event_t evt, const char *topic, const uint8_t *payload, uint16_t len);
static void     Net_OnSubRecv(const char *topic, const uint8_t *payload, uint16_t len);
static void     Net_OnUnknownLine(const char *line);
static uint8_t  Net_SendStep(void);
static void     Net_StepDone(uint8_t ok);
static void     Net_RetryOrBackoff(void);
static void     Net_ServiceRetry(void);
static uint32_t Net_NowMs(void);
static void     Net_GoReady(void);
static void     Net_CheckTimeout(void);
static void     Net_HandleResult(void);
static void     Net_HandleEvents(void);
static void     Net_BeginRecover(void);
static void     Net_CheckBackoff(void);
static void     Net_ServicePublish(void);
static void     Net_UpdateStack(void);
static uint8_t  Net_Active(void);
static uint8_t  Net_HasIllegal(const char *text);
static uint32_t Net_ParseIpv4(const char *text);
static void     Net_IpToStr(uint32_t ip, char *out, uint32_t cap);
static const char *Net_ClientId(void);
static uint16_t Net_Tx(const uint8_t *data, uint16_t len);

/* ========================================================================== */
/* 小工具                                                                     */
/* ========================================================================== */
/**
 * @brief 检查字符串是否含会破坏 AT 语法的字符。
 *
 * @param[in] text 以 '\0' 结尾的字符串，不可为 NULL
 * @return 1=含 '\r' 或 '\n'；0=合法
 * @note 只由网络任务在拼 AT 命令前调用，避免 SSID/主题把命令行截断。
 */
static uint8_t Net_HasIllegal(const char *text)
{
    while (*text != '\0')
    {
        if ((*text == '\r') || (*text == '\n'))
        {
            return 1U;
        }
        text++;
    }
    return 0U;
}
/**
 * @brief 从 AT 应答文本中解析点分十进制 IPv4。
 *
 * @param[in] text 含点分十进制地址的文本，不可为 NULL
 * @return 解析到的地址（主机字节序）；0=未找到或格式非法
 * @note 只认四段 0..255 且段间必须是 '.'，任一段越界立即返回 0。
 */
static uint32_t Net_ParseIpv4(const char *text)
{
    uint32_t ip = 0U;
    uint8_t  i;

    for (i = 0U; i < 4U; i++)
    {
        uint32_t value = 0U;
        uint8_t  digits = 0U;

        while ((*text >= '0') && (*text <= '9'))
        {
            value = (value * 10U) + (uint32_t)(*text - '0');
            text++;
            digits++;
        }
        if ((digits == 0U) || (value > 255U))
        {
            return 0U;
        }
        ip = (ip << 8) | value;
        if (i < 3U)
        {
            if (*text != '.')
            {
                return 0U;
            }
            text++;
        }
    }
    return ip;
}
/**
 * @brief 把 32 位地址转成点分十进制文本。
 *
 * @param[in] ip 地址（网络字节序）；0 表示无地址，输出 "-"
 * @param[out] out 输出缓冲
 * @param[in] cap out 的字节容量（>=2 才写）
 * @note out 为 NULL 或 cap<2 时不写任何字节；写入内容保证以 '\0' 结尾。
 */
static void Net_IpToStr(uint32_t ip, char *out, uint32_t cap)
{
    if (out == NULL)
    {
        return;
    }
    if ((ip == 0U) || (cap < 2U))
    {
        if (cap >= 2U)
        {
            out[0] = '-';
            out[1] = '\0';
        }
        return;
    }
    (void)snprintf(out, (size_t)cap, "%u.%u.%u.%u",
                   (unsigned int)((ip >> 24) & 0xFFU), (unsigned int)((ip >> 16) & 0xFFU),
                   (unsigned int)((ip >> 8) & 0xFFU), (unsigned int)(ip & 0xFFU));
}
/**
 * @brief 取 MQTT 客户端 ID。
 *
 * @return 配置里的 ID；配置为空时返回由 MCU 96 位唯一 ID 低 32 位拼出的静态 "dshXXXXXXXX"
 * @note 返回静态存储，首次调用才生成；只在网络任务里使用。
 */
static const char *Net_ClientId(void)
{
    static char s_cid[24];

    if (APP_NET_MQTT_CLIENT_ID[0] != '\0')
    {
        return APP_NET_MQTT_CLIENT_ID;
    }
    if (s_cid[0] == '\0')
    {
        uint32_t uid = *(const volatile uint32_t *)0x1FFF7A10U;
        (void)snprintf(s_cid, sizeof(s_cid), "dsh%08lX", (unsigned long)uid);
    }
    return s_cid;
}
/**
 * @brief 单调递增的毫秒计数，供 AT 层给迟到应答隔离窗口设上限。
 *
 * @return 毫秒数（tick × portTICK_PERIOD_MS）
 * @note 约 49.7 天回绕，只用于短窗口的差值比较；任务与中断上下文均可调用。
 */
static uint32_t Net_NowMs(void)
{
    return (uint32_t)xTaskGetTickCount() * (uint32_t)portTICK_PERIOD_MS;
}
/**
 * @brief 把数据交给 AT 层发送（ESP01S 的发送回调）。
 *
 * @param[in] data 待发送字节，不可为 NULL
 * @param[in] len 字节数（0 时直接返回 0）
 * @return 实际交给串口发送缓冲的字节数；小于 len 表示缓冲满，剩余需重发
 * @note 只写 Usart3 发送缓冲、不阻塞等待；任务上下文调用。
 */
static uint16_t Net_Tx(const uint8_t *data, uint16_t len)
{
    return Usart3_Write(data, len);
}

/* ========================================================================== */
/* 日志                                                                       */
/* ========================================================================== */
/**
 * @brief 输出限频状态日志。
 *
 * @param[in] force 非 0=忽略限频立即输出；0=到周期或状态变化才输出
 * @note 有界拼串后一次写出，避免多任务日志交错；APP_NET_LOG_ENABLE=0 时函数体编译为空。
 */
static void Net_Log(uint8_t force)
{
#if (APP_NET_LOG_ENABLE != 0)
    static uint8_t    s_last_state = 0xFFU;
    static TickType_t s_last_tick  = 0U;
    TickType_t now = xTaskGetTickCount();
    char ipbuf[16];

    if ((force == 0U) &&
        (s_last_state == g_app_net_state) &&
        ((TickType_t)(now - s_last_tick) < pdMS_TO_TICKS(APP_NET_LOG_PERIOD_MS)))
    {
        return;
    }
    s_last_state = g_app_net_state;
    s_last_tick  = now;

    Net_IpToStr(g_app_net_ip, ipbuf, sizeof(ipbuf));
    (void)snprintf(s_log_line, sizeof(s_log_line), NET_L_STATUS,
                   (unsigned int)g_app_net_state, (unsigned int)g_app_net_step,
                   (unsigned long)s_cmds_ok, (unsigned long)s_cmds_fail,
                   (unsigned long)g_app_net_timeouts, (unsigned long)s_reconnects,
                   (unsigned long)g_app_net_rx_msgs,
                   (unsigned long)g_app_net_tx_ok, (unsigned long)s_tx_fail, ipbuf);
    App_Log_Raw(s_log_line);
#else
    (void)force;
#endif
}
/**
 * @brief 立即输出一行里程碑日志（不限频）。
 *
 * @param[in] text 已格式化好的整行文本，含结尾 \r\n，可为 NULL（空操作）
 * @note 连上/断开/就绪这类关键时刻专用，不受 APP_NET_LOG_ENABLE 控制。
 */
static void Net_PrintLine(const char *text)
{
    /* 里程碑日志（连上/断开/就绪）不受 APP_NET_LOG_ENABLE 控制：
       它回答的是"到底连没连上"，关掉周期性状态日志时也必须保留，
       所以缓冲 s_msg_line 也是无条件声明的。 */
    if (text == NULL)
    {
        return;
    }
    App_Log_Raw(text);
}
/**
 * @brief 输出一行串口/解析统计诊断。
 *
 * @note 用于区分「字节根本没到 MCU」与「收到了但解析不认」；每 5000 ms 最多一行
 *       （NET_DIAG_PERIOD_MS）；APP_NET_LOG_ENABLE=0 时函数体编译为空。
 */
static void Net_LogDiag(void)
{
#if (APP_NET_LOG_ENABLE != 0)
    static uint8_t    s_inited    = 0U;
    static TickType_t s_last_tick = 0U;
    TickType_t     now = xTaskGetTickCount();
    Usart3_Stats_t us;
    Esp01s_Stats_t es;

    if ((s_inited != 0U) &&
        ((TickType_t)(now - s_last_tick) < pdMS_TO_TICKS(NET_DIAG_PERIOD_MS)))
    {
        return;
    }
    s_inited    = 1U;
    s_last_tick = now;

    Usart3_GetStats(&us);
    Esp01s_GetStats(&es);

    (void)snprintf(s_log_line, sizeof(s_log_line), NET_L_DIAG,
                   (unsigned long)us.dma_bytes,
                   (unsigned long)us.buffered,
                   (unsigned long)es.bytes_in,
                   (unsigned long)es.lines,
                   (unsigned long)es.echoes,
                   (unsigned long)es.unknown,
                   (unsigned long)es.line_too_long,
                   (unsigned long)es.stale_dropped,
                   (unsigned long)es.bytes_out,
                   (unsigned long)es.tx_fail,
                   (unsigned long)es.timeout,
                   (unsigned long)es.need_reset);
    App_Log_Raw(s_log_line);
#endif
}

/* ========================================================================== */
/* URC / 下行数据                                                             */
/* ========================================================================== */
/**
 * @brief 保存最近一条下行消息并更新接收统计。
 *
 * @param[in] topic 消息主题，可为 NULL（按空串处理）
 * @param[in] payload 消息内容，不可为 NULL（len>0 时逐字节拷贝）
 * @param[in] len 内容长度（byte），超过 APP_NET_PUB_PAYLOAD_MAX 时截断
 * @note AT 层回调上下文调用，只做有界拷贝与计数、不阻塞；末尾强制打一条状态日志。
 */
static void Net_OnSubRecv(const char *topic, const uint8_t *payload, uint16_t len)
{
    uint32_t i;

    if (len > APP_NET_PUB_PAYLOAD_MAX)
    {
        len = APP_NET_PUB_PAYLOAD_MAX;
    }
    for (i = 0U; i < len; i++)
    {
        s_last_msg[i] = payload[i];
    }
    s_last_msg_len = len;
    g_app_net_rx_msgs++;
    s_rx_bytes += len;

    if (topic == NULL)
    {
        topic = "";
    }
    for (i = 0U; i + 1U < APP_NET_PUB_TOPIC_MAX; i++)
    {
        s_last_topic[i] = topic[i];
        if (topic[i] == '\0')
        {
            break;
        }
    }
    s_last_topic[APP_NET_PUB_TOPIC_MAX - 1U] = '\0';
    Net_Log(1U);
}
/**
 * @brief 从无法归类的应答行里补捞 +CIPSTA:ip: 地址。
 *
 * @param[in] line 原始应答行，可为 NULL
 * @note 只处理含 +CIPSTA:ip:"..." 的行；地址变化才打印。模块版本差异导致
 *       AT+CIPSTA? 归不了类时，靠这里兜住 IP。
 */
static void Net_OnUnknownLine(const char *line)
{
    const char *p;
    uint32_t ip;

    if (line == NULL)
    {
        return;
    }
    p = strstr(line, "+CIPSTA:ip:");
    if (p == NULL)
    {
        return;
    }
    p = strchr(p, '"');
    if (p == NULL)
    {
        return;
    }
    ip = Net_ParseIpv4(p + 1);
    if ((ip != 0U) && (ip != g_app_net_ip))
    {
        char ipbuf[16];

        g_app_net_ip = ip;
        Net_IpToStr(ip, ipbuf, sizeof(ipbuf));
        (void)snprintf(s_msg_line, sizeof(s_msg_line), NET_L_IP_OK, ipbuf);
        Net_PrintLine(s_msg_line);
    }
}
/**
 * @brief AT 层事件回调：把 URC 与事务结果转成任务侧标志与计数。
 *
 * @param[in] evt 事件类型（Esp01s_Event_t）
 * @param[in] topic 事件附带主题；UNKNOWN 时整行文本放在这里，可为 NULL
 * @param[in] payload 事件附带数据，可为 NULL
 * @param[in] len 数据长度（byte）
 * @note 在 AT 层（串口中断/解析上下文）调用，只置标志与做有界拷贝，不阻塞、不申请内存；
 *       业务处理一律留给网络任务，避免中断里长时间占用。
 */
static void Net_OnEspEvent(Esp01s_Event_t evt, const char *topic, const uint8_t *payload, uint16_t len)
{
    switch (evt)
    {
    case ESP01S_EVT_WIFI_UP:
        break;                          /* 入网成功以 AT+CWJAP 的 OK 为准 */
    case ESP01S_EVT_WIFI_DOWN:
        s_evt_wifi_down = 1U;
        break;
    case ESP01S_EVT_MQTT_UP:
        break;                          /* 连接成功以 AT+MQTTCONN 的 OK 为准 */
    case ESP01S_EVT_MQTT_DOWN:
        s_evt_mqtt_down = 1U;
        break;
    case ESP01S_EVT_READY:
        s_evt_ready = 1U;
        break;
    case ESP01S_EVT_SUBRECV:
        Net_OnSubRecv(topic, payload, len);
        break;
    case ESP01S_EVT_UNKNOWN:
        /* UNKNOWN 时 bsp 把整行文本放在 topic 参数里 */
        Net_OnUnknownLine(topic);
        break;
    case ESP01S_EVT_OK:
        /* 命令事务成功：置标志交给 Net_HandleResult 推进步骤机。
           注意：RAW 发布的“准备收数据 OK”不会走到这里（bsp 内部识别为 PROMPT 前奏）。 */
        s_txn_ok = 1U;
        break;
    case ESP01S_EVT_FAIL:
        /* 模块回 ERROR/FAIL 或 RAW 半途失败：交给 Net_HandleResult 退避/重试 */
        s_txn_fail = 1U;
        break;
    default:
        /* PROMPT / PUB_OK / PUB_FAIL / WIFI_UP / MQTT_UP 由命令状态与 URC 各自处理，避免两套记账打架 */
        break;
    }
}

/* ========================================================================== */
/* 步骤机                                                                     */
/* ========================================================================== */
/**
 * @brief 判断当前状态是否处于连接流程中或已就绪。
 *
 * @return 1=探测/入网/MQTT 建连/订阅/READY/退避中；0=关闭、等待配置或需复位
 * @note 用于决定掉线 URC 是否触发自动重连；只读 g_app_net_state。
 */
static uint8_t Net_Active(void)
{
    uint8_t st = g_app_net_state;

    if ((st == (uint8_t)APP_NET_STATE_PROBING) ||
        (st == (uint8_t)APP_NET_STATE_JOINING) ||
        (st == (uint8_t)APP_NET_STATE_MQTT_CONNECTING) ||
        (st == (uint8_t)APP_NET_STATE_MQTT_SUBSCRIBING) ||
        (st == (uint8_t)APP_NET_STATE_READY) ||
        (st == (uint8_t)APP_NET_STATE_BACKOFF))
    {
        return 1U;
    }
    return 0U;
}
/**
 * @brief 按 s_step 发一条 AT 命令并更新进行中状态。
 *
 * @return 1=已发出；0=未发出（参数非法、需复位或需挂起重试，调用方不得重试）
 * @note 同一时刻只允许一条命令在途；迟到应答窗口内返回 0 并置 s_retry_pending，
 *       由 Net_ServiceRetry 在窗口过期后重发。
 */
static uint8_t Net_SendStep(void)
{
    uint8_t sent = 0U;

    g_app_net_step = s_step;
    switch (s_step)
    {
    case NET_STEP_PROBE:
        g_app_net_state = (uint8_t)APP_NET_STATE_PROBING;
        if (s_retry == 0U)
        {
            Net_PrintLine(NET_L_AT_TRY);   /* 上电第一条：告诉用户现在在探模块 */
        }
        sent = Esp01s_Cmd_Probe();
        break;
    case NET_STEP_ECHO_OFF:
        g_app_net_state = (uint8_t)APP_NET_STATE_PROBING;
        sent = Esp01s_Cmd_EchoOff();
        break;
    case NET_STEP_GMR:
        g_app_net_state = (uint8_t)APP_NET_STATE_PROBING;
        sent = Esp01s_Cmd_Gmr();
        break;
    case NET_STEP_SYSSTORE:
        g_app_net_state = (uint8_t)APP_NET_STATE_PROBING;
        sent = Esp01s_Cmd_SysStoreOff();
        break;
    case NET_STEP_CWMODE:
        g_app_net_state = (uint8_t)APP_NET_STATE_PROBING;
        sent = Esp01s_Cmd_CwModeStation();
        break;
    case NET_STEP_JOIN:
        g_app_net_state = (uint8_t)APP_NET_STATE_JOINING;
        if (g_app_net_wifi_ok != 0U)
        {
            /* 已经连着 Wi-Fi：再发一次 AT+CWJAP 会让模块先断开重连，
               现场表现就是"连上→断开→再连"的循环。直接跳到查 IP。 */
            s_step = (uint8_t)NET_STEP_CIPSTA;
            sent = Esp01s_Cmd_CipStaQuery();
            break;
        }
        if (s_retry == 0U)
        {
            (void)snprintf(s_msg_line, sizeof(s_msg_line), NET_L_JOIN_TRY, APP_NET_WIFI_SSID);
            Net_PrintLine(s_msg_line);
        }
        sent = Esp01s_Cmd_CwJap(APP_NET_WIFI_SSID, APP_NET_WIFI_PASSWORD);
        break;
    case NET_STEP_CIPSTA:
        g_app_net_state = (uint8_t)APP_NET_STATE_JOINING;
        sent = Esp01s_Cmd_CipStaQuery();
        break;
    case NET_STEP_MQTT_CLEAN:
        g_app_net_state = (uint8_t)APP_NET_STATE_MQTT_CONNECTING;
        sent = Esp01s_Cmd_MqttClean();
        break;
    case NET_STEP_MQTT_USERCFG:
        g_app_net_state = (uint8_t)APP_NET_STATE_MQTT_CONNECTING;
        sent = Esp01s_Cmd_MqttUserCfg(Net_ClientId(), APP_NET_MQTT_USERNAME, APP_NET_MQTT_PASSWORD);
        break;
    case NET_STEP_MQTT_CONNCFG:
        g_app_net_state = (uint8_t)APP_NET_STATE_MQTT_CONNECTING;
        sent = Esp01s_Cmd_MqttConnCfg();
        break;
    case NET_STEP_MQTT_CONN:
        g_app_net_state = (uint8_t)APP_NET_STATE_MQTT_CONNECTING;
        if (g_app_net_mqtt_ok != 0U)
        {
            /* 已经连上 Broker：重复 AT+MQTTCONN 会把现有连接顶掉，
               直接跳到订阅，避免"连上→断开→再连"。 */
            if (APP_NET_MQTT_SUB_TOPIC[0] == '\0')
            {
                Net_GoReady();
                return 1U;
            }
            s_step = (uint8_t)NET_STEP_MQTT_SUB;
            sent = Esp01s_Cmd_MqttSub(APP_NET_MQTT_SUB_TOPIC);
            break;
        }
        if (s_retry == 0U)
        {
            (void)snprintf(s_msg_line, sizeof(s_msg_line), NET_L_MQTT_TRY, APP_NET_MQTT_HOST,
                           (unsigned int)APP_NET_MQTT_PORT);
            Net_PrintLine(s_msg_line);
        }
        sent = Esp01s_Cmd_MqttConn(APP_NET_MQTT_HOST, APP_NET_MQTT_PORT);
        break;
    case NET_STEP_MQTT_SUB:
        g_app_net_state = (uint8_t)APP_NET_STATE_MQTT_SUBSCRIBING;
        sent = Esp01s_Cmd_MqttSub(APP_NET_MQTT_SUB_TOPIC);
        break;
    default:
        g_app_net_state = (uint8_t)APP_NET_STATE_NEED_RESET;
        return 0U;
    }

    if (sent == 0U)
    {
        if (Esp01s_GetState() == ESP01S_CMD_NEED_RESET)
        {
            g_app_net_state = (uint8_t)APP_NET_STATE_NEED_RESET;
        }
        else if (Esp01s_GuardBusy() != 0U)
        {
            /* 只是还没躲开上一条的迟到应答，不是参数问题：
               挂起重试，等隔离窗口过期后由 Net_ServiceRetry 再发。 */
            s_retry_pending = 1U;
            s_retry_tick    = xTaskGetTickCount();
            return 0U;
        }
        else
        {
            /* 参数被拒（含 CR/LF、引号、超长）：不是模块问题，重试没有意义 */
            s_cfg_error = 1U;
            g_app_net_state = (s_step == NET_STEP_JOIN) ? (uint8_t)APP_NET_STATE_WAIT_WIFI_CFG
                                                         : (uint8_t)APP_NET_STATE_WAIT_BROKER_CFG;
        }
        Net_Log(1U);
        return 0U;
    }

    s_retry_pending = 0U;               /* 命令已真正发出，挂起的重试作废 */
    s_txn_start = xTaskGetTickCount();
    Net_Log(1U);
    return 1U;
}
/**
 * @brief 进入 READY 状态：置位就绪标志并打印连接摘要。
 *
 * @note 同时清零重试计数、退避秒数、挂起重试与待恢复标记。
 */
static void Net_GoReady(void)
{
    char        ipbuf[16];
    const char *sub = (APP_NET_MQTT_SUB_TOPIC[0] != '\0') ? APP_NET_MQTT_SUB_TOPIC : "(none)";

    s_retry     = 0U;
    s_backoff_s = 0U;
    s_recover_wifi = 0U;            /* 已经就绪：之前登记的恢复请求全部作废 */
    s_recover_mqtt = 0U;
    s_retry_pending = 0U;
    g_app_net_state = (uint8_t)APP_NET_STATE_READY;
    Net_IpToStr(g_app_net_ip, ipbuf, sizeof(ipbuf));
    (void)snprintf(s_msg_line, sizeof(s_msg_line), NET_L_READY, sub, ipbuf);
    Net_PrintLine(s_msg_line);
    Net_Log(1U);
}
/**
 * @brief 一条命令有了结果：推进流程，或重试/退避。
 *
 * @param[in] ok 1=该步成功；0=失败（GMR/CIPSTA/MQTTCLEAN/MQTTCONNCFG 的失败被容忍）
 * @note 成功时按 s_step 推进并立刻发下一条；失败时同一步重试或进入退避。
 */
static void Net_StepDone(uint8_t ok)
{
    uint8_t tolerate = 0U;

    /* GMR(版本信息)、CIPSTA(IP 查询)、MQTTCLEAN(旧会话清理)、MQTTCONNCFG(默认参数)
       失败都不影响主流程 */
    if ((s_step == NET_STEP_GMR) || (s_step == NET_STEP_CIPSTA) ||
        (s_step == NET_STEP_MQTT_CLEAN) || (s_step == NET_STEP_MQTT_CONNCFG))
    {
        tolerate = 1U;
    }

    if (ok == 0U)
    {
        if (tolerate == 0U)
        {
            if (s_step == NET_STEP_JOIN)
            {
                g_app_net_wifi_ok = 0U;
                g_app_net_ip      = 0U;
            }
            if (s_step >= (uint8_t)NET_STEP_MQTT_USERCFG)
            {
                g_app_net_mqtt_ok = 0U;
                s_sub_ok          = 0U;
            }
            /* 现场诊断：把"哪一步失败、准备第几次重试"直接打出来，
               否则日志里只有计数变化，看不出是入网失败还是建连失败。 */
            if (s_step == NET_STEP_JOIN)
            {
                (void)snprintf(s_msg_line, sizeof(s_msg_line), NET_L_JOIN_FAIL,
                               APP_NET_WIFI_SSID, (unsigned long)(s_retry + 1U));
                Net_PrintLine(s_msg_line);
            }
            else if (s_step == NET_STEP_MQTT_CONN)
            {
                (void)snprintf(s_msg_line, sizeof(s_msg_line), NET_L_MQTT_FAIL,
                               APP_NET_MQTT_HOST, (unsigned int)APP_NET_MQTT_PORT,
                               (unsigned long)(s_retry + 1U));
                Net_PrintLine(s_msg_line);
            }
            if (s_step == NET_STEP_MQTT_USERCFG)
            {
                /* 配置命令被拒：下次重试回到清理步骤，先 AT+MQTTCLEAN=0
                   再重新配置，避免在同一个 ERROR 上空转两次。 */
                s_step = (uint8_t)NET_STEP_MQTT_CLEAN;
            }
            Net_RetryOrBackoff();
            return;
        }
        s_cmds_fail++;   /* 容忍的失败也记一笔，方便现场判断模块固件是否老了 */
    }
    else
    {
        s_cmds_ok++;
    }

    switch (s_step)
    {
    case NET_STEP_PROBE:
        /* 串口通了：这条打出来说明 PB10/PB11、波特率、CH_PD 都是好的 */
        Net_PrintLine(NET_L_AT_OK);
        break;
    case NET_STEP_JOIN:
        g_app_net_wifi_ok = 1U;
        s_wifi_state_tick    = Net_NowMs();     /* 抖动窗口起算点 */
        s_recover_wifi    = 0U;         /* 入网已成功：入网过程中攒下的恢复请求作废 */
        (void)snprintf(s_msg_line, sizeof(s_msg_line), NET_L_WIFI_OK, APP_NET_WIFI_SSID);
        Net_PrintLine(s_msg_line);
        break;
    case NET_STEP_MQTT_CONN:
        g_app_net_mqtt_ok = 1U;
        s_mqtt_state_tick    = Net_NowMs();     /* 抖动窗口起算点 */
        s_recover_mqtt    = 0U;         /* 建连已成功：期间攒下的恢复请求作废 */
        (void)snprintf(s_msg_line, sizeof(s_msg_line), NET_L_MQTT_OK, APP_NET_MQTT_HOST,
                       (unsigned int)APP_NET_MQTT_PORT, Net_ClientId());
        Net_PrintLine(s_msg_line);
        if (APP_NET_MQTT_SUB_TOPIC[0] == '\0')
        {
            Net_GoReady();          /* 没配订阅主题：连上就算就绪，但发布仍会被拒 */
            return;
        }
        s_step = (uint8_t)NET_STEP_MQTT_SUB;
        (void)Net_SendStep();
        return;
    case NET_STEP_MQTT_SUB:
        s_sub_ok = 1U;
        Net_GoReady();
        return;
    default:
        break;
    }

    s_step++;
    (void)Net_SendStep();
}
/**
 * @brief 一步失败后的处理：同一步重试，超上限就进入退避。
 *
 * @note 重试上限 APP_NET_RETRY_MAX；退避秒数从 BACKOFF_MIN_S(1 s) 起翻倍，
 *       夹在 BACKOFF_MAX_S(30 s)；隔离窗口未过时只挂起重试，由 Net_ServiceRetry 补发。
 */
static void Net_RetryOrBackoff(void)
{
    s_cmds_fail++;
    s_retry++;
    if (s_retry <= APP_NET_RETRY_MAX)
    {
        if (Esp01s_GuardBusy() != 0U)
        {
            /* 刚超时不久：上一条命令的应答可能还在路上。此时立刻重发，
               迟到的旧 OK 会正好落进新事务并把它"完成"掉（通用 OK 没有
               事务编号，无法事后区分），所以先把重试挂起，等隔离窗口过期。 */
            s_retry_pending = 1U;
            s_retry_tick    = xTaskGetTickCount();
            return;
        }
        (void)Net_SendStep();
        return;
    }

    s_retry = 0U;
    if (s_backoff_s == 0U)
    {
        s_backoff_s = (uint8_t)APP_NET_BACKOFF_MIN_S;
    }
    else
    {
        uint32_t next = (uint32_t)s_backoff_s * 2U;
        s_backoff_s = (next > (uint32_t)APP_NET_BACKOFF_MAX_S) ? (uint8_t)APP_NET_BACKOFF_MAX_S
                                                               : (uint8_t)next;
    }
    s_backoff_tick  = xTaskGetTickCount();
    g_app_net_state = (uint8_t)APP_NET_STATE_BACKOFF;
    Net_Log(1U);
}
/**
 * @brief 处理被挂起的重试：隔离窗口过期后重发当前步骤。
 *
 * @note 窗口未过期、或 AT 层仍有事务在途时保持挂起，下一拍再看：既不让旧应答
 *       污染新事务，也不永久丢掉这次重试。已进退避/关闭/等配置/需复位则丢弃。
 */
static void Net_ServiceRetry(void)
{
    if (s_retry_pending == 0U)
    {
        return;
    }
    if ((Net_Active() == 0U) || (g_app_net_state == (uint8_t)APP_NET_STATE_BACKOFF))
    {
        /* 已经进入退避/关闭/等配置/需复位：挂起的重试没有意义，丢掉，
           交给退避或人工处理，避免退避结束后被旧重试抢先发一条命令。 */
        s_retry_pending = 0U;
        return;
    }
    if ((TickType_t)(xTaskGetTickCount() - s_retry_tick) <
        pdMS_TO_TICKS((uint32_t)ESP01S_STALE_GUARD_MS + 50U))
    {
        return;                         /* 窗口还没过去，继续等 */
    }
    if (Esp01s_GuardBusy() != 0U)
    {
        return;                         /* 窗口仍在（时间源未生效），下一拍再看 */
    }
    if (Esp01s_IsBusy() != 0U)
    {
        return;                         /* 已有事务在途，等它结束 */
    }
    s_retry_pending = 0U;
    (void)Net_SendStep();
}
/**
 * @brief 退避到期就从第一步重新开始连接流程。
 *
 * @note Wi-Fi 仍在时只重来 MQTT 三连（先降级 mqtt_ok、从 CLEAN 步骤起步），
 *       否则从 PROBE 重来；s_reconnects 自增。
 */
static void Net_CheckBackoff(void)
{
    TickType_t now;
    uint32_t wait_ms;

    if (g_app_net_state != (uint8_t)APP_NET_STATE_BACKOFF)
    {
        return;
    }
    now     = xTaskGetTickCount();
    wait_ms = (uint32_t)s_backoff_s * 1000U;
    if ((TickType_t)(now - s_backoff_tick) < pdMS_TO_TICKS(wait_ms))
    {
        return;
    }

    s_reconnects++;
    if (g_app_net_wifi_ok != 0U)
    {
        /* Wi-Fi 还在：只重来 MQTT 三连。退避的本意就是整段重建，
           所以必须把 MQTT 连接标志降级，否则 Net_SendStep() 会认为
           "已经连着"而跳过 AT+MQTTCONN，只重发一条注定失败的订阅。 */
        g_app_net_mqtt_ok = 0U;
        s_sub_ok          = 0U;
        /* 从清理步骤重来：上一轮可能有半死的会话留在模块里，
           不清掉 AT+MQTTUSERCFG 会一直回 ERROR。 */
        s_step = (uint8_t)NET_STEP_MQTT_CLEAN;
    }
    else
    {
        s_step = (uint8_t)NET_STEP_PROBE;
    }
    (void)Net_SendStep();
}

/* ========================================================================== */
/* 事务 / 事件 / 超时                                                         */
/* ========================================================================== */
/**
 * @brief 检查在途事务是否超时：普通命令、入网、MQTT 连接与发布分别计时。
 *
 * @note 发布走 APP_NET_PUB_TIMEOUT_MS，入网走 APP_NET_JOIN_TIMEOUT_MS，
 *       其余按普通命令超时；只置失败标记，由 Net_HandleResult 统一收尾。
 */
static void Net_CheckTimeout(void)
{
    TickType_t now;
    uint32_t   limit_ms;

    if (Esp01s_IsBusy() == 0U)
    {
        return;
    }
    now = xTaskGetTickCount();
    if (s_pub_active != 0U)
    {
        limit_ms = (uint32_t)APP_NET_PUB_TIMEOUT_MS;
    }
    else if (s_step == (uint8_t)NET_STEP_JOIN)
    {
        limit_ms = (uint32_t)APP_NET_JOIN_TIMEOUT_MS;
    }
    else if (s_step == (uint8_t)NET_STEP_MQTT_CONN)
    {
        limit_ms = (uint32_t)APP_NET_MQTT_TIMEOUT_MS;
    }
    else
    {
        limit_ms = (uint32_t)APP_NET_CMD_TIMEOUT_MS;
    }

    if ((TickType_t)(now - s_txn_start) < pdMS_TO_TICKS(limit_ms))
    {
        return;
    }

    g_app_net_timeouts++;
    Esp01s_Timeout();
    s_txn_fail = 1U;   /* 交给 Net_HandleResult 统一处理：退避/重试/需复位 */
}
/**
 * @brief 消费 AT 层结果标志：发布事务交由发布流程，其余按步骤推进或重试。
 *
 * @note 两个标志取走后立即清 0；NEED_RESET 一律转需复位态并作废在途发布。
 *       发布失败会降级 mqtt_ok，逼恢复流程真发 AT+MQTTCONN 重建。
 */
static void Net_HandleResult(void)
{
    uint8_t ok;
    uint8_t was_pub;

    if ((s_txn_ok == 0U) && (s_txn_fail == 0U))
    {
        return;
    }
    ok      = (s_txn_ok != 0U) ? 1U : 0U;
    s_txn_ok   = 0U;
    s_txn_fail = 0U;
    was_pub = s_pub_active;

    if (Esp01s_GetState() == ESP01S_CMD_NEED_RESET)
    {
        if (was_pub != 0U)
        {
            s_pub_active  = 0U;
            s_pub_pending = 0U;
            s_tx_fail++;
        }
        g_app_net_state = (uint8_t)APP_NET_STATE_NEED_RESET;
        Net_Log(1U);
        return;
    }

    if (was_pub != 0U)
    {
        s_pub_active  = 0U;
        s_pub_pending = 0U;
        if (ok != 0U)
        {
            g_app_net_tx_ok++;
        }
        else
        {
            s_tx_fail++;
            /* 发布失败说明这条 TCP/MQTT 连接已经不可信（模块可能自己掉了，
               但 URC 没送到我们手里）。把连接标志降级，让恢复流程走真正的
               AT+MQTTCONN 重建，而不是被"已连上"骗过去只重发订阅。 */
            g_app_net_mqtt_ok  = 0U;
            s_sub_ok           = 0U;
            s_mqtt_state_tick  = Net_NowMs();
        }
        Net_Log(1U);
        return;
    }

    Net_StepDone(ok);
}
/**
 * @brief 在 AT 层空闲时执行挂起的恢复（Wi-Fi 优先于 MQTT）。
 *
 * @note 旧事务未结束就直接返回；Wi-Fi 恢复会把 MQTT 一起重建，故同时清掉 mqtt 请求。
 */
static void Net_BeginRecover(void)
{
    if (Esp01s_IsBusy() != 0U)
    {
        return;                             /* 旧事务还没结束，等它自己收尾 */
    }

    if (s_recover_wifi != 0U)
    {
        s_recover_wifi = 0U;
        s_recover_mqtt = 0U;                /* Wi-Fi 重连会把 MQTT 一起重建 */
        s_step     = (uint8_t)NET_STEP_JOIN;
        s_retry    = 0U;
        s_txn_ok   = 0U;
        s_txn_fail = 0U;
        (void)Net_SendStep();
        return;
    }

    if (s_recover_mqtt != 0U)
    {
        s_recover_mqtt = 0U;
        s_step     = (uint8_t)NET_STEP_MQTT_CONN;
        s_retry    = 0U;
        s_txn_ok   = 0U;
        s_txn_fail = 0U;
        (void)Net_SendStep();
    }
}
/**
 * @brief 处理 URC 带来的状态变化：模块重启、Wi-Fi 掉线、MQTT 掉线。
 *
 * @note 掉线不立即重连：先用 NET_SETTLE_MS 抖动窗口滤掉 AT+CWJAP 的过程量，
 *       窗口过后仍没连上才置 s_recover_* 并交给 Net_BeginRecover。
 */
static void Net_HandleEvents(void)
{
    if (s_evt_ready != 0U)
    {
        s_evt_ready     = 0U;
        Net_PrintLine(NET_L_RST);
        Esp01s_Reset();
        g_app_net_wifi_ok = 0U;
        g_app_net_mqtt_ok = 0U;
        g_app_net_ip      = 0U;
        s_sub_ok          = 0U;

        /* 模块重启说明旧事务已经作废：把发布状态一起清掉，
           否则紧接着发出去的 PROBE 拿到 OK 时会被当成"旧发布的结果"吞掉，
           步骤机就停在原地不动了。 */
        if (s_pub_active != 0U)
        {
            s_tx_fail++;
        }
        s_pub_active  = 0U;
        s_pub_pending = 0U;

        /* NEED_RESET 也允许恢复：能收到 ready 说明模块确实重启过了。 */
        if (((Net_Active() != 0U) || (g_app_net_state == (uint8_t)APP_NET_STATE_NEED_RESET)) &&
            (Esp01s_IsBusy() == 0U))
        {
            s_recover_wifi = 0U;
            s_recover_mqtt = 0U;
            s_step     = (uint8_t)NET_STEP_PROBE;
            s_retry    = 0U;
            s_txn_ok   = 0U;
            s_txn_fail = 0U;
            (void)Net_SendStep();
        }
    }

    if (s_evt_wifi_down != 0U)
    {
        uint8_t was_ok = g_app_net_wifi_ok;

        s_evt_wifi_down = 0U;
        s_wifi_downs++;

        /* 不管这条 URC 是不是"切 AP 的过程量"，连接事实上已经断了，标志必须置真。
           但**不能在这里立刻重连**：AT+CWJAP 进行中模块必然先发一条 DISCONNECT，
           若立刻再排一次 CWJAP，就会自激成"连上→断开→再连"。
           重连推迟到"状态稳定 NET_SETTLE_MS 之后仍没连上"（见函数末尾）。 */
        g_app_net_wifi_ok = 0U;
        g_app_net_mqtt_ok = 0U;
        g_app_net_ip      = 0U;
        s_sub_ok          = 0U;
        s_pub_pending     = 0U;             /* 待发的遥测在新连接上没有意义 */
        s_wifi_state_tick = Net_NowMs();

        /* 只有"本来连着"才提示，避免 AT+CWJAP 期间每发一次命令刷一行"断开" */
        if (was_ok != 0U)
        {
            Net_PrintLine(NET_L_WIFI_KO);
        }

        /* 立刻把状态从 READY 挪开，避免发布流程继续往已断的连接上灌包 */
        if (g_app_net_state == (uint8_t)APP_NET_STATE_READY)
        {
            g_app_net_state = (uint8_t)APP_NET_STATE_JOINING;
        }
    }

    if (s_evt_mqtt_down != 0U)
    {
        uint8_t was_ok = g_app_net_mqtt_ok;

        s_evt_mqtt_down = 0U;
        s_mqtt_downs++;

        g_app_net_mqtt_ok = 0U;
        s_sub_ok          = 0U;
        s_pub_pending     = 0U;
        s_mqtt_state_tick = Net_NowMs();

        if (was_ok != 0U)
        {
            Net_PrintLine(NET_L_MQTT_KO);
        }

        if (g_app_net_state == (uint8_t)APP_NET_STATE_READY)
        {
            g_app_net_state = (uint8_t)APP_NET_STATE_MQTT_CONNECTING;
        }
    }

    /* 窗口外的一致性修复：状态稳定 NET_SETTLE_MS 之后仍然没连上，才发起恢复。
       判据用"当前是否连着"而不是"是否收到过事件"——过程量 URC 不会引起重连，
       真掉线也不会被漏掉，而且 mqtt_ok 始终反映真实状态，下游不会拿它误判。 */
    if (Esp01s_IsBusy() == 0U)
    {
        uint32_t now = Net_NowMs();
        uint8_t  st  = g_app_net_state;

        if ((g_app_net_wifi_ok == 0U) &&
            ((st == (uint8_t)APP_NET_STATE_READY) ||
             (st == (uint8_t)APP_NET_STATE_MQTT_CONNECTING) ||
             (st == (uint8_t)APP_NET_STATE_MQTT_SUBSCRIBING)) &&
            ((now - s_wifi_state_tick) >= NET_SETTLE_MS))
        {
            s_recover_wifi = 1U;
        }
        else if ((g_app_net_wifi_ok != 0U) && (g_app_net_mqtt_ok == 0U) &&
                 ((st == (uint8_t)APP_NET_STATE_READY) ||
                  (st == (uint8_t)APP_NET_STATE_MQTT_SUBSCRIBING)) &&
                 ((now - s_mqtt_state_tick) >= NET_SETTLE_MS))
        {
            s_recover_mqtt = 1U;
        }
    }

    if ((Net_Active() != 0U) || (g_app_net_state == (uint8_t)APP_NET_STATE_NEED_RESET))
    {
        Net_BeginRecover();
    }
}
/**
 * @brief 把提交到发布槽的数据按 RAW 事务发出。
 *
 * @note 非 READY、无待发数据或 AT 层忙都直接返回；BeginPubRaw 失败则清挂起、
 *       计 s_tx_fail，NEED_RESET 时转需复位态。
 */
static void Net_ServicePublish(void)
{
    if (g_app_net_state != (uint8_t)APP_NET_STATE_READY)
    {
        return;
    }
    if (s_pub_pending == 0U)
    {
        return;
    }
    if (Esp01s_IsBusy() != 0U)
    {
        return;
    }
    if (Esp01s_BeginPubRaw(s_pub_topic, s_pub_data, s_pub_len) == 0U)
    {
        s_pub_pending = 0U;
        s_tx_fail++;
        if (Esp01s_GetState() == ESP01S_CMD_NEED_RESET)
        {
            g_app_net_state = (uint8_t)APP_NET_STATE_NEED_RESET;
        }
        Net_Log(1U);
        return;
    }
    s_pub_active = 1U;
    s_txn_start  = xTaskGetTickCount();
}
/**
 * @brief 统计循环次数并周期性更新任务栈高水位（每 64 轮一次）。
 *
 * @note 每 64 轮取一次 uxTaskGetStackHighWaterMark，避免把周期都花在统计上。
 */
static void Net_UpdateStack(void)
{
    s_loop_count++;
    if ((s_loop_count & 0x3FU) == 0U)   /* 每 64 轮取一次，别把周期全花在统计上 */
    {
        g_app_net_stack_min = (uint16_t)uxTaskGetStackHighWaterMark(NULL);
    }
}

/* ========================================================================== */
/* 任务                                                                       */
/* ========================================================================== */
/**
 * @brief 连接流程入口：串口就绪与配置检查通过后才发第一步命令。
 *
 * @note 串口未就绪、SSID/Broker 未配置时停在对应等待态并不发命令。
 */
static void Net_Start(void)
{
    if (Usart3_IsReady() == 0U)
    {
        g_app_net_state = (uint8_t)APP_NET_STATE_NO_MODULE;
        return;
    }
    if (APP_NET_WIFI_SSID[0] == '\0')
    {
        g_app_net_state = (uint8_t)APP_NET_STATE_WAIT_WIFI_CFG;
        return;
    }
    if (APP_NET_MQTT_HOST[0] == '\0')
    {
        g_app_net_state = (uint8_t)APP_NET_STATE_WAIT_BROKER_CFG;
        return;
    }
    s_step  = (uint8_t)NET_STEP_PROBE;
    s_retry = 0U;
    (void)Net_SendStep();
}
/**
 * @brief 网络任务主循环：读串口、喂解析器、推进状态机、输出日志。
 *
 * @param[in] pvParameters FreeRTOS 传入的任务参数，未使用
 * @return 无（死循环，不返回）
 * @note 串口中断按字节 notify 唤醒；单圈顺序固定：超时→结果→挂起重试→URC→发布→退避。
 */
static void Net_Task(void *pvParameters)
{
    uint8_t  rx[APP_NET_READ_CHUNK];
    uint16_t got;

    (void)pvParameters;

    Net_Start();
    Net_Log(1U);

    for (;;)
    {
        /* 串口有字节就会提前唤醒；没有字节就按 APP_NET_WAIT_MS 醒来做周期性检查 */
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(APP_NET_WAIT_MS));

        App_Wdg_CheckIn(APP_WDG_ID_NET);

        got = Usart3_Read(rx, (uint16_t)sizeof(rx));
        if (got > 0U)
        {
            Esp01s_Feed(rx, got);
        }

        Net_CheckTimeout();     /* 1. 先判超时：超时就置失败标志 */
        Net_HandleResult();     /* 2. 再处理结果：包括上一步刚置的超时 */
        Net_ServiceRetry();     /* 3. 处理被隔离窗口挡住的挂起重试 */
        Net_HandleEvents();     /* 4. 最后处理 URC：可能要发新命令，放最后避免覆盖结果 */
        Net_ServicePublish();
        Net_CheckBackoff();
        Net_UpdateStack();
        Net_Log(0U);
        Net_LogDiag();
    }
}

/* ========================================================================== */
/* 对外接口                                                                   */
/* ========================================================================== */
/**
 * @brief 在调度器启动前初始化 USART3 与 AT 层。
 *
 * @return 1=初始化成功（APP_NET_ENABLE=0 时也返回 1）；0=USART3 未就绪
 * @note 重复调用幂等；把 Net_NowMs 注册为 AT 层时基，给隔离窗口设上界。
 */
uint8_t App_Net_Init(void)
{
#if (APP_NET_ENABLE != 0)
    if (s_inited != 0U)
    {
        return 1U;
    }

    Usart3_Init(USART3_BAUDRATE);
    if (Usart3_IsReady() == 0U)
    {
        return 0U;
    }

    Esp01s_Init(Net_Tx, Net_OnEspEvent);
    Esp01s_SetTickFn(Net_NowMs);        /* 给超时后的隔离窗口一个上界 */
    s_inited = 1U;
    (void)snprintf(s_msg_line, sizeof(s_msg_line), NET_L_BOOT, APP_NET_WIFI_SSID,
                   APP_NET_MQTT_HOST, (unsigned int)APP_NET_MQTT_PORT, Net_ClientId());
    Net_PrintLine(s_msg_line);
    return 1U;
#else
    return 1U;   /* 关掉时不动串口、不动 DMA、不建任务 */
#endif
}
/**
 * @brief 创建网络任务。
 *
 * @return pdPASS=创建成功（APP_NET_ENABLE=0 时亦返回 pdPASS）；pdFAIL=未初始化或创建失败
 * @note 失败时把 g_app_net_task 清回 NULL，避免中断侧通知野句柄。
 */
BaseType_t App_Net_Create(void)
{
#if (APP_NET_ENABLE != 0)
    BaseType_t ret;

    if (s_inited == 0U)
    {
        return pdFAIL;
    }
    ret = xTaskCreate(Net_Task, "Net", APP_NET_TASK_STACK_WORDS, (void *)0,
                      APP_NET_TASK_PRIORITY, &g_app_net_task);
    if (ret != pdPASS)
    {
        g_app_net_task = NULL;
        return pdFAIL;
    }
    return pdPASS;
#else
    return pdPASS;
#endif
}
/**
 * @brief 在中断里唤醒网络任务。
 *
 * @note 由 USART3 接收中断调用，任务未创建时什么也不做；在 ISR 上下文安全。
 */
void App_Net_IsrNotify(void)
{
    if (g_app_net_task != NULL)
    {
        BaseType_t hp = pdFALSE;
        vTaskNotifyGiveFromISR(g_app_net_task, &hp);
        portYIELD_FROM_ISR(hp);
    }
}
/**
 * @brief 从任意任务提交一条发布请求（单槽、非阻塞、不自动重放）。
 *
 * @param[in] topic 主题，为 NULL 或空串时回落到 APP_NET_MQTT_PUB_TOPIC
 * @param[in] payload 负载数据，len 为 0 时可为 NULL
 * @param[in] len 负载长度（byte），上限 APP_NET_PUB_PAYLOAD_MAX（384）
 * @return APP_NET_PUB_OK=已排队；BUSY/NOT_READY/TOO_LONG/PARAM=未接收
 * @note 先写数据后置 s_pub_pending，网络任务侧读到的总是完整一帧；不得在中断里调用。
 */
App_Net_PubResult_t App_Net_Publish(const char *topic, const uint8_t *payload, uint16_t len)
{
    uint16_t tlen;
    uint16_t i;

    if ((topic == NULL) || (topic[0] == '\0'))
    {
        topic = APP_NET_MQTT_PUB_TOPIC;   /* 未指定时回落到配置里的默认上行主题 */
    }
    if ((topic == NULL) || (topic[0] == '\0'))
    {
        return APP_NET_PUB_PARAM;
    }
    if ((payload == NULL) && (len != 0U))
    {
        return APP_NET_PUB_PARAM;
    }
    if (Net_HasIllegal(topic) != 0U)
    {
        return APP_NET_PUB_PARAM;
    }
    if (g_app_net_state != (uint8_t)APP_NET_STATE_READY)
    {
        return APP_NET_PUB_NOT_READY;
    }
    if ((s_pub_pending != 0U) || (s_pub_active != 0U))
    {
        s_tx_busy_drop++;
        return APP_NET_PUB_BUSY;
    }

    tlen = (uint16_t)strlen(topic);
    if (tlen >= (uint16_t)APP_NET_PUB_TOPIC_MAX)
    {
        return APP_NET_PUB_TOO_LONG;
    }
    if (len > (uint16_t)APP_NET_PUB_PAYLOAD_MAX)
    {
        return APP_NET_PUB_TOO_LONG;
    }

    for (i = 0U; i < tlen; i++)
    {
        s_pub_topic[i] = topic[i];
    }
    s_pub_topic[tlen] = '\0';
    for (i = 0U; i < len; i++)
    {
        s_pub_data[i] = payload[i];
    }
    s_pub_len     = len;
    s_pub_pending = 1U;   /* 最后置位：置 1 时数据一定已经写好了 */
    return APP_NET_PUB_OK;
}
/**
 * @brief 取网络状态快照。
 *
 * @param[out] snap 输出结构，回填全部字段；NULL 时为空操作
 * @note 短临界区整块拷出，避免拼出「旧状态 + 新计数」；临界区里不解析、不格式化。
 */
void App_Net_GetSnapshot(App_Net_Snapshot_t *snap)
{
    if (snap == NULL)
    {
        return;
    }

    /* 这些量由网络任务在不同时刻刷新（状态机推进、AT 应答、发布/确认各有各的时机），
       分次逐个读会把"旧状态 + 新计数"拼在一起。这里用一个短临界区整块拷出，
       临界区里不解析、不格式化、不访问串口（T026-R05）。 */
    taskENTER_CRITICAL();

    snap->state        = g_app_net_state;
    snap->step         = g_app_net_step;
    snap->retry        = s_retry;
    snap->backoff_s    = s_backoff_s;
    snap->wifi_ok      = g_app_net_wifi_ok;
    snap->mqtt_ok      = g_app_net_mqtt_ok;
    snap->sub_ok       = s_sub_ok;
    snap->cfg_error    = s_cfg_error;
    snap->pub_busy     = (uint8_t)(((s_pub_pending != 0U) || (s_pub_active != 0U)) ? 1U : 0U);
    snap->ip           = g_app_net_ip;
    snap->cmds_ok      = s_cmds_ok;
    snap->cmds_fail    = s_cmds_fail;
    snap->timeouts     = g_app_net_timeouts;
    snap->wifi_downs   = s_wifi_downs;
    snap->mqtt_downs   = s_mqtt_downs;
    snap->reconnects   = s_reconnects;
    snap->rx_msgs      = g_app_net_rx_msgs;
    snap->rx_bytes     = s_rx_bytes;
    snap->tx_ok        = g_app_net_tx_ok;
    snap->tx_fail      = s_tx_fail;
    snap->tx_busy_drop = s_tx_busy_drop;
    snap->stack_min    = g_app_net_stack_min;

    taskEXIT_CRITICAL();
}
/**
 * @brief 取最近一条下行消息的负载与主题。
 *
 * @param[out] dst 负载接收缓冲，可为 NULL
 * @param[in] cap 负载缓冲容量（byte），消息更长时按截断
 * @param[out] topic 主题接收缓冲，可为 NULL
 * @param[in] topic_cap 主题缓冲容量（byte），结果保证以 '\0' 结尾
 * @return 实际负载字节数（0 表示没有消息或参数非法）
 */
uint16_t App_Net_GetLastMessage(uint8_t *dst, uint16_t cap, char *topic, uint16_t topic_cap)
{
    uint16_t n = s_last_msg_len;
    uint16_t i;

    if (n > cap)
    {
        n = cap;
    }
    if ((dst != NULL) && (n > 0U))
    {
        for (i = 0U; i < n; i++)
        {
            dst[i] = s_last_msg[i];
        }
    }
    if ((topic != NULL) && (topic_cap > 0U))
    {
        for (i = 0U; (i + 1U) < topic_cap; i++)
        {
            topic[i] = s_last_topic[i];
            if (s_last_topic[i] == '\0')
            {
                break;
            }
        }
        topic[topic_cap - 1U] = '\0';
    }
    return n;
}

/************************ (C) COPYRIGHT *****END OF FILE****/

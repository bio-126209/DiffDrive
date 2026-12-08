/**
  ******************************************************************************
  * @file    ESP01S.h
  * @brief   ESP-01S（ESP8266 + ESP-AT）流式 AT 解析与单事务层（T021/V1）
  * @author  DSH
  * @date    2026-12-08
  *
  * 定位
  * ----
  *   Drivers/BSP 下的协议适配层：只依赖一个"发送字节"的回调，不 include 任何
  *   stm32 头文件、不碰 GPIO/DMA/中断，也不依赖 FreeRTOS。USART3 通过 Usart3.h
  *   接入，但在本模块看来只是"一段能把字节发出去的函数"。
  *
  * 两层职责
  * --------
  *   1) 流式解析：任意拆包/粘包输入 -> 完整行 -> 结果/URC 事件。
  *      调用方每次从 FIFO 拿到多少字节就 Feed 多少，不要求按行或按块对齐。
  *   2) 单事务：同一时刻只允许一条命令在途（AT.3 的硬约束）。
  *      Begin() 成功即进入"在途"，收到 OK/ERROR/FAIL（或上层判定超时）才结束。
  *
  * 为什么不能用 strstr("OK")
  * -------------------------
  *   payload、主题名、SSID 里都可能出现 "OK"、"ERROR"、"+MQTTCONNECTED"。本模块
  *   只对"完整的行"做**整行/前缀**匹配：OK 必须整行等于 "OK"（前后无其它字符），
  *   URC 只认行首前缀，SUB 收包的数据段按声明的长度精确消费，绝不在数据段里做
  *   任何文本匹配。
  *
  * 为什么 IDLE 不是报文边界
  * ------------------------
  *   USART 的 IDLE 只代表"这一串字节暂时停了"，一条 "+MQTTSUBRECV:...,5,hello\r\n"
  *   可能在中间停好几次。因此解析器只认 CR/LF 作为行结束，跨 Feed 调用把半行留在
  *   行缓冲里继续拼。
  *
  * RAW 发布（MQTTPUBRAW）的三段式
  * ------------------------------
  *   1. 发 "AT+MQTTPUBRAW=0,\"topic\",<len>,1,0\r\n"
  *   2. 模块先回 "OK"，再回 ">"；此时**不能**把 OK 当成发布成功
  *   3. 收到 '>' 后按声明长度写原始数据（不补 CRLF），再等 "+MQTTPUB:OK" 或 "FAIL"
  *   若在第 3 步中途失败（超时/链路抖动），模块仍在等 payload，此后它会把一切
  *   输入当成数据；ESP-01S 的 CH_PD 没接 GPIO，本板无法硬件复位，
  *   因此进入 ES01S_CMD_NEED_RESET 并要求上层停下来等用户复位模块，
  *   不做无限重发（AT.3 明确要求）。
  *
  * 缓冲与上限（全部静态分配，主 SRAM）
  * ----------------------------------
  *   行缓冲      ESP01S_LINE_MAX    320 B  普通应答行（GMR/CIPSTA? 等）
  *   SUB 头部    ESP01S_HDR_MAX     192 B  "+MQTTSUBRECV:<id>,"topic",<len>,"
  *   主题        ESP01S_TOPIC_MAX   96  B  AT.3 上限，含结束符
  *   payload     ESP01S_PAYLOAD_MAX 384 B  AT.3 上限
  *   命令构造    ESP01S_CMD_MAX     256 B  AT.3 上限，含结束符
  *   回显暂存    ESP01S_CMD_MAX           仅用于识别 ATE0 之前的命令回显
  *
  * 超限策略
  * -------
  *   超长行       丢弃到行尾并计数（line_too_long），不影响下一条；
  *   超长主题     不缓存主题，按声明长度把数据整段丢弃并计数（sub_drop）；
  *   超大 payload 同上；
  *   数据段中途重新出现控制文本 —— 不可能被当成 URC，因为这段时间只做"计数递减"。
  *
  * 参数安全
  * -------
  *   SSID/密码/主题等标量参数一律经转义检查：含 '\r'、'\n'、'"' 直接拒绝（返回 0），
  *   从根上杜绝把命令注入打断成两条。密码类命令不打印、不进统计字符串。
  ******************************************************************************
  */

#ifndef __ESP01S_H
#define __ESP01S_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 容量与上限：与 AT.3 一致，改动前先看联调第 4 节 ------------------------- */
#define ESP01S_LINE_MAX          320U   /* 普通应答行缓冲（含结束符） */
#define ESP01S_HDR_MAX           192U   /* "+MQTTSUBRECV:" 头部缓冲 */
#define ESP01S_TOPIC_MAX          96U   /* 主题上限（含结束符） */
#define ESP01S_PAYLOAD_MAX       384U   /* 单条下行 payload 上限 */
#define ESP01S_CMD_MAX           256U   /* 单条 AT 命令文本上限（含结束符） */
#define ESP01S_STALE_GUARD_MS    300U   /* 超时后隔离迟到应答的窗口上限（需注册时间源） */
#define ESP01S_SWALLOW_MAX_HOPS     2U  /* 收尾 OK 的期待最多跨越几批 Feed，超过即作废 */

/* 事务状态 --------------------------------------------------------------- */
typedef enum
{
    ESP01S_CMD_IDLE = 0,    /* 没有在途命令 */
    ESP01S_CMD_WAIT,        /* 已发出，等最终结果 */
    ESP01S_CMD_PROMPT,      /* RAW：已见到 '>'，等主机写 payload */
    ESP01S_CMD_DONE_OK,     /* 上一条命令以 OK 结束（已被下一次 Begin 复位） */
    ESP01S_CMD_DONE_FAIL,   /* 上一条命令以 ERROR/FAIL/ERR CODE 结束 */
    ESP01S_CMD_DONE_TIMEOUT,/* 上一条命令超时（上层调用 Esp01s_Timeout） */
    ESP01S_CMD_NEED_RESET   /* RAW 半途失败，模块仍在等 payload；须人工复位模块 */
} Esp01s_CmdState_t;

/* 事件：回调里分发，状态机与业务都在上层 ------------------------------- */
typedef enum
{
    ESP01S_EVT_NONE = 0,
    ESP01S_EVT_OK,             /* 事务最终 OK */
    ESP01S_EVT_FAIL,           /* ERROR / FAIL / SEND FAIL / ERR CODE */
    ESP01S_EVT_READY,          /* 模块上电打印 "ready" */
    ESP01S_EVT_PROMPT,         /* RAW 的 '>' 提示符（后续数据已由本层发出） */
    ESP01S_EVT_WIFI_UP,        /* WIFI CONNECTED / WIFI GOT IP */
    ESP01S_EVT_WIFI_DOWN,      /* WIFI DISCONNECT */
    ESP01S_EVT_MQTT_UP,        /* +MQTTCONNECTED:... */
    ESP01S_EVT_MQTT_DOWN,      /* +MQTTDISCONNECTED:... */
    ESP01S_EVT_SUBRECV,        /* +MQTTSUBRECV：topic/payload/len 见回调参数 */
    ESP01S_EVT_PUB_OK,         /* +MQTTPUB:OK */
    ESP01S_EVT_PUB_FAIL,       /* +MQTTPUB:FAIL */
    ESP01S_EVT_TCP_UP,         /* CONNECT / ALREADY CONNECTED：链路已建立 */
    ESP01S_EVT_TCP_DOWN,       /* CLOSED：链路被对端或模块关闭 */
    ESP01S_EVT_SEND_OK,        /* CIPSEND 的 SEND OK：这段数据已被模块收下 */
    ESP01S_EVT_UNKNOWN         /* 未识别的完整行（回显、调试输出等） */
} Esp01s_Event_t;

/* 统计 ------------------------------------------------------------------- */
typedef struct
{
    uint32_t bytes_in;        /* 累计喂入解析器的字节数 */
    uint32_t bytes_out;       /* 累计交给发送回调的字节数 */
    uint32_t lines;           /* 完整行数 */
    uint32_t echoes;          /* 被识别并丢掉的行=命令回显 */
    uint32_t unknown;         /* 未识别行数 */
    uint32_t line_too_long;   /* 超长行（丢弃到行尾）次数 */
    uint32_t sub_msgs;        /* 完整交付的 SUBRECV 条数 */
    uint32_t sub_bytes;       /* 累计交付的 payload 字节数 */
    uint32_t sub_drop;        /* 因超限被整条丢弃的 SUBRECV 条数 */
    uint32_t stale_dropped;   /* 超时隔离窗口内丢掉的迟到行数 */
    uint32_t swallow_ok;      /* 被吞掉的收尾 OK 个数（如 +MQTTPUB:OK 后紧跟的 OK） */
    uint32_t swallow_expired; /* 收尾 OK 迟迟不来、期待被作废的次数（防误吞真 OK） */
    uint32_t stray_ok;        /* 紧跟订阅数据出现的杂散 OK 个数（不受事务影响，仅取证） */
    uint32_t tx_fail;         /* 发送回调没有吃完全部字节的次数 */
    uint32_t busy_reject;     /* 事务在途时被拒绝的 Begin 次数 */
    uint32_t bad_param;       /* 参数含 CR/LF/引号或超长被拒绝的次数 */
    uint32_t timeout;         /* 超时次数 */
    uint32_t need_reset;      /* 进入 NEED_RESET 的次数 */
    uint32_t ipd_packets;     /* 收到的 +IPD 包头个数 */
    uint32_t ipd_bytes;       /* 交给接收 sink 的 TCP 字节数 */
    uint32_t ipd_dropped;     /* 未注册 sink 时被丢弃的 TCP 字节数 */
    uint32_t ipd_bad;         /* 无法解析的 +IPD 包头个数 */
    uint32_t tcp_ups;         /* CONNECT 次数 */
    uint32_t tcp_downs;       /* CLOSED 次数 */
} Esp01s_Stats_t;

/* 回调：topic/payload 指向本模块内部的静态缓冲，只在下一次 Feed 之前有效 ----- */
/* tx：把 len 字节交给底层发送，返回实际接受的字节数（应为 len） ----------- */
typedef void     (*Esp01s_EvtCb_t)(Esp01s_Event_t evt, const char *topic,
                                   const uint8_t *payload, uint16_t len);
typedef uint16_t (*Esp01s_TxFn_t)(const uint8_t *data, uint16_t len);
/* 可选毫秒时间源：只用来给"迟到应答隔离窗口"设一个上限。
   不注册时窗口只能靠吃到一条旧结果来关闭（保守但可能偏长）。 */
typedef uint32_t (*Esp01s_TickFn_t)(void);

/* 初始化/复位 ----------------------------------------------------------- */
/**
  * @brief  绑定发送回调与事件回调，并清空解析状态
  * @param[in] tx 发送回调（不可为 NULL；返回 < len 视为发送失败并计数）
  * @param[in] cb 事件回调（可为 NULL，则只做解析不做通知）
  */
void Esp01s_Init(Esp01s_TxFn_t tx, Esp01s_EvtCb_t cb);

/**
  * @brief  丢弃半行/半包与事务状态（模块复位、重新入网前调用）
  * @note   只清软件状态，不动串口。调用后等于"刚上电，什么都没收到"。
  */
void Esp01s_Reset(void);

/* 事务 --------------------------------------------------------------- */
/** @brief 是否有命令在途（WAIT/PROMPT 为 1） */
uint8_t Esp01s_IsBusy(void);

/**
  * @brief  注册毫秒时间源（可选），用于给超时后的迟到应答隔离窗口设上限。
  *
  * @param[in] fn  返回单调递增毫秒数的函数；传 0 表示取消注册
  *
  * @retval  无
  */
void Esp01s_SetTickFn(Esp01s_TickFn_t fn);

/**
  * @brief  查询是否仍处在"迟到应答隔离窗口"内。
  *
  * 1 表示刚超时不久、模块可能还会吐出上一条命令的结果：此时发新命令，
  * 旧结果可能被当成新事务的应答，所以上层应当等窗口过期再重发。
  * 窗口在有时间源时按 ESP01S_STALE_GUARD_MS 自动过期，否则等吃到旧结果关闭。
  *
  *
  * @retval  1 = 仍在窗口内；0 = 不在窗口内
  */
uint8_t Esp01s_GuardBusy(void);

/** @brief 当前事务状态 */
Esp01s_CmdState_t Esp01s_GetState(void);

/**
  * @brief  发送一条 AT 命令（自动补 "\r\n"）并进入在途状态
  * @param[in] cmd 不含 CR/LF 的命令文本（内部再校验一次）
  * @retval 1 已发出；0 被拒绝（在途/超长/含非法字符/发送回调没吃完）
  */
uint8_t Esp01s_Begin(const char *cmd);

/**
  * @brief  RAW 发布：发 "AT+MQTTPUBRAW=..."，收到 '>' 后自动写 payload
  * @param[in] topic   主题（≤ ESP01S_TOPIC_MAX-1，且不含 CR/LF/引号）
  * @param[in] payload 原始数据（可为二进制，可含 CR/LF/引号/'OK'）
  * @param[in] len     长度（≤ ESP01S_PAYLOAD_MAX）
  * @retval 1 已发出前缀；0 被拒绝
  * @note   进入在途后：前缀的 OK 不会结束事务（要等 '>'），
  *         payload 写完才回到"等最终结果"。
  */
uint8_t Esp01s_BeginPubRaw(const char *topic, const uint8_t *payload, uint16_t len);

/**
  * @brief  上层判定超时（普通命令 2 s / 入网与连接 30 s / 发布 10 s）
  * @note   WAIT  -> DONE_TIMEOUT 并打开"迟到应答隔离窗口"；
  *         PROMPT-> NEED_RESET（模块在等 payload，软件已无法自救）。
  */
void Esp01s_Timeout(void);

/* 便捷指令（只在需要时拼串，全部走 Begin/BeginPubRaw 的校验） ---------- */
uint8_t Esp01s_Cmd_Probe(void);                                       /* AT        */
uint8_t Esp01s_Cmd_EchoOff(void);                                     /* ATE0      */
uint8_t Esp01s_Cmd_Gmr(void);                                         /* AT+GMR    */
uint8_t Esp01s_Cmd_SysStoreOff(void);                                 /* AT+SYSSTORE=0 */
uint8_t Esp01s_Cmd_CwModeStation(void);                               /* AT+CWMODE=1   */
uint8_t Esp01s_Cmd_CwJap(const char *ssid, const char *password);     /* AT+CWJAP      */
uint8_t Esp01s_Cmd_CipStaQuery(void);                                 /* AT+CIPSTA?    */
uint8_t Esp01s_Cmd_CwJapQuery(void);                                  /* AT+CWJAP?     */
uint8_t Esp01s_Cmd_MqttUserCfg(const char *client_id, const char *user,
                               const char *password);                 /* AT+MQTTUSERCFG */
uint8_t Esp01s_Cmd_MqttConnCfg(void);                                 /* AT+MQTTCONNCFG */
uint8_t Esp01s_Cmd_MqttConn(const char *host, uint16_t port);         /* AT+MQTTCONN    */
uint8_t Esp01s_Cmd_MqttSub(const char *topic);                        /* AT+MQTTSUB     */
uint8_t Esp01s_Cmd_MqttConnQuery(void);                               /* AT+MQTTCONN?   */
uint8_t Esp01s_Cmd_MqttClean(void);                                   /* AT+MQTTCLEAN=0 */

/** @brief 直接发一条自定义命令（内部走 Begin，自动补 CRLF） */
uint8_t Esp01s_Cmd_Raw(const char *cmd);

/* 输入/观察 ----------------------------------------------------------- */
/**
  * @brief  喂入来自串口的原始字节（长度任意，0 也无害）
  * @note   可在任务里循环调用；不阻塞、不做分配、不做格式化输出。
  *         事件回调在本函数内部同步触发。
  */
void Esp01s_Feed(const uint8_t *data, uint16_t len);

/** @brief 最近一条完整行（诊断用；下一次 Feed 之前有效） */
const char *Esp01s_GetLine(void);

/** @brief 最近一次 SUBRECV 的主题（下一次 SUBRECV 之前有效） */
const char *Esp01s_GetTopic(void);

/** @brief 统计快照（整体拷贝） */
void Esp01s_GetStats(Esp01s_Stats_t *stats);

/** @brief 统计清零 */
void Esp01s_ResetStats(void);

/* TCP socket（HTTP 下载用，T029）----------------------------------------- */
/* 模块固件 1471 是 MQTT 透传 AT 版：只有 AT+CIPSTART / AT+CIPSEND / AT+CIPMODE
 * 这一套 socket 命令，没有 AT+HTTPCLIENT。因此 HTTP 报文由上层 HttpClient 自己拼，
 * 本层只做两件事：
 *   1) 把报文按 AT+CIPSEND 的三段式（命令 -> '>' -> 数据 -> SEND OK）搬进链路；
 *   2) 把 "+IPD,<link>,<len>:" 之后的 len 个字节原样交给注册的接收 sink。
 * 接收侧不再缓冲：HTTP 正文可能有几百 KB，缓冲一定放不下，只能边收边交。 */

#define ESP01S_TCP_LINK            0U     /* 只用单链路：HTTP 下载不并发 */
#define ESP01S_CIPSEND_MAX       768U     /* 单次 CIPSEND 上限：够装一个完整请求头 */
#define ESP01S_IPD_HEAD_MAX       40U     /* "+IPD,0,2048:" 头部上限（含结束符） */

/** @brief  TCP 数据接收回调：数据只在下一次 Feed 之前有效，必须当场处理完 */
typedef void (*Esp01s_RxSink_t)(const uint8_t *data, uint16_t len);

/**
  * @brief  注册 TCP 数据接收 sink；传 0 表示丢弃（用于只测连通性不取数据）
  * @note   回调在 Esp01s_Feed() 内部同步触发，运行在网络任务的上下文里，
  *         不允许在里面发 AT 命令或阻塞。
  */
void Esp01s_SetRxSink(Esp01s_RxSink_t fn);

uint8_t Esp01s_Cmd_CipModeQuery(void);                                /* AT+CIPMODE?   */
uint8_t Esp01s_Cmd_CipModeNormal(void);                               /* AT+CIPMODE=0  */
uint8_t Esp01s_Cmd_CipStart(uint8_t link, const char *host, uint16_t port); /* AT+CIPSTART */
uint8_t Esp01s_Cmd_CipClose(uint8_t link);                            /* AT+CIPCLOSE=<link> */

/**
  * @brief  经已建链路发一段原始字节（AT+CIPSEND=<len> 三段式）
  * @param[in] data  待发数据（可为二进制，可含 CR/LF/"OK"）
  * @param[in] len   长度（1..ESP01S_CIPSEND_MAX）
  * @retval 1 已发出命令并进入在途；0 被拒绝（在途/超长/参数非法/发送失败）
  * @note   完成事件是 ESP01S_EVT_SEND_OK；SEND FAIL 走 ESP01S_EVT_FAIL。
  */
uint8_t Esp01s_BeginCipSend(const uint8_t *data, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* __ESP01S_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

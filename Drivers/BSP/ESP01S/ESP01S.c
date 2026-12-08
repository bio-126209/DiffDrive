/**
  ******************************************************************************
  * @file    ESP01S.c
  * @brief   ESP-01S 流式 AT 解析 + 单事务层实现（T021/V1）
  * @author  DSH
  * @date    2026-12-08
  *
  * 解析器状态机（一个 Feed 内部逐字节推进）
  * --------------------------------------
  *   MODE_LINE    : 累积普通应答行，遇 CR 结束一行 -> DispatchLine()
  *                  行首遇到单独的 '>' 且行缓冲为空 -> 视为 RAW 提示符
  *                  行首攒满 "+MQTTSUBRECV:" 前缀 -> 切 MODE_SUBHDR
  *   MODE_SUBHDR  : 继续累积同一行，等到第 4 个逗号（长度字段结束）解析成功
  *                  -> 切 MODE_SUBDATA，同时记住主题与声明长度
  *   MODE_SUBDATA : 只按声明长度计数消费，期间任何字节（包括 CR/LF、"OK"、
  *                  "+MQTTCONNECTED:"）都只是数据，绝不做文本匹配；
  *                  计数归零 -> 交付回调 -> 回 MODE_LINE
  *
  *   行尾只认 CR：ESP-AT 固定输出 "\r\n"，见到 LF 直接忽略（CRLF 的第二个字节）。
  *   这样即使某次只有 LF 到达也不会误判出一堆空行。
  *
  * 为什么 MODE_SUBHDR 要独立于 MODE_LINE
  * ------------------------------------
  *   payload 可能与头部在同一串字节里到达（常见），而归一行缓冲 320 B 装不下
  *   384 B payload。必须在看到长度字段的逗号时立刻切换模式，不能先攒完整行。
  *
  * 事务与迟到应答
  * -------------
  *   超时后模块可能过一会儿才把旧命令的 OK/ERROR 吐出来。若不隔离，这条旧应答
  *   会被当成"新命令成功"。因此超时立即打开 s_discard_stale 窗口：此后除 URC
  *   以外的行全部丢弃并计数，直到出现一条结果行（OK/ERROR/FAIL）为止 ——
  *   那条结果行就是旧命令的最终应答，吃掉它并关闭窗口。
  ******************************************************************************
  */

#include <string.h>
#include <stdio.h>

#include "ESP01S.h"

/* 解析模式 --------------------------------------------------------------- */
#define ESP01S_MODE_LINE        0U
#define ESP01S_MODE_SUBHDR      1U
#define ESP01S_MODE_SUBDATA     2U
#define ESP01S_MODE_IPDHDR      3U   /* 已见 "+IPD,"，正在解析 link/len，等 ':' */
#define ESP01S_MODE_IPDDATA     4U   /* 按声明长度消费 TCP 数据，绝不做文本匹配 */

#define ESP01S_SUB_PREFIX       "+MQTTSUBRECV:"
#define ESP01S_SUB_PREFIX_LEN   (sizeof(ESP01S_SUB_PREFIX) - 1U)
#define ESP01S_IPD_PREFIX       "+IPD,"
#define ESP01S_IPD_PREFIX_LEN   (sizeof(ESP01S_IPD_PREFIX) - 1U)

/* 私有状态 --------------------------------------------------------------- */
static Esp01s_TxFn_t     s_tx  = 0;
static Esp01s_EvtCb_t    s_cb  = 0;
static Esp01s_CmdState_t s_state = ESP01S_CMD_IDLE;
static Esp01s_Stats_t    s_stats;

static uint8_t  s_mode = ESP01S_MODE_LINE;
static uint8_t  s_line_overflow = 0;         /* 当前行已超长，丢弃到行尾 */
static char     s_line[ESP01S_LINE_MAX];
static uint16_t s_line_len = 0;

static char     s_topic[ESP01S_TOPIC_MAX];
static uint8_t  s_payload[ESP01S_PAYLOAD_MAX];
static uint16_t s_payload_len = 0;
static uint16_t s_sub_remain = 0;
static uint8_t  s_sub_drop = 0;              /* 超限：只按长度丢弃，不缓存 */

static char     s_cmd_echo[ESP01S_CMD_MAX];  /* 在途命令原文，用于识别回显 */
static uint16_t s_cmd_echo_len = 0;
static uint8_t  s_cmd_echo_valid = 0;

static uint8_t  s_expect_prompt = 0;         /* RAW：前缀的 OK 不算完成 */
static uint8_t  s_swallow_next_ok = 0;       /* 下一行若是 OK，属于上一条的回执收尾 */

static uint8_t  s_swallow_hops = 0;          /* 收尾 OK 期待已跨越的 Feed 批次数 */
static uint8_t  s_discard_stale = 0;         /* 超时后的迟到应答隔离窗口 */
static Esp01s_TickFn_t s_tick_fn = 0;        /* 可选毫秒时间源：给隔离窗口设上限 */
static uint32_t s_stale_until = 0U;          /* 隔离窗口到期时刻（ms） */

static uint8_t  s_raw_data[ESP01S_PAYLOAD_MAX];
static uint16_t s_raw_len = 0;
static uint16_t s_raw_sent = 0;

static uint8_t  s_cip_data[ESP01S_CIPSEND_MAX];  /* CIPSEND 报文暂存：要等 '>' 才能发 */
static uint16_t s_cip_len = 0;
static uint16_t s_cip_sent = 0;
static uint8_t  s_prompt_is_cip = 0;             /* '>' 之后要发的是 CIPSEND 数据而非 MQTT */

static Esp01s_RxSink_t s_rx_sink = 0;            /* TCP 数据接收 sink（未注册则丢弃） */
static uint32_t s_ipd_remain = 0U;               /* 当前 +IPD 包尚未交出的字节数 */

static char     s_send[ESP01S_CMD_MAX];      /* 组包缓冲：命令 + CRLF 一次发出 */
static char     s_build[ESP01S_CMD_MAX];     /* 参数拼串缓冲 */

/* 私有函数原型 ----------------------------------------------------------- */
static void     Esp01s_ClearState(void);
static uint8_t  Esp01s_SendAll(const uint8_t *data, uint16_t len);
static uint8_t  Esp01s_HasIllegal(const char *s, uint8_t reject_quote);
static char    *Esp01s_Trim(char *l);
static uint8_t  Esp01s_IsFinalOk(const char *l);
static uint8_t  Esp01s_IsFinalFail(const char *l);
static void     Esp01s_GuardClose(void);
static void     Esp01s_Emit(Esp01s_Event_t evt, const char *topic,
                            const uint8_t *payload, uint16_t len);
static uint8_t  Esp01s_DispatchUrc(const char *l);
static void     Esp01s_Finalize(uint8_t ok);
static void     Esp01s_DispatchLine(void);
static void     Esp01s_DeliverSub(void);
static void     Esp01s_OnPrompt(void);
static void     Esp01s_TryParseSubHdr(void);
static void     Esp01s_TryParseIpdHdr(void);
static uint8_t  Esp01s_BeginBuilt(int n);

/* ---------------------------------------------------------------------- */

/**
  * @brief  向注册的事件回调上报一个事件；未注册回调时静默丢弃。
  *  
  * @param  evt  事件类型
  * @param  topic  事件附带的文本（URC 行或主题），可为 NULL
  * @param  payload  事件附带的数据，可为 NULL
  * @param  len  数据长度，0 表示无数据
  *   
  * @retval 无
  */
static void Esp01s_Emit(Esp01s_Event_t evt, const char *topic,
                        const uint8_t *payload, uint16_t len)
{
    if (s_cb != 0)
    {
        s_cb(evt, topic, payload, len);
    }
}

/**
  * @brief  把一整段数据写到发送回调，处理短写与重复发送。
  *  
  * @param  data  待发送数据
  * @param  len  字节数
  *   
  * @retval 1 = 全部写出；0 = 短写导致发送失败
  */
static uint8_t Esp01s_SendAll(const uint8_t *data, uint16_t len)
{
    uint16_t n;

    if (len == 0U)
    {
        return 1U;
    }
    if (s_tx == 0)
    {
        s_stats.tx_fail++;
        return 0U;
    }

    n = s_tx(data, len);
    s_stats.bytes_out += n;
    if (n < len)
    {
        s_stats.tx_fail++;
        return 0U;
    }
    return 1U;
}

/* 参数体检：CR/LF 会打断命令注入出第二条命令；引号会破坏 AT 的引号配对 */
/**
  * @brief  检查字符串是否含有会破坏 AT 语法的字符。
  *  
  * @param  s  待检查的字符串
  * @param  reject_quote  非 0 时同时拒绝双引号（用于主题与 SSID）
  *   
  * @retval 1 = 含非法字符；0 = 合法
  */
static uint8_t Esp01s_HasIllegal(const char *s, uint8_t reject_quote)
{
    const char *p;

    if (s == 0)
    {
        return 1U;
    }
    for (p = s; *p != '\0'; p++)
    {
        if ((*p == '\r') || (*p == '\n') || (*p == '\\'))
        {
            return 1U;
        }
        if ((reject_quote != 0U) && (*p == '"'))
        {
            return 1U;
        }
    }
    return 0U;
}

/**
  * @brief  去掉行首尾的空白字符。
  *  
  * @param  l  可修改的行缓冲
  *   
  * @retval 修剪后的字符串起点（仍是同一缓冲内）
  */
static char *Esp01s_Trim(char *l)
{
    char *p = l;
    uint16_t n;

    while ((*p == ' ') || (*p == '\t'))
    {
        p++;
    }
    if (p != l)
    {
        (void)memmove(l, p, strlen(p) + 1U);
    }

    n = (uint16_t)strlen(l);
    while ((n > 0U) && ((l[n - 1U] == ' ') || (l[n - 1U] == '\t')))
    {
        n--;
        l[n] = '\0';
    }
    return l;
}

/* 结果判定只用整行相等：绝不用 strstr，否则 payload/主题里带 "OK" 就能骗过状态机 */
/**
  * @brief  判断该行是否为成功类结束行（精确匹配，不用子串搜索）。
  *  
  * @param  l  已修剪的应答行
  *   
  * @retval 1 = 是成功结束行；0 = 不是
  */
static uint8_t Esp01s_IsFinalOk(const char *l)
{
    return (uint8_t)(strcmp(l, "OK") == 0);
}

/**
  * @brief  判断该行是否为失败类结束行（ERROR、FAIL、SEND FAIL 等）。
  *  
  * @param  l  已修剪的应答行
  *   
  * @retval 1 = 是失败结束行；0 = 不是
  */
static uint8_t Esp01s_IsFinalFail(const char *l)
{
    if (strcmp(l, "ERROR") == 0)          { return 1U; }
    if (strcmp(l, "FAIL") == 0)           { return 1U; }
    if (strcmp(l, "SEND FAIL") == 0)      { return 1U; }
    if (strcmp(l, "busy p...") == 0)      { return 1U; }
    if (strcmp(l, "no ip") == 0)          { return 1U; }
    if (strncmp(l, "ERR CODE:", 9U) == 0) { return 1U; }
    if (strcmp(l, "+MQTTPUB:FAIL") == 0)  { return 1U; }
    return 0U;
}

/* URC：不受事务状态影响，任何时刻都要处理（掉线事件尤其不能漏） */
/**
  * @brief  识别并处理主动上报行（ready、联网状态、MQTT 连接状态）。
  *  
  * @param  l  已修剪的应答行
  *   
  * @retval 1 = 已作为 URC 处理；0 = 不是 URC
  */
static uint8_t Esp01s_DispatchUrc(const char *l)
{
    if (strcmp(l, "ready") == 0)
    {
        Esp01s_Emit(ESP01S_EVT_READY, 0, 0, 0U);
        return 1U;
    }
    if ((strcmp(l, "WIFI CONNECTED") == 0) || (strcmp(l, "WIFI GOT IP") == 0))
    {
        Esp01s_Emit(ESP01S_EVT_WIFI_UP, 0, 0, 0U);
        return 1U;
    }
    if (strcmp(l, "WIFI DISCONNECT") == 0)
    {
        Esp01s_Emit(ESP01S_EVT_WIFI_DOWN, 0, 0, 0U);
        return 1U;
    }
    if (strncmp(l, "+MQTTCONNECTED:", (sizeof("+MQTTCONNECTED:") - 1U)) == 0)
    {
        Esp01s_Emit(ESP01S_EVT_MQTT_UP, 0, 0, 0U);
        return 1U;
    }
    if (strncmp(l, "+MQTTDISCONNECTED:", (sizeof("+MQTTDISCONNECTED:") - 1U)) == 0)
    {
        Esp01s_Emit(ESP01S_EVT_MQTT_DOWN, 0, 0, 0U);
        return 1U;
    }
    if ((strcmp(l, "CONNECT") == 0) || (strcmp(l, "ALREADY CONNECTED") == 0))
    {
        s_stats.tcp_ups++;
        Esp01s_Emit(ESP01S_EVT_TCP_UP, 0, 0, 0U);
        return 1U;
    }
    if (strcmp(l, "CLOSED") == 0)
    {
        s_stats.tcp_downs++;
        Esp01s_Emit(ESP01S_EVT_TCP_DOWN, 0, 0, 0U);
        return 1U;
    }
    return 0U;
}

/**
  * @brief  结束当前事务：置成功/失败状态并发出对应事件。
  *  
  * @param  ok  1 = 成功；0 = 失败
  *   
  * @retval 无
  */
static void Esp01s_Finalize(uint8_t ok)
{
    if (s_state == ESP01S_CMD_WAIT)
    {
        if ((s_expect_prompt != 0U) && (ok != 0U))
        {
            /* RAW 前缀的 OK：只说明命令被接受，真正的完成要等 '>' 之后的最终结果 */
            return;
        }
        s_expect_prompt = 0;
        s_state = (ok != 0U) ? ESP01S_CMD_DONE_OK : ESP01S_CMD_DONE_FAIL;
        s_cmd_echo_valid = 0;
        Esp01s_Emit((ok != 0U) ? ESP01S_EVT_OK : ESP01S_EVT_FAIL, 0, 0, 0U);
        return;
    }

    if (s_state == ESP01S_CMD_PROMPT)
    {
        /* payload 没写完就收到结果行：协议异常，按失败处理（数据未完整发出） */
        s_state = ESP01S_CMD_DONE_FAIL;
        s_cmd_echo_valid = 0;
        Esp01s_Emit(ESP01S_EVT_FAIL, 0, 0, 0U);
        return;
    }

    /* 空闲/已结束状态下的孤立结果行：多半是上一条的迟到应答。
       单独的 OK 往往是 +MQTTSUBRECV 之后模块自带的收尾行，
       它不属于任何事务，单独计 stray_ok 便于现场判断固件行为。 */
    s_stats.stale_dropped++;
    if (ok != 0U)
    {
        s_stats.stray_ok++;
    }
}

/**
  * @brief  把一整行分派到回显、迟到应答、URC、结果行或未知分支。
  *  
  * @param  无
  *   
  * @retval 无
  */
static void Esp01s_DispatchLine(void)
{
    char *l = Esp01s_Trim(s_line);
    uint16_t n = (uint16_t)strlen(l);


    if (n == 0U)
    {
        return;                     /* 只有空白的行（' > ' 之类）不参与判定 */
    }
    s_stats.lines++;


    /* 1. 命令回显：ATE0 生效前模块会原样回显收到的命令 */
    if ((s_cmd_echo_valid != 0U) && (s_cmd_echo_len == n) &&
        (memcmp(l, s_cmd_echo, n) == 0))
    {
        s_stats.echoes++;
        return;
    }

    /* 2. 迟到应答隔离窗口 */
    if (s_discard_stale != 0U)
    {
        if ((Esp01s_IsFinalOk(l) != 0U) || (Esp01s_IsFinalFail(l) != 0U))
        {
            s_discard_stale = 0;    /* 这条就是旧命令的最终应答，吃掉并关闭窗口 */
            s_cmd_echo_valid = 0;
            s_swallow_next_ok = 0;
            s_stats.stale_dropped++;
            return;
        }
        if (Esp01s_DispatchUrc(l) != 0U)
        {
            return;                 /* URC 必须生效（掉线事件不能漏），不计入丢弃 */
        }
        s_stats.stale_dropped++;
        return;
    }

    /* 3. 上一条的收尾 OK（SUB 数据后的 "\r\nOK"、+MQTTPUB:OK 后的 OK） */
    if (s_swallow_next_ok != 0U)
    {
        if (Esp01s_IsFinalOk(l) != 0U)
        {
            s_swallow_next_ok = 0;
            s_stats.swallow_ok++;
            s_cmd_echo_valid = 0;
            return;
        }
        s_swallow_next_ok = 0;      /* 不是 OK 就作废，不影响后续判定 */
    }

    /* 4. URC（含 ready / Wi-Fi / MQTT 连接状态） */
    if (Esp01s_DispatchUrc(l) != 0U)
    {
        s_cmd_echo_valid = 0;
        return;
    }

    /* 5. 发布结果：属于事务结果，但格式是 +MQTTPUB:OK/FAIL */
    if (strcmp(l, "+MQTTPUB:OK") == 0)
    {
        Esp01s_Emit(ESP01S_EVT_PUB_OK, 0, 0, 0U);
        if (s_expect_prompt != 0U)
        {
            s_swallow_next_ok = 1U; /* RAW 发布：其后固定跟一个 OK */
            s_swallow_hops    = 0U;
        }
        Esp01s_Finalize(1U);
        return;
    }
    if (strcmp(l, "+MQTTPUB:FAIL") == 0)
    {
        Esp01s_Emit(ESP01S_EVT_PUB_FAIL, 0, 0, 0U);
        if (s_expect_prompt != 0U)
        {
            s_swallow_next_ok = 1U;
            s_swallow_hops    = 0U;
        }
        Esp01s_Finalize(0U);
        return;
    }

    /* 5.4 CIPSEND 结果：SEND OK 属于事务成功，但不是裸 "OK" 行 */
    if (strcmp(l, "SEND OK") == 0)
    {
        Esp01s_Emit(ESP01S_EVT_SEND_OK, 0, 0, 0U);
        Esp01s_Finalize(1U);
        return;
    }

    /* 6. 通用结果 */
    if (Esp01s_IsFinalOk(l) != 0U)
    {
        Esp01s_Finalize(1U);
        return;
    }
    if (Esp01s_IsFinalFail(l) != 0U)
    {
        Esp01s_Finalize(0U);
        return;
    }

    /* 7. 其它行（+CIPSTA:...、+GMR:... 等）：交给上层抓取，不影响事务 */
    s_stats.unknown++;
    Esp01s_Emit(ESP01S_EVT_UNKNOWN, l, 0, 0U);
}

/**
  * @brief  把已按声明长度收齐的订阅消息交给回调，并复位子消息状态。
  *  
  * @param  无
  *   
  * @retval 无
  */
static void Esp01s_DeliverSub(void)
{
    if (s_sub_drop != 0U)
    {
        s_stats.sub_drop++;
    }
    else
    {
        s_stats.sub_msgs++;
        s_stats.sub_bytes += s_payload_len;
        Esp01s_Emit(ESP01S_EVT_SUBRECV, s_topic, s_payload, s_payload_len);
    }

    s_mode = ESP01S_MODE_LINE;
    s_line_len = 0U;
    s_payload_len = 0U;
    s_sub_remain = 0U;
    s_sub_drop = 0U;
    /* 订阅数据按声明长度收完即结束，不拦后续任何一行：
     * 紧跟的通用结果若属于正在等待的命令，必须让它完成事务；
     * 若当前没有活动事务，它会在收尾分支按“孤立结果”计入 stray_ok。 */
}

/* 头部解析：+MQTTSUBRECV:<LinkID>,"<topic>",<len>,   —— 成功即切 MODE_SUBDATA */
/**
  * @brief  解析加号订阅头（链路号、主题、长度），只在分隔点被调用。
  *  
  * @param  无
  *   
  * @retval 无
  */
static void Esp01s_TryParseSubHdr(void)
{
    uint16_t i = ESP01S_SUB_PREFIX_LEN;
    uint16_t topic_start;
    uint16_t topic_len = 0;
    uint32_t value = 0;
    uint8_t  digits = 0;

    /* LinkID */
    while ((i < s_line_len) && (s_line[i] >= '0') && (s_line[i] <= '9'))
    {
        i++;
    }
    if ((i >= s_line_len) || (s_line[i] != ','))
    {
        return;
    }
    i++;

    /* 主题：必须用引号包起来 */
    if ((i >= s_line_len) || (s_line[i] != '"'))
    {
        return;
    }
    i++;
    topic_start = i;
    while ((i < s_line_len) && (s_line[i] != '"'))
    {
        i++;
        topic_len++;
    }
    if (i >= s_line_len)
    {
        return;                     /* 闭合引号还没到 */
    }
    i++;
    if ((i >= s_line_len) || (s_line[i] != ','))
    {
        return;
    }
    i++;

    /* 长度 */
    while ((i < s_line_len) && (s_line[i] >= '0') && (s_line[i] <= '9'))
    {
        value = (value * 10U) + (uint32_t)(s_line[i] - '0');
        if (value > 0xFFFFU)
        {
            return;                 /* 长度非法：按普通行处理（随后会超长丢弃） */
        }
        digits++;
        i++;
    }
    if ((digits == 0U) || (i >= s_line_len) || (s_line[i] != ','))
    {
        return;
    }
    if ((uint16_t)(i + 1U) != s_line_len)
    {
        return;                     /* 逗号必须是本行最后一个字节才算头部收完 */
    }

    /* 头部成立 */
    s_sub_remain = (uint16_t)value;
    s_payload_len = 0U;
    if ((topic_len == 0U) || (topic_len >= ESP01S_TOPIC_MAX) || (value > ESP01S_PAYLOAD_MAX))
    {
        /* 主题或 payload 超限：不缓存，按声明长度整段丢弃并计数 */
        s_sub_drop = 1U;
        s_topic[0] = '\0';
    }
    else
    {
        (void)memcpy(s_topic, &s_line[topic_start], topic_len);
        s_topic[topic_len] = '\0';
        s_sub_drop = 0U;
    }

    s_line_len = 0U;
    s_mode = ESP01S_MODE_SUBDATA;

    if (s_sub_remain == 0U)
    {
        Esp01s_DeliverSub();        /* 0 长度：直接交付一条空 payload */
    }
}

/* +IPD 头部解析：+IPD,<link>,<len>:  或  +IPD,<len>:  —— 成功即切 MODE_IPDDATA */
/**
  * @brief  解析 "+IPD," 之后的链路号与长度字段，遇 ':' 调用。
  *
  * @param  无
  *
  * @retval 无
  * @note   解析失败按行处理（随后超长丢弃），绝不让一个坏包头把解析器卡死。
  */
static void Esp01s_TryParseIpdHdr(void)
{
    uint16_t i = ESP01S_IPD_PREFIX_LEN;
    uint16_t end;
    uint32_t v[2] = {0U, 0U};
    uint8_t  nd = 0U;          /* 已见逗号个数：0=只有 len，1=link,len */
    uint8_t  digits = 0U;

    if ((s_line_len <= (ESP01S_IPD_PREFIX_LEN + 1U)) ||
        (s_line[s_line_len - 1U] != ':'))
    {
        goto bad;
    }
    end = (uint16_t)(s_line_len - 1U);   /* ':' 的下标 */

    while (i < end)
    {
        char ch = s_line[i];

        if ((ch >= '0') && (ch <= '9'))
        {
            if (nd > 1U)
            {
                goto bad;
            }
            v[nd] = (v[nd] * 10U) + (uint32_t)(ch - '0');
            if (v[nd] > 0xFFFFU)
            {
                goto bad;
            }
            digits++;
        }
        else if (ch == ',')
        {
            if ((digits == 0U) || (nd >= 1U))
            {
                goto bad;
            }
            nd++;
            digits = 0U;
        }
        else
        {
            goto bad;
        }
        i++;
    }
    if (digits == 0U)
    {
        goto bad;
    }

    /* 本工程只用一条链路（ESP01S_TCP_LINK），链路号不参与分派：
       带号与不带号两种格式都要认，但收到的字节一律交给同一个 sink。 */
    s_ipd_remain = (nd == 0U) ? v[0] : v[1];

    s_stats.ipd_packets++;
    s_line_len = 0U;

    if (s_ipd_remain == 0U)
    {
        s_mode = ESP01S_MODE_LINE;  /* 空包：直接回到行解析 */
        return;
    }
    s_mode = ESP01S_MODE_IPDDATA;
    return;

bad:
    s_stats.ipd_bad++;
    s_mode = ESP01S_MODE_LINE;
    s_line_len = 0U;
}

/* '>' 提示符：把 RAW 数据按声明长度写出（不补 CRLF） */
/**
  * @brief  处理大于号提示符：进入 RAW 数据发送阶段。
  *  
  * @param  无
  *   
  * @retval 无
  */
static void Esp01s_OnPrompt(void)
{
    s_state = ESP01S_CMD_PROMPT;
    s_expect_prompt = 0;

    Esp01s_Emit(ESP01S_EVT_PROMPT, 0, 0, 0U);

    if (s_prompt_is_cip != 0U)
    {
        /* CIPSEND：'?' 之后写 len 字节原始数据，随后等 SEND OK / SEND FAIL */
        if (s_cip_sent < s_cip_len)
        {
            if (Esp01s_SendAll(&s_cip_data[s_cip_sent], (uint16_t)(s_cip_len - s_cip_sent)) != 0U)
            {
                s_cip_sent = s_cip_len;
            }
        }
        if (s_cip_sent >= s_cip_len)
        {
            s_state = ESP01S_CMD_WAIT;
        }
        return;
    }

    if (s_raw_sent < s_raw_len)
    {
        if (Esp01s_SendAll(&s_raw_data[s_raw_sent], (uint16_t)(s_raw_len - s_raw_sent)) != 0U)
        {
            s_raw_sent = s_raw_len;
        }
    }

    if (s_raw_sent >= s_raw_len)
    {
        s_state = ESP01S_CMD_WAIT;  /* 数据已全部写出，等 +MQTTPUB:OK / FAIL */
    }
}

/**
  * @brief  清空事务状态、缓冲游标与一次性标志。
  *  
  * @param  无
  *   
  * @retval 无
  */
static void Esp01s_ClearState(void)
{
    s_mode = ESP01S_MODE_LINE;
    s_line_overflow = 0U;
    s_line_len = 0U;
    s_line[0] = '\0';
    s_topic[0] = '\0';
    s_payload_len = 0U;
    s_sub_remain = 0U;
    s_sub_drop = 0U;
    s_cmd_echo_len = 0U;
    s_cmd_echo_valid = 0U;
    s_expect_prompt = 0U;
    s_swallow_next_ok = 0U;
    s_swallow_hops = 0U;
    s_discard_stale = 0U;
    s_stale_until = 0U;
    s_raw_len = 0U;
    s_raw_sent = 0U;
    s_cip_len = 0U;
    s_cip_sent = 0U;
    s_prompt_is_cip = 0U;
    s_ipd_remain = 0U;
    s_state = ESP01S_CMD_IDLE;
}

/* ---------------------------------------------------------------------- */

/**
  * @brief  注册发送函数与事件回调，并把状态机复位到空闲。
  *  
  * @param  tx  发送函数，把字节写入串口
  * @param  cb  事件回调，可为 NULL
  *   
  * @retval 无
  */
void Esp01s_Init(Esp01s_TxFn_t tx, Esp01s_EvtCb_t cb)
{
    s_tx = tx;
    s_cb = cb;
    Esp01s_ClearState();
    Esp01s_ResetStats();

    /* 行/主题缓冲首字节置 0，保证任何时刻 GetLine/GetTopic 返回合法 C 串 */
    s_line[0] = '\0';
    s_topic[0] = '\0';
}

/**
  * @brief  复位事务状态机与解析器（不重启模块、不动模块内配置）。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Esp01s_Reset(void)
{
    Esp01s_ClearState();
    s_line[0] = '\0';
    s_topic[0] = '\0';
}

/**
  * @brief  查询是否有命令事务在途。
  *  
  * @param  无
  *   
  * @retval 1 = 在途；0 = 空闲
  */
uint8_t Esp01s_IsBusy(void)
{
    return (uint8_t)((s_state == ESP01S_CMD_WAIT) || (s_state == ESP01S_CMD_PROMPT));
}

/**
  * @brief  隔离窗口到期检查：注册了时间源时，超过 ESP01S_STALE_GUARD_MS 就自动关闭。
  *
  * 窗口不能只靠"吃到一条旧结果"关闭：旧结果可能永远不来（模块已经复位），
  * 那样会永久吞掉后续命令的真应答；也不能靠新命令开始时无条件清零（那会让
  * 迟到的旧应答正好落进新事务）。所以这里用时间给它一个上界。
  *
  * @param  无
  *
  * @retval 无
  */
static void Esp01s_GuardClose(void)
{
    if (s_discard_stale == 0U)
    {
        return;
    }
    if (s_tick_fn == 0)
    {
        return;                     /* 没有时间源：保守地等旧结果或下次超时重置 */
    }
    if ((int32_t)(s_tick_fn() - s_stale_until) >= 0)
    {
        s_discard_stale = 0U;
        s_stale_until   = 0U;
    }
}

/**
  * @brief  查询是否仍处在迟到应答隔离窗口内。
  *
  * @param  无
  *
  * @retval  1 = 仍在窗口内（上层应先等待再重发）；0 = 不在窗口内
  */
uint8_t Esp01s_GuardBusy(void)
{
    Esp01s_GuardClose();
    return s_discard_stale;
}

/**
  * @brief  注册毫秒时间源（可选）。
  *
  * @param  fn  返回单调递增毫秒数的函数；传 0 表示取消注册
  *
  * @retval 无
  */
void Esp01s_SetTickFn(Esp01s_TickFn_t fn)
{
    s_tick_fn = fn;
    if (fn == 0)
    {
        s_stale_until = 0U;
    }
}

/**
  * @brief  返回当前事务状态。
  *  
  * @param  无
  *   
  * @retval 当前状态枚举值
  */
Esp01s_CmdState_t Esp01s_GetState(void)
{
    return s_state;
}

/**
  * @brief  发起一条普通 AT 命令事务；参数非法或已有事务在途时拒绝。
  *  
  * @param  cmd  完整命令文本，不含结尾回车换行
  *   
  * @retval 1 = 已发出；0 = 被拒绝（在途、需复位、参数非法或发送失败）
  */
uint8_t Esp01s_Begin(const char *cmd)
{
    uint16_t len;
    uint16_t total;

    if (cmd == 0)
    {
        s_stats.bad_param++;
        return 0U;
    }
    if ((Esp01s_IsBusy() != 0U) || (s_state == ESP01S_CMD_NEED_RESET))
    {
        s_stats.busy_reject++;
        return 0U;
    }
    if (Esp01s_GuardBusy() != 0U)
    {
        /* 刚超时不久：上一条命令的结果可能还在路上，此时发新命令会被旧结果顶掉。
           上层应当等窗口过期（Esp01s_GuardBusy 转 0）再重发。 */
        s_stats.busy_reject++;
        return 0U;
    }
    if (Esp01s_HasIllegal(cmd, 0U) != 0U)
    {
        s_stats.bad_param++;
        return 0U;
    }

    len = (uint16_t)strlen(cmd);
    total = (uint16_t)(len + 2U);
    if ((len == 0U) || (total >= ESP01S_CMD_MAX))
    {
        s_stats.bad_param++;
        return 0U;
    }

    /* 命令 + CRLF 一次发出，避免被别的写者插到中间 */
    (void)memcpy(s_send, cmd, len);
    s_send[len]      = '\r';
    s_send[len + 1U] = '\n';
    s_send[total]    = '\0';

    (void)memcpy(s_cmd_echo, cmd, len + 1U);
    s_cmd_echo_len = len;
    s_cmd_echo_valid = 1U;

    Esp01s_GuardClose();            /* 走到这里窗口必已过期；只是把标志收干净 */
    s_swallow_next_ok = 0U;
    s_expect_prompt = 0U;
    s_raw_len = 0U;
    s_raw_sent = 0U;
    s_state = ESP01S_CMD_WAIT;

    if (Esp01s_SendAll((const uint8_t *)s_send, total) == 0U)
    {
        s_state = ESP01S_CMD_DONE_FAIL;     /* 串口没吃下去，等于直接失败 */
        s_cmd_echo_valid = 0U;
        return 0U;
    }

    return 1U;
}

/**
  * @brief  发起 RAW 发布事务，并把负载暂存到内部缓冲等待提示符。
  *  
  * @param  topic  发布主题
  * @param  payload  负载数据
  * @param  len  负载长度，不得超过上限
  *   
  * @retval 1 = 已发出命令；0 = 被拒绝
  */
uint8_t Esp01s_BeginPubRaw(const char *topic, const uint8_t *payload, uint16_t len)
{
    int n;
    uint16_t tlen;

    if ((topic == 0) || (payload == 0 && len != 0U))
    {
        s_stats.bad_param++;
        return 0U;
    }
    if ((Esp01s_IsBusy() != 0U) || (s_state == ESP01S_CMD_NEED_RESET))
    {
        s_stats.busy_reject++;
        return 0U;
    }
    if (Esp01s_GuardBusy() != 0U)
    {
        /* 刚超时不久：上一条命令的结果可能还在路上，此时发新命令会被旧结果顶掉。
           上层应当等窗口过期（Esp01s_GuardBusy 转 0）再重发。 */
        s_stats.busy_reject++;
        return 0U;
    }
    if (Esp01s_HasIllegal(topic, 1U) != 0U)
    {
        s_stats.bad_param++;
        return 0U;
    }

    tlen = (uint16_t)strlen(topic);
    if ((tlen == 0U) || (tlen >= ESP01S_TOPIC_MAX) || (len > ESP01S_PAYLOAD_MAX))
    {
        s_stats.bad_param++;
        return 0U;
    }

    /* 先把 payload 复制进本模块静态区：出包要等 '>'，不能依赖调用方缓冲的寿命 */
    if (len > 0U)
    {
        (void)memcpy(s_raw_data, payload, len);
    }
    s_raw_len = len;
    s_raw_sent = 0U;

    n = snprintf(s_build, sizeof(s_build), "AT+MQTTPUBRAW=0,\"%s\",%u,1,0",
                 topic, (unsigned)len);
    if ((n <= 0) || ((uint32_t)(n + 2) >= (uint32_t)sizeof(s_send)))
    {
        s_stats.bad_param++;
        s_raw_len = 0U;
        return 0U;
    }

    (void)memcpy(s_cmd_echo, s_build, (uint16_t)n + 1U);
    s_cmd_echo_len = (uint16_t)n;
    s_cmd_echo_valid = 1U;

    Esp01s_GuardClose();            /* 走到这里窗口必已过期；只是把标志收干净 */
    s_swallow_next_ok = 0U;
    s_expect_prompt = 1U;           /* 前缀拿到 OK 还不算完成 */
    s_state = ESP01S_CMD_WAIT;

    (void)memcpy(s_send, s_build, (uint16_t)n);
    s_send[n]      = '\r';
    s_send[n + 1]  = '\n';
    s_send[n + 2]  = '\0';

    if (Esp01s_SendAll((const uint8_t *)s_send, (uint16_t)(n + 2)) == 0U)
    {
        s_state = ESP01S_CMD_DONE_FAIL;
        s_expect_prompt = 0U;
        s_cmd_echo_valid = 0U;
        s_raw_len = 0U;
        return 0U;
    }

    return 1U;
}

/**
  * @brief  事务超时处理：普通命令转为超时并隔离迟到应答，RAW 阶段转为需复位。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Esp01s_Timeout(void)
{
    if (s_state == ESP01S_CMD_PROMPT)
    {
        /* payload 只写出了一部分，模块仍把这些字节当数据继续等剩下的 -> 软件无法自救 */
        s_state = ESP01S_CMD_NEED_RESET;
        s_expect_prompt = 0U;
        s_cmd_echo_valid = 0U;
        s_stats.need_reset++;
        Esp01s_Emit(ESP01S_EVT_FAIL, 0, 0, 0U);
        return;
    }

    if (s_state == ESP01S_CMD_WAIT)
    {
        s_state = ESP01S_CMD_DONE_TIMEOUT;
        s_expect_prompt = 0U;
        s_cmd_echo_valid = 0U;
        s_discard_stale = 1U;       /* 打开隔离窗口，吃掉之后才到的旧应答 */
        /* 有毫秒时间源时给窗口一个上界：旧应答可能永远不来（模块已复位），
           不能让窗口一直开着把下一条命令的真 OK 也吞掉。 */
        s_stale_until = (s_tick_fn != 0) ? (s_tick_fn() + ESP01S_STALE_GUARD_MS) : 0U;
        s_stats.timeout++;
    }
}

/**
  * @brief  把串口收到的字节流喂给行解析与子消息解析。
  *  
  * @param  data  本次收到的数据
  * @param  len  字节数
  *   
  * @retval 无
  */
void Esp01s_Feed(const uint8_t *data, uint16_t len)
{
    uint16_t i = 0U;

    if ((data == 0) || (len == 0U))
    {
        return;
    }

    s_stats.bytes_in += len;

    while (i < len)
    {
        uint8_t b;

        /* 1. TCP 数据段：按声明长度整块交给接收 sink，不做任何文本匹配。
              +IPD 的内容里常见 "\r\nOK\r\n"、"+MQTTCONNECTED:" 这类文本，
              若走行解析会被当成真实应答，所以必须先整块搬走。 */
        if (s_mode == ESP01S_MODE_IPDDATA)
        {
            uint32_t avail = (uint32_t)(len - i);
            uint16_t chunk = (uint16_t)((s_ipd_remain < avail) ? s_ipd_remain : avail);

            if (s_rx_sink != 0)
            {
                s_rx_sink(&data[i], chunk);
                s_stats.ipd_bytes += chunk;
            }
            else
            {
                s_stats.ipd_dropped += chunk;
            }

            s_ipd_remain -= chunk;
            i = (uint16_t)(i + chunk);

            if (s_ipd_remain == 0U)
            {
                s_mode = ESP01S_MODE_LINE;
                s_line_len = 0U;
            }
            continue;
        }

        b = data[i];
        i++;

        /* 2. 数据段：只按长度消费，不做任何文本匹配 */
        if (s_mode == ESP01S_MODE_SUBDATA)
        {
            if (s_sub_drop == 0U)
            {
                if (s_payload_len < ESP01S_PAYLOAD_MAX)
                {
                    s_payload[s_payload_len] = b;
                    s_payload_len++;
                }
            }
            if (s_sub_remain > 0U)
            {
                s_sub_remain--;
            }
            if (s_sub_remain == 0U)
            {
                Esp01s_DeliverSub();
            }
            continue;
        }

        /* 3. 超长行：丢弃到行尾再恢复 */
        if (s_line_overflow != 0U)
        {
            if (b == '\r')
            {
                s_line_overflow = 0U;
                s_line_len = 0U;
                s_mode = ESP01S_MODE_LINE;
            }
            continue;
        }

        /* 4. 行尾：只认 CR；LF 是 CRLF 的第二个字节，直接忽略 */
        if (b == '\r')
        {
            if (s_line_len == 0U)
            {
                continue;
            }
            s_line[s_line_len] = '\0';
            s_line_len = 0U;
            if ((s_mode == ESP01S_MODE_SUBHDR) || (s_mode == ESP01S_MODE_IPDHDR))
            {
                s_mode = ESP01S_MODE_LINE;      /* 头部没解析成功，整行按未知处理 */
                s_stats.unknown++;
                Esp01s_Emit(ESP01S_EVT_UNKNOWN, Esp01s_Trim(s_line), 0, 0U);
            }
            else
            {
                Esp01s_DispatchLine();
            }
            continue;
        }
        if (b == '\n')
        {
            continue;
        }

        /* 5. 单独的 '>'：RAW 提示符（行首、缓冲区为空、且确实在等它） */
        if ((b == '>') && (s_line_len == 0U) && (s_expect_prompt != 0U))
        {
            Esp01s_OnPrompt();
            continue;
        }

        /* 6. 普通累积；长度到顶就丢弃到行尾 */
        if ((s_mode == ESP01S_MODE_SUBHDR) || (s_mode == ESP01S_MODE_IPDHDR))
        {
            if (s_line_len >= (ESP01S_HDR_MAX - 1U))
            {
                s_line_overflow = 1U;
                s_stats.line_too_long++;
                continue;
            }
        }
        else
        {
            if (s_line_len >= (ESP01S_LINE_MAX - 1U))
            {
                s_line_overflow = 1U;
                s_stats.line_too_long++;
                continue;
            }
        }

        s_line[s_line_len] = (char)b;
        s_line_len++;

        if (s_mode == ESP01S_MODE_LINE)
        {
            /* 两种二进制头都要在"前缀刚好攒满"的瞬间切模式：
               +IPD,<..>:       —— 数据紧跟冒号，中间没有 CRLF
               +MQTTSUBRECV:... —— 数据跟在长度字段的逗号之后 */
            if ((s_line_len <= ESP01S_IPD_PREFIX_LEN) &&
                (memcmp(s_line, ESP01S_IPD_PREFIX, s_line_len) == 0))
            {
                if (s_line_len == ESP01S_IPD_PREFIX_LEN)
                {
                    s_mode = ESP01S_MODE_IPDHDR;
                }
            }
            else if ((s_line_len == ESP01S_SUB_PREFIX_LEN) &&
                     (memcmp(s_line, ESP01S_SUB_PREFIX, ESP01S_SUB_PREFIX_LEN) == 0))
            {
                s_mode = ESP01S_MODE_SUBHDR;
            }
        }
        else if (s_mode == ESP01S_MODE_IPDHDR)
        {
            if (b == ':')
            {
                Esp01s_TryParseIpdHdr();        /* 成功即切 IPDDATA */
            }
        }
        else
        {
            if (b == ',')
            {
                Esp01s_TryParseSubHdr();
            }
        }
    }

    /* 收尾 OK 的期待只在"紧随其后"的有限几批数据里有效：
       订阅消息的尾随 OK 通常和 payload 在同一批串口数据里到达；若跨了
       好几批还没来，说明这条 URC 根本没有尾随 OK，再等下去会把下一条
       命令的真 OK 吞掉。用批次数给这个期待一个上界。 */
    if (s_swallow_next_ok != 0U)
    {
        s_swallow_hops++;
        if (s_swallow_hops > ESP01S_SWALLOW_MAX_HOPS)
        {
            s_swallow_next_ok = 0U;
            s_swallow_hops    = 0U;
            s_stats.swallow_expired++;
        }
    }
}

/**
  * @brief  返回最近一次完成的应答行。
  *  
  * @param  无
  *   
  * @retval 以 0 结尾的行文本
  */
const char *Esp01s_GetLine(void)
{
    return s_line;
}

/**
  * @brief  返回最近一条订阅消息的主题。
  *  
  * @param  无
  *   
  * @retval 以 0 结尾的主题文本
  */
const char *Esp01s_GetTopic(void)
{
    return s_topic;
}

/**
  * @brief  读取解析与事务统计（收字节、行数、超限、溢出、超时等）。
  *  
  * @param  stats  输出结构，回填统计副本
  *   
  * @retval 无
  */
void Esp01s_GetStats(Esp01s_Stats_t *stats)
{
    if (stats == 0)
    {
        return;
    }
    *stats = s_stats;
}

/**
  * @brief  清零解析与事务统计。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Esp01s_ResetStats(void)
{
    uint8_t *p = (uint8_t *)&s_stats;
    uint32_t i;

    for (i = 0U; i < sizeof(Esp01s_Stats_t); i++)
    {
        p[i] = 0U;
    }
}

/* ---------------- 便捷指令 ------------------------------------------------- */

/* 拼串结果体检：snprintf 截断或失败一律拒绝，绝不把半条命令发出去 */
/**
  * @brief  把内部拼接缓冲（有效长度 n）作为命令发出，并做截断检查。
  *  
  * @param  n  拼接结果的有效长度，负值表示拼装失败
  *   
  * @retval 1 = 已发出；0 = 被拒绝
  */
static uint8_t Esp01s_BeginBuilt(int n)
{
    if ((n <= 0) || ((uint32_t)n >= (uint32_t)sizeof(s_build)))
    {
        s_stats.bad_param++;
        return 0U;
    }
    return Esp01s_Begin(s_build);
}

/**
  * @brief  发送 AT，探测模块是否在线并正常应答。
  *  
  * @param  无
  *   
  * @retval 1 = 已发出；0 = 被拒绝
  */
uint8_t Esp01s_Cmd_Probe(void)
{
    return Esp01s_Begin("AT");
}

/**
  * @brief  发送 ATE0，关闭命令回显。
  *  
  * @param  无
  *   
  * @retval 1 = 已发出；0 = 被拒绝
  */
uint8_t Esp01s_Cmd_EchoOff(void)
{
    return Esp01s_Begin("ATE0");
}

/**
  * @brief  发送 AT+GMR，读取模块固件版本。
  *  
  * @param  无
  *   
  * @retval 1 = 已发出；0 = 被拒绝
  */
uint8_t Esp01s_Cmd_Gmr(void)
{
    return Esp01s_Begin("AT+GMR");
}

/**
  * @brief  发送 AT+SYSSTORE=0，避免配置反复写 Flash。
  *  
  * @param  无
  *   
  * @retval 1 = 已发出；0 = 被拒绝
  */
uint8_t Esp01s_Cmd_SysStoreOff(void)
{
    return Esp01s_Begin("AT+SYSSTORE=0");
}

/**
  * @brief  发送 AT+CWMODE=1，把模块设为 Station 模式。
  *  
  * @param  无
  *   
  * @retval 1 = 已发出；0 = 被拒绝
  */
uint8_t Esp01s_Cmd_CwModeStation(void)
{
    return Esp01s_Begin("AT+CWMODE=1");
}

/**
  * @brief  发送 AT+CWJAP，连接指定热点。
  *  
  * @param  ssid  热点名称，不得含引号与转义字符
  * @param  password  热点密码，不得含引号与转义字符
  *   
  * @retval 1 = 已发出；0 = 被拒绝（参数非法或事务在途）
  */
uint8_t Esp01s_Cmd_CwJap(const char *ssid, const char *password)
{
    int n;

    if ((ssid == 0) || (password == 0))
    {
        s_stats.bad_param++;
        return 0U;
    }
    if ((Esp01s_HasIllegal(ssid, 1U) != 0U) || (Esp01s_HasIllegal(password, 1U) != 0U))
    {
        s_stats.bad_param++;
        return 0U;
    }

    n = snprintf(s_build, sizeof(s_build), "AT+CWJAP=\"%s\",\"%s\"", ssid, password);
    return Esp01s_BeginBuilt(n);
}

/**
  * @brief  发送 AT+CIPSTA?，查询模块当前 IP。
  *  
  * @param  无
  *   
  * @retval 1 = 已发出；0 = 被拒绝
  */
uint8_t Esp01s_Cmd_CipStaQuery(void)
{
    return Esp01s_Begin("AT+CIPSTA?");
}

/**
  * @brief  发送 AT+CWJAP?，查询当前热点连接信息。
  *  
  * @param  无
  *   
  * @retval 1 = 已发出；0 = 被拒绝
  */
uint8_t Esp01s_Cmd_CwJapQuery(void)
{
    return Esp01s_Begin("AT+CWJAP?");
}

/**
  * @brief  发送 AT+MQTTUSERCFG，写入客户端 ID 与账号。
  *  
  * @param  client_id  客户端 ID，不得为空或含非法字符
  * @param  user  用户名，可为空串表示匿名
  * @param  password  密码，可为空串；不写入日志
  *   
  * @retval 1 = 已发出；0 = 被拒绝
  */
uint8_t Esp01s_Cmd_MqttUserCfg(const char *client_id, const char *user, const char *password)
{
    int n;

    if ((client_id == 0) || (user == 0) || (password == 0))
    {
        s_stats.bad_param++;
        return 0U;
    }
    if ((Esp01s_HasIllegal(client_id, 1U) != 0U) ||
        (Esp01s_HasIllegal(user, 1U) != 0U) ||
        (Esp01s_HasIllegal(password, 1U) != 0U))
    {
        s_stats.bad_param++;
        return 0U;
    }

    /* scheme=1（普通 MQTT/TCP）；该模块版本不承诺 MQTT over TLS，见 AT.4 */
    n = snprintf(s_build, sizeof(s_build), "AT+MQTTUSERCFG=0,1,\"%s\",\"%s\",\"%s\",0,0,\"\"",
                 client_id, user, password);
    return Esp01s_BeginBuilt(n);
}

/**
  * @brief  发送 AT+MQTTCONNCFG，设置保活时间并关闭模块自动重连。
  *  
  * @param  无
  *   
  * @retval 1 = 已发出；0 = 被拒绝
  */
uint8_t Esp01s_Cmd_MqttConnCfg(void)
{
    /* keepalive=60s，模块自动重连=0（重连由本工程状态机负责，避免两套重连打架） */
    return Esp01s_Begin("AT+MQTTCONNCFG=0,60,0,\"\",\"\",0,0");
}

/**
  * @brief  发送 AT+MQTTCONN，连接指定 Broker。
  *  
  * @param  host  Broker 主机名或地址
  * @param  port  Broker 端口，通常 1883
  *   
  * @retval 1 = 已发出；0 = 被拒绝
  */
uint8_t Esp01s_Cmd_MqttConn(const char *host, uint16_t port)
{
    int n;

    if (host == 0)
    {
        s_stats.bad_param++;
        return 0U;
    }
    if ((Esp01s_HasIllegal(host, 1U) != 0U) || (port == 0U))
    {
        s_stats.bad_param++;
        return 0U;
    }

    n = snprintf(s_build, sizeof(s_build), "AT+MQTTCONN=0,\"%s\",%u,0", host, (unsigned)port);
    return Esp01s_BeginBuilt(n);
}

/**
  * @brief  发送 AT+MQTTSUB，订阅指定主题（QoS 1）。
  *  
  * @param  topic  订阅主题，长度不得超过上限
  *   
  * @retval 1 = 已发出；0 = 被拒绝
  */
uint8_t Esp01s_Cmd_MqttSub(const char *topic)
{
    int n;

    if ((topic == 0) || (topic[0] == '\0'))
    {
        s_stats.bad_param++;
        return 0U;
    }
    if (Esp01s_HasIllegal(topic, 1U) != 0U)
    {
        s_stats.bad_param++;
        return 0U;
    }

    n = snprintf(s_build, sizeof(s_build), "AT+MQTTSUB=0,\"%s\",1", topic);
    return Esp01s_BeginBuilt(n);
}

/**
  * @brief  发送 AT+MQTTCONN?，查询 MQTT 连接状态。
  *  
  * @param  无
  *   
  * @retval 1 = 已发出；0 = 被拒绝
  */
uint8_t Esp01s_Cmd_MqttConnQuery(void)
{
    return Esp01s_Begin("AT+MQTTCONN?");
}

/**
  * @brief  发送 AT+MQTTCLEAN，清理 MQTT 会话与配置。
  *  
  * @param  无
  *   
  * @retval 1 = 已发出；0 = 被拒绝
  */
uint8_t Esp01s_Cmd_MqttClean(void)
{
    return Esp01s_Begin("AT+MQTTCLEAN=0");
}

/**
  * @brief  原样发送一条自定义 AT 命令，供扩展与排查使用。
  *  
  * @param  cmd  完整命令文本，不含结尾回车换行
  *   
  * @retval 1 = 已发出；0 = 被拒绝
  */
uint8_t Esp01s_Cmd_Raw(const char *cmd)
{
    return Esp01s_Begin(cmd);
}


/* ---------------- TCP socket（T029：HTTP 下载用）------------------------- */

/**
  * @brief  注册 TCP 数据接收 sink；传 0 表示丢弃。
  *
  * @param  fn  接收回调，数据只在下一次 Feed 之前有效
  *
  * @retval 无
  */
void Esp01s_SetRxSink(Esp01s_RxSink_t fn)
{
    s_rx_sink = fn;
}

/**
  * @brief  查询 TCP 工作模式（0=普通，1=透传）。
  *
  * @param  无
  *
  * @retval 1 = 已发出；0 = 被拒绝
  */
uint8_t Esp01s_Cmd_CipModeQuery(void)
{
    return Esp01s_Begin("AT+CIPMODE?");
}

/**
  * @brief  把 TCP 链路设回普通模式（透传模式下没有 +IPD 头，无法解析 HTTP）。
  *
  * @param  无
  *
  * @retval 1 = 已发出；0 = 被拒绝
  */
uint8_t Esp01s_Cmd_CipModeNormal(void)
{
    return Esp01s_Begin("AT+CIPMODE=0");
}

/**
  * @brief  建立一条 TCP 链路（AT+CIPSTART=<link>,"TCP","host",port）。
  *
  * @param  link  链路号（0..4），本工程固定用 0
  * @param  host  域名或点分 IP（不能含 CR/LF/引号）
  * @param  port  端口
  *
  * @retval 1 = 已发出；0 = 被拒绝（参数非法/在途/需复位）
  * @note   成功判定：先来 "CONNECT"（URC），随后 "OK" 结束事务；
  *         失败常见 "DNS Fail"、"ERROR"、"+CWJAP:..."。
  */
uint8_t Esp01s_Cmd_CipStart(uint8_t link, const char *host, uint16_t port)
{
    int n;

    if ((host == 0) || (port == 0U))
    {
        s_stats.bad_param++;
        return 0U;
    }
    if (Esp01s_HasIllegal(host, 1U) != 0U)
    {
        s_stats.bad_param++;
        return 0U;
    }

    n = snprintf(s_build, sizeof(s_build), "AT+CIPSTART=%u,\"TCP\",\"%s\",%u",
                 (unsigned)link, host, (unsigned)port);
    if (n <= 0)
    {
        s_stats.bad_param++;
        return 0U;
    }

    return Esp01s_Begin(s_build);
}

/**
  * @brief  关闭 TCP 链路（AT+CIPCLOSE=<link>）。
  *
  * @param  link  链路号
  *
  * @retval 1 = 已发出；0 = 被拒绝
  */
uint8_t Esp01s_Cmd_CipClose(uint8_t link)
{
    int n;

    n = snprintf(s_build, sizeof(s_build), "AT+CIPCLOSE=%u", (unsigned)link);
    if (n <= 0)
    {
        s_stats.bad_param++;
        return 0U;
    }

    return Esp01s_Begin(s_build);
}

/**
  * @brief  经链路发一段原始字节（AT+CIPSEND=<len> 三段式）。
  *
  * @param  data  待发数据（可为二进制，可含 CR/LF/"OK"）
  * @param  len   长度（1..ESP01S_CIPSEND_MAX）
  *
  * @retval 1 = 已发出命令；0 = 被拒绝
  * @note   完成事件是 ESP01S_EVT_SEND_OK；SEND FAIL 走 ESP01S_EVT_FAIL。
  *         第 3 步中途失败时模块仍在等数据，与 MQTTPUBRAW 一样只能等人工复位。
  */
uint8_t Esp01s_BeginCipSend(const uint8_t *data, uint16_t len)
{
    int n;

    if ((data == 0) || (len == 0U) || (len > ESP01S_CIPSEND_MAX))
    {
        s_stats.bad_param++;
        return 0U;
    }
    if ((Esp01s_IsBusy() != 0U) || (s_state == ESP01S_CMD_NEED_RESET))
    {
        s_stats.busy_reject++;
        return 0U;
    }
    if (Esp01s_GuardBusy() != 0U)
    {
        s_stats.busy_reject++;
        return 0U;
    }

    (void)memcpy(s_cip_data, data, len);
    s_cip_len  = len;
    s_cip_sent = 0U;

    n = snprintf(s_build, sizeof(s_build), "AT+CIPSEND=%u", (unsigned)len);
    if ((n <= 0) || ((uint32_t)(n + 2) >= (uint32_t)sizeof(s_send)))
    {
        s_stats.bad_param++;
        s_cip_len = 0U;
        return 0U;
    }

    (void)memcpy(s_cmd_echo, s_build, (uint16_t)n + 1U);
    s_cmd_echo_len   = (uint16_t)n;
    s_cmd_echo_valid = 1U;

    Esp01s_GuardClose();
    s_swallow_next_ok = 0U;
    s_expect_prompt   = 1U;     /* 命令的 OK 不算完成，要等 '>' */
    s_prompt_is_cip   = 1U;
    s_state = ESP01S_CMD_WAIT;

    (void)memcpy(s_send, s_build, (uint16_t)n);
    s_send[n]     = '\r';
    s_send[n + 1] = '\n';
    s_send[n + 2] = '\0';

    if (Esp01s_SendAll((const uint8_t *)s_send, (uint16_t)(n + 2)) == 0U)
    {
        s_state = ESP01S_CMD_DONE_FAIL;
        s_expect_prompt = 0U;
        s_prompt_is_cip = 0U;
        s_cmd_echo_valid = 0U;
        s_cip_len = 0U;
        return 0U;
    }

    return 1U;
}

/************************ (C) COPYRIGHT *****END OF FILE****/

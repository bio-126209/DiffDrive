/**
  ******************************************************************************
  * @file    test_esp01s.c
  * @brief   ESP01S 解析器主机自测（gcc，不进 Keil 工程）
  * @author  DSH
  * @date    2026-12-08
  *
  * 目的：+IPD 的二进制流式解析与 MQTT 订阅解析共用同一台解析器，任何一处
  *       把"数据段里的文本"当成应答，现场就会出现莫名其妙的提前完成事务。
  *       这里用合成字节流把边界钉死。跑法见同目录 run_test.cmd。
  ******************************************************************************
  */

#include <stdio.h>
#include <string.h>

#include "../ESP01S.h"

static int g_fail; /**< 累计失败的断言数，main 据此决定退出码 */
static int g_case; /**< 当前用例号，Begin 里递增并打印 */

/**
 * @brief 发送替身：丢弃命令字节，直接回报满额。
 *
 * @param[in]  data 待发往模块的 AT 命令字节（本替身不使用）
 * @param[in]  len  字节数
 * @return 恒为 len，表示命令已全部发出
 * @note 模拟 AT 下行成功；用例只校验解析器行为，不核对发出的命令内容。
 */
static uint16_t TxStub(const uint8_t *data, uint16_t len)
{
    (void)data;
    return len;
}

static char     g_rx[512]; /**< 模组侧收到的 AT 命令拼接缓冲 */
static uint16_t g_rx_len; /**< g_rx 里已拼接的字节数 */
static int      g_evt_ok, g_evt_fail, g_evt_tcp_up, g_evt_tcp_down, g_evt_send_ok;

/**
 * @brief 接收替身：把 +IPD 交付的正文累积进 g_rx。
 *
 * @param[in]  data 正文片段起点
 * @param[in]  len  片段字节数
 * @note 超出 g_rx 容量的尾巴丢弃；g_rx_len 是断言时用的累计长度。
 */
static void RxSink(const uint8_t *data, uint16_t len)
{
    if ((uint32_t)g_rx_len + (uint32_t)len <= sizeof(g_rx))
    {
        memcpy(&g_rx[g_rx_len], data, len);
        g_rx_len = (uint16_t)(g_rx_len + len);
    }
}

/**
 * @brief 事件替身：按事件类型累加各自的计数器。
 *
 * @param[in]  evt     事件类型（OK/FAIL/TCP_UP/TCP_DOWN/SEND_OK）
 * @param[in]  topic   MQTT 主题，socket 类事件恒为 0
 * @param[in]  payload 载荷指针，本替身不使用
 * @param[in]  len     载荷长度，本替身不使用
 * @note 只统计上述 5 类事件，READY、WIFI、MQTT 等其余事件直接忽略。
 */
static void EvtCb(Esp01s_Event_t evt, const char *topic, const uint8_t *payload, uint16_t len)
{
    (void)topic;
    (void)payload;
    (void)len;
    if (evt == ESP01S_EVT_OK)       { g_evt_ok++; }
    if (evt == ESP01S_EVT_FAIL)     { g_evt_fail++; }
    if (evt == ESP01S_EVT_TCP_UP)   { g_evt_tcp_up++; }
    if (evt == ESP01S_EVT_TCP_DOWN) { g_evt_tcp_down++; }
    if (evt == ESP01S_EVT_SEND_OK)  { g_evt_send_ok++; }
}

/**
 * @brief 打印用例标题，复位计数器与解析器。
 *
 * @param[in]  name 用例名，打印在 "case NN" 之后
 * @note 清 g_rx 与五类事件计数，并调 Esp01s_Reset/ResetStats，保证用例互不影响。
 */
static void Begin(const char *name)
{
    g_case++;
    g_rx_len = 0;
    g_evt_ok = g_evt_fail = g_evt_tcp_up = g_evt_tcp_down = g_evt_send_ok = 0;
    memset(g_rx, 0, sizeof(g_rx));
    Esp01s_Reset();
    Esp01s_ResetStats();
    printf("case %02d  %-48s", g_case, name);
}

/**
 * @brief 断言：失败时打印 [FAIL] 并累加 g_fail。
 *
 * @param[in]  cond 断言条件，非 0 视为通过
 * @param[in]  what 断言说明，失败时原样打印
 * @note 不中断用例，也不统计通过数；main 末尾据 g_fail 决定退出码。
 */
static void Check(int cond, const char *what)
{
    if (!cond)
    {
        printf("  [FAIL] %s\n", what);
        g_fail++;
    }
}

/**
 * @brief 打印本用例的结束标记 "ok"。
 *
 * @note 用例结尾无条件调用，断言失败时同样会打印，不能拿它当作通过标记。
 */
static void End(void)
{
    printf("  ok\n");
}

/**
 * @brief 把字符串按一次写入喂给解析器。
 *
 * @param[in]  s 以 '\0' 结尾的模拟串口输入
 * @note 拆包场景就多次调用；本函数不做任何切分，边界由调用者决定。
 */
static void FeedStr(const char *s)
{
    Esp01s_Feed((const uint8_t *)s, (uint16_t)strlen(s));
}

/**
 * @brief 主机自测入口：跑完 10 个 +IPD 与事件用例并汇总。
 *
 * @return 0 全部通过；1 存在失败
 * @note 用合成字节流直接喂 Esp01s_Feed，模拟串口收包，不依赖 MCU 与外设。
 */
int main(void)
{
    Esp01s_Stats_t st;

    Esp01s_Init(TxStub, EvtCb);
    Esp01s_SetRxSink(RxSink);

    /* 1. 普通 OK */
    Begin("plain OK finalizes transaction");
    Esp01s_Begin("AT");
    FeedStr("AT\r\r\nOK\r\n");
    Check(g_evt_ok == 1, "OK event");
    End();

    /* 2. CIPSTART：CONNECT 是 URC，OK 才结束事务 */
    Begin("CIPSTART -> CONNECT(URC) + OK");
    Esp01s_Cmd_CipStart(0, "a.example", 80);
    FeedStr("AT+CIPSTART=0,\"TCP\",\"a.example\",80\r\r\nCONNECT\r\n\r\nOK\r\n");
    Check(g_evt_tcp_up == 1, "TCP_UP");
    Check(g_evt_ok == 1, "OK event");
    End();

    /* 3. +IPD 单包，紧跟在 CIPSEND 的 SEND OK 之后 */
    Begin("+IPD body delivered to sink");
    Esp01s_BeginCipSend((const uint8_t *)"GET / HTTP/1.1\r\n\r\n", 18);
    FeedStr("AT+CIPSEND=18\r\r\nOK\r\n> ");
    FeedStr("GET / HTTP/1.1\r\n\r\n");
    FeedStr("\r\nSEND OK\r\n+IPD,0,5:hello");
    Check(g_evt_send_ok == 1, "SEND OK");
    Check(g_rx_len == 5 && memcmp(g_rx, "hello", 5) == 0, "payload");
    End();

    /* 4. IPD 内容里含 "\r\nOK\r\n"：必须原样交出，不能触发 OK 事件 */
    Begin("IPD body containing CRLF OK is data");
    Esp01s_Begin("AT");
    FeedStr("+IPD,0,6:\r\nOK\r\n");
    Check(g_rx_len == 6 && memcmp(g_rx, "\r\nOK\r\n", 6) == 0, "payload");
    Check(g_evt_ok == 0, "no bogus OK");
    End();

    /* 5. 头部被拆到多次 Feed，正文也被拆开 */
    Begin("split +IPD header and body");
    FeedStr("+IP");
    FeedStr("D,0,1");
    FeedStr("0:01234");
    FeedStr("56789");
    Check(g_rx_len == 10 && memcmp(g_rx, "0123456789", 10) == 0, "payload");
    End();

    /* 6. 不带 link 号的格式：+IPD,<len>: */
    Begin("+IPD without link id");
    FeedStr("+IPD,4:abcd");
    Check(g_rx_len == 4 && memcmp(g_rx, "abcd", 4) == 0, "payload");
    End();

    /* 7. 连续两个 IPD 包 */
    Begin("two IPD packets back to back");
    FeedStr("+IPD,0,3:abc+IPD,0,2:de");
    Check(g_rx_len == 5 && memcmp(g_rx, "abcde", 5) == 0, "payload");
    Esp01s_GetStats(&st);
    Check(st.ipd_packets == 2, "ipd_packets==2");
    End();

    /* 8. 坏头：非数字长度 -> 计入 ipd_bad，不卡死，后续仍能解析 */
    Begin("malformed +IPD header recovers");
    Esp01s_Begin("AT");
    FeedStr("+IPD,0,x9:zz\r\nOK\r\n");
    Esp01s_GetStats(&st);
    Check(st.ipd_bad == 1, "ipd_bad==1");
    Check(g_evt_ok == 1, "still parses following OK");
    End();

    /* 9. CLOSED */
    Begin("CLOSED raises TCP_DOWN");
    FeedStr("\r\nCLOSED\r\n");
    Check(g_evt_tcp_down == 1, "TCP_DOWN");
    End();

    /* 10. CIPSEND 发超限长度被拒 */
    Begin("BeginCipSend rejects oversize");
    Check(Esp01s_BeginCipSend((const uint8_t *)"x", ESP01S_CIPSEND_MAX + 1U) == 0U, "reject");
    End();

    printf("\n%s  (%d cases, %d failures)\n",
           g_fail == 0 ? "ALL PASS" : "FAILED", g_case, g_fail);
    return g_fail == 0 ? 0 : 1;
}

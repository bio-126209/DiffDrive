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

static int g_fail;
static int g_case;

/**
 * @brief  测试替身：记录发给模块的命令字节
 *
 * @param[in]  data  待发送数据
 * @param[in]  len   长度
 *
 * @retval 恒等于 len
 */

static uint16_t TxStub(const uint8_t *data, uint16_t len)
{
    (void)data;
    return len;
}

static char     g_rx[512];
static uint16_t g_rx_len;
static int      g_evt_ok, g_evt_fail, g_evt_tcp_up, g_evt_tcp_down, g_evt_send_ok;

/**
 * @brief  测试替身：记录 +IPD 交付的正文
 *
 * @param[in]  data  正文片段
 * @param[in]  len   长度
 *
 * @retval 无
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
 * @brief  测试替身：记录 TCP_UP / TCP_DOWN / SEND_OK 事件
 *
 * @param[in]  evt      事件类型
 * @param[in]  topic    MQTT 主题（socket 事件恒为 0）
 * @param[in]  payload  载荷（恒为 0）
 * @param[in]  len      载荷长度
 *
 * @retval 无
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
 * @brief  打印用例标题并复位计数
 *
 * @param[in]  name  用例名
 *
 * @retval 无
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
 * @brief  断言并累计通过/失败数
 *
 * @param[in]  cond  断言条件
 * @param[in]  what  断言说明
 *
 * @retval 无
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
 * @brief  打印本用例结果
 *
 * @retval 无
 */

static void End(void)
{
    printf("  ok\n");
}

/**
 * @brief  把字符串按字节喂入解析器
 *
 * @param[in]  s  以 '\0' 结尾的模拟串口输入
 *
 * @retval 无
 */

static void FeedStr(const char *s)
{
    Esp01s_Feed((const uint8_t *)s, (uint16_t)strlen(s));
}

/**
 * @brief  主机自测入口（gcc 编译，不依赖 MCU）
 *
 * @retval 0  全部用例通过；1  存在失败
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

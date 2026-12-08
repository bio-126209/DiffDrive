/**
  ******************************************************************************
  * @file    test_http.c
  * @brief   HttpClient 主机自测（gcc 编译，不依赖 MCU）
  * @author  DSH
  * @date    2026-12-08
  *
  * @note    用构造的响应报文覆盖状态机各分支；运行：run_test.cmd。
  ******************************************************************************
  */

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "HttpClient.h"

/* 用例计数：g_case 为当前用例号，g_pass/g_fail 累计断言结果 */
static int g_case = 0; /**< 当前用例号，Begin 里递增并打印 */
static int g_pass = 0; /**< 累计通过的断言数 */
static int g_fail = 0; /**< 累计失败的断言数，main 据此决定退出码 */

/* 发送替身：记录客户端实际发出的请求字节 */
static char     g_req[2048];
static uint16_t g_req_len = 0U; /**< g_req 里已记录的请求字节数 */

/* 正文替身：记录交付的正文；g_body_fail_after 用于构造 sink 拒绝场景 */
static uint8_t  g_body[8192];
static uint32_t g_body_len = 0U; /**< g_body 里已交付的正文长度 */
static uint32_t g_body_fail_after = 0xFFFFFFFFUL; /**< 交付到该长度后让 sink 返回 1，构造中止场景；0xFFFFFFFF 表示不中止 */

static uint16_t SendStub(const uint8_t *data, uint16_t len);
static uint8_t  BodySink(const uint8_t *data, uint16_t len);
static void     Begin(const char *name);
static void     Check(int cond, const char *what);
static void     End(void);
static void     FeedAll(const char *s);

/**
 * @brief 发送替身：把请求字节追加到 g_req 并回报满额。
 *
 * @param[in]  data 待发送的请求字节
 * @param[in]  len  字节数
 * @return 恒为 len，表示底层把请求全部吃下
 * @note 模拟 AT 层发送成功；超出 g_req 容量的部分被丢弃，只影响后续断言。
 */
static uint16_t SendStub(const uint8_t *data, uint16_t len)
{
    if ((uint32_t)g_req_len + len <= sizeof(g_req))
    {
        memcpy(&g_req[g_req_len], data, len);
        g_req_len = (uint16_t)(g_req_len + len);
    }
    return len;
}

/**
 * @brief 正文替身：把响应正文片段累积进 g_body。
 *
 * @param[in]  data 正文片段起点
 * @param[in]  len  片段字节数
 * @return 0 继续接收；1 主动中止（解析器转 HTTP_RES_ERR_SINK）
 * @note g_body_fail_after 决定从第几字节起返回 1，用于构造 sink 失败场景。
 */
static uint8_t BodySink(const uint8_t *data, uint16_t len)
{
    if (g_body_len >= g_body_fail_after)
    {
        return 1U;
    }
    if ((uint32_t)g_body_len + len <= sizeof(g_body))
    {
        memcpy(&g_body[g_body_len], data, len);
        g_body_len += len;
    }
    return 0U;
}

/**
 * @brief 打印用例标题，复位计数与解析器。
 *
 * @param[in]  name 用例名，打印在 "case NN" 之后
 * @note 顺带清零 g_req/g_body、恢复 g_body_fail_after 并调用 Http_Reset()。
 */
static void Begin(const char *name)
{
    g_case++;
    g_req_len = 0;
    g_body_len = 0;
    g_body_fail_after = 0xFFFFFFFFU;
    memset(g_req, 0, sizeof(g_req));
    memset(g_body, 0, sizeof(g_body));
    Http_Reset();
    printf("case %02d  %-50s", g_case, name);
}

/**
 * @brief 断言：失败时打印 [FAIL] 并累加 g_fail。
 *
 * @param[in]  cond 断言条件，非 0 视为通过
 * @param[in]  what 断言说明，失败时原样打印
 * @note 不中断用例，只累计失败数；是唯一会写 g_pass 的地方。
 */
static void Check(int cond, const char *what)
{
    if (!cond)
    {
        printf("  [FAIL] %s\n", what);
        g_fail++;
    }
    else
        {
        g_pass++;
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
 * @brief 把整段报文一次性喂给 Http_Feed。
 *
 * @param[in]  s 以 '\0' 结尾的响应文本，长度须小于 65536
 * @note 只用于一次到位的喂入；逐字节场景直接循环调 Http_Feed。
 */
static void FeedAll(const char *s)
{
    Http_Feed((const uint8_t *)s, (uint16_t)strlen(s));
}

/**
 * @brief 主机自测入口：跑完 16 个用例并汇总结果。
 *
 * @return 0 全部通过；1 存在失败
 * @note 进程内跑完即退出，不依赖 MCU 与外设；失败明细已在 Check 里逐条打印。
 */
int main(void)
{
    char     host[HTTP_HOST_MAX];
    char     path[HTTP_PATH_MAX];
    uint16_t port = 0;
    Http_Stats_t st;

    Http_Init(SendStub, BodySink);

    /* 1. 定长正文，分片喂入 */
    Begin("200 + Content-Length, split feed");
    Check(Http_StartGet("files.example.com", 80, "/fw/app.bin", 0) == 1, "start");
    FeedAll("HTTP/1.1 200 OK\r\nContent-Length: 11\r\nContent-Type: application/octet\r\n\r\n");
    FeedAll("hello ");
    FeedAll("world");
    Check(Http_Result() == HTTP_RES_OK, "result OK");
    Check(Http_Code() == 200, "code 200");
    Check(g_body_len == 11 && memcmp(g_body, "hello world", 11) == 0, "body");
    Check(Http_BodyBytes() == 11, "body bytes");
    End();

    /* 2. 逐字节喂入（最恶劣的切分） */
    Begin("200 byte-by-byte");
    Check(Http_StartGet("h", 80, "/x", 0) == 1, "start");
    {
        const char *r = "HTTP/1.1 200 OK\r\nContent-Length: 3\r\n\r\nabc";
        uint16_t n = (uint16_t)strlen(r);
        uint16_t i;

        for (i = 0; i < n; i++)
        {
            Http_Feed((const uint8_t *)&r[i], 1);
        }
    }
    Check(Http_Result() == HTTP_RES_OK, "result OK");
    Check(g_body_len == 3 && memcmp(g_body, "abc", 3) == 0, "body");
    End();

    /* 3. chunked：两块 + trailer */
    Begin("chunked with trailer");
    Check(Http_StartGet("h", 80, "/x", 0) == 1, "start");
    FeedAll("HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n");
    FeedAll("5\r\nhello\r\n");
    FeedAll("6;name=v\r\n world\r\n");
    FeedAll("0\r\nX-Trailer: 1\r\n\r\n");
    Check(Http_Result() == HTTP_RES_OK, "result OK");
    Check(g_body_len == 11 && memcmp(g_body, "hello world", 11) == 0, "body");
    Http_GetStats(&st);
    Check(st.chunks == 2, "chunks==2");
    End();

    /* 4. 206 + Content-Range */
    Begin("206 + Content-Range");
    Check(Http_StartGet("h", 80, "/x", "Range: bytes=100-\r\n") == 1, "start");
    FeedAll("HTTP/1.1 206 Partial Content\r\nContent-Range: bytes 100-104/1000\r\n\r\n01234");
    Check(Http_Result() == HTTP_RES_OK, "result OK");
    Check(Http_Code() == 206, "code 206");
    Check(g_body_len == 5 && memcmp(g_body, "01234", 5) == 0, "body");
    Check(strstr(g_req, "Range: bytes=100-") != 0, "extra header sent");
    End();

    /* 5. 302 */
    Begin("302 with Location");
    Check(Http_StartGet("h", 80, "/x", 0) == 1, "start");
    FeedAll("HTTP/1.1 302 Found\r\nLocation: http://cdn.example.com/fw/app.bin\r\nContent-Length: 0\r\n\r\n");
    Check(Http_Result() == HTTP_RES_REDIRECT, "result REDIRECT");
    Check(strcmp(Http_Location(), "http://cdn.example.com/fw/app.bin") == 0, "location");
    End();

    /* 6. 404 带正文 */
    Begin("404 with body");
    Check(Http_StartGet("h", 80, "/x", 0) == 1, "start");
    FeedAll("HTTP/1.1 404 Not Found\r\nContent-Length: 4\r\n\r\nnope");
    Check(Http_Result() == HTTP_RES_HTTP_ERROR, "result HTTP_ERROR");
    Check(Http_Code() == 404, "code 404");
    Check(g_body_len == 4 && memcmp(g_body, "nope", 4) == 0, "body");
    End();

    /* 7. 1xx 中间响应后跟真正的 200 */
    Begin("100 Continue then 200");
    Check(Http_StartGet("h", 80, "/x", 0) == 1, "start");
    FeedAll("HTTP/1.1 100 Continue\r\n\r\nHTTP/1.1 200 OK\r\nContent-Length: 2\r\n\r\nok");
    Check(Http_Result() == HTTP_RES_OK, "result OK");
    Check(Http_Code() == 200, "code 200");
    Check(g_body_len == 2 && memcmp(g_body, "ok", 2) == 0, "body");
    End();

    /* 8. 头行超长 -> ERR_LINE */
    Begin("oversized header line");
    Check(Http_StartGet("h", 80, "/x", 0) == 1, "start");
    FeedAll("HTTP/1.1 200 OK\r\nX-Long: ");
    {
        char junk[300];
        memset(junk, 'a', sizeof(junk));
        junk[sizeof(junk) - 1] = '\0';
        FeedAll(junk);
        FeedAll("\r\n\r\n");
    }
    Check(Http_Result() == HTTP_RES_ERR_LINE, "ERR_LINE");
    End();

    /* 9. 坏状态行 */
    Begin("bad status line");
    Check(Http_StartGet("h", 80, "/x", 0) == 1, "start");
    FeedAll("HTTP/1.1 abc\r\n\r\n");
    Check(Http_Result() == HTTP_RES_ERR_STATUS, "ERR_STATUS");
    End();

    /* 10. 坏 chunk 长度 */
    Begin("bad chunk size");
    Check(Http_StartGet("h", 80, "/x", 0) == 1, "start");
    FeedAll("HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\nzz\r\n");
    Check(Http_Result() == HTTP_RES_ERR_CHUNK, "ERR_CHUNK");
    End();

    /* 11. sink 失败 -> ERR_SINK */
    Begin("sink failure aborts");
    Check(Http_StartGet("h", 80, "/x", 0) == 1, "start");
    g_body_fail_after = 4;
    FeedAll("HTTP/1.1 200 OK\r\nContent-Length: 10\r\n\r\n0123");
    FeedAll("456789");
    Check(Http_Result() == HTTP_RES_ERR_SINK, "ERR_SINK");
    Check(Http_BodyBytes() == 4, "stopped at 4 bytes");
    End();

    /* 12. 无长度头，靠断开结束 */
    Begin("no length header, EOF ends body");
    Check(Http_StartGet("h", 80, "/x", 0) == 1, "start");
    FeedAll("HTTP/1.1 200 OK\r\nServer: x\r\n\r\nabcdef");
    Check(Http_State() == HTTP_ST_BODY, "in body");
    Http_EndOfStream();
    Check(Http_Result() == HTTP_RES_OK, "result OK");
    Check(g_body_len == 6, "body len");
    End();

    /* 13. 定长未收完就断开 -> ERR_ABORTED */
    Begin("premature close -> ERR_ABORTED");
    Check(Http_StartGet("h", 80, "/x", 0) == 1, "start");
    FeedAll("HTTP/1.1 200 OK\r\nContent-Length: 10\r\n\r\nabc");
    Http_EndOfStream();
    Check(Http_Result() == HTTP_RES_ERR_ABORTED, "ERR_ABORTED");
    End();

    /* 14. 请求报文内容 */
    Begin("request line and headers");
    Check(Http_StartGet("files.example.com", 8080, "/fw/v2.bin?x=1", 0) == 1, "start");
    Check(strncmp(g_req, "GET /fw/v2.bin?x=1 HTTP/1.1\r\n", 28) == 0, "request line");
    Check(strstr(g_req, "Host: files.example.com:8080\r\n") != 0, "host with port");
    Check(strstr(g_req, "Connection: close\r\n") != 0, "connection close");
    {
        size_t n = strlen(g_req);
        Check(n >= 4 && strcmp(&g_req[n - 4], "\r\n\r\n") == 0, "ends with blank line");
    }
    End();

    /* 15. URL 解析 */
    Begin("ParseUrl variants");
    Check(Http_ParseUrl("http://a.b/c/d?e=1", host, sizeof(host), &port, path, sizeof(path)) == 1, "parse 1");
    Check(strcmp(host, "a.b") == 0 && port == 80 && strcmp(path, "/c/d?e=1") == 0, "values 1");
    Check(Http_ParseUrl("a.b:8080", host, sizeof(host), &port, path, sizeof(path)) == 1, "parse 2");
    Check(strcmp(host, "a.b") == 0 && port == 8080 && strcmp(path, "/") == 0, "values 2");
    Check(Http_ParseUrl("https://a.b/c", host, sizeof(host), &port, path, sizeof(path)) == 0, "reject https");
    Check(Http_ParseUrl("a.b?x=1", host, sizeof(host), &port, path, sizeof(path)) == 0, "reject no-slash path");
    End();

    /* 16. 正文里的 "HTTP/1.1 200 OK" 不能触发二次解析 */
    Begin("body containing status-line text");
    Check(Http_StartGet("h", 80, "/x", 0) == 1, "start");
    FeedAll("HTTP/1.1 200 OK\r\nContent-Length: 15\r\n\r\nHTTP/1.1 200 OK");
    Check(Http_Result() == HTTP_RES_OK, "result OK");
    Check(g_body_len == 15 && memcmp(g_body, "HTTP/1.1 200 OK", 15) == 0, "body exact");
    Check(Http_Code() == 200, "code stays 200");
    End();

    printf("\n%s  (%d cases, %d failures)\n",
           g_fail == 0 ? "ALL PASS" : "FAILED", g_case, g_fail);
    return g_fail == 0 ? 0 : 1;
}

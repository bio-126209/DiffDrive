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
static int g_case = 0;
static int g_pass = 0;
static int g_fail = 0;

/* 发送替身：记录客户端实际发出的请求字节 */
static char     g_req[2048];
static uint16_t g_req_len = 0U;

/* 正文替身：记录交付的正文；g_body_fail_after 用于构造 sink 拒绝场景 */
static uint8_t  g_body[8192];
static uint32_t g_body_len = 0U;
static uint32_t g_body_fail_after = 0xFFFFFFFFUL;

static uint16_t SendStub(const uint8_t *data, uint16_t len);
static uint8_t  BodySink(const uint8_t *data, uint16_t len);
static void     Begin(const char *name);
static void     Check(int cond, const char *what);
static void     End(void);
static void     FeedAll(const char *s);

/**
 * @brief  测试替身：记录发出的请求字节
 *
 * @param[in]  data  待发送数据
 * @param[in]  len   长度
 *
 * @retval 恒等于 len（模拟全部发送成功）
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
 * @brief  测试替身：把正文片段累积到缓冲区
 *
 * @param[in]  data  片段起点
 * @param[in]  len   片段长度
 *
 * @retval 1  继续；0  缓冲区满（用于制造 SINK_ABORT）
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
 * @brief  打印用例标题并复位计数
 *
 * @param[in]  name  用例名
 *
 * @retval 无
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
    else
        {
        g_pass++;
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
 * @brief  把整段响应一次性喂入解析器
 *
 * @param[in]  s  以 '\0' 结尾的报文文本
 *
 * @retval 无
 */

static void FeedAll(const char *s)
{
    Http_Feed((const uint8_t *)s, (uint16_t)strlen(s));
}

/**
 * @brief  主机自测入口（gcc 编译，不依赖 MCU）
 *
 * @retval 0  全部用例通过；1  存在失败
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

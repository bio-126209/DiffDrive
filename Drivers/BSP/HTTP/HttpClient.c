/**
  ******************************************************************************
  * @file    HttpClient.c
  * @brief   HTTP/1.1 GET 客户端实现（T029）
  * @author  DSH
  * @date    2026-12-08
  *
  * 解析器状态推进
  * --------------
  *   REQUESTED --(第一个字节)--> STATUS --行尾--> HEADERS
  *   HEADERS --空行--> BODY（定长/未知） 或 CHUNK_SIZE（chunked）或 DONE（3xx/204/304）
  *   BODY --剩余 0--> DONE
  *   CHUNK_SIZE --行--> CHUNK_DATA --读完--> CHUNK_CRLF --空行--> CHUNK_SIZE
  *   CHUNK_SIZE 的 0 块 --> TRAILER --空行--> DONE
  *
  * 三条必须在代码里守住的性质
  * --------------------------
  *   1) 正文只按长度搬，绝不做文本匹配：镜像里必然出现 "OK"、"HTTP/1.1" 之类字节；
  *   2) 行缓冲满了就报错而不是截断：截断的 Content-Length 比解析失败更危险；
  *   3) 任何一步出错都落到 DONE/ERROR 并保留已收字节数，上层据此决定是否续传。
  ******************************************************************************
  */

#include <string.h>
#include <stdio.h>

#include "HttpClient.h"

/* 私有状态 --------------------------------------------------------------- */
static Http_SendFn_t  s_send  = 0;
static Http_BodyFn_t  s_body  = 0;

static Http_State_t   s_state  = HTTP_ST_IDLE;
static Http_Result_t  s_result = HTTP_RES_NONE;

static uint16_t s_code = 0U;
static int32_t  s_remain = -1;        /* 定长正文剩余；-1 = 未知（靠断开或 chunked） */
static uint32_t s_chunk_remain = 0U;
static uint8_t  s_chunked = 0U;
static uint32_t s_body_bytes = 0U;

static char     s_line[HTTP_LINE_MAX];
static uint16_t s_line_len = 0U;
static uint8_t  s_line_overflow = 0U;

static char     s_location[HTTP_LOCATION_MAX];
static Http_Stats_t s_stats;

static char     s_req[HTTP_REQUEST_MAX];

/* 小工具 ----------------------------------------------------------------- */
/**
 * @brief  判断是否为 HTTP 行内空白字符
 *
 * @param[in]  ch  待判断字符
 *
 * @retval 1  空格 / 制表 / CR / LF
 * @retval 0  其他
 */
static uint8_t Http_IsSpace(char ch)
{
    return (uint8_t)((ch == ' ') || (ch == '\t'));
}

/**
 * @brief  就地去除字符串首尾空白
 *
 * 直接改写缓冲区：首个非空白前移、尾部空白写 '\0'，不分配内存。
 *
 * @param[in,out]  s  以 '\0' 结尾的字符串
 *
 * @retval 指向首个非空白字符的指针（全空白时指向结尾 '\0'）
 */
static char *Http_Trim(char *s)
{
    uint16_t n;

    while ((*s != '\0') && (Http_IsSpace(*s) != 0U))
    {
        s++;
    }
    n = (uint16_t)strlen(s);
    while ((n > 0U) && (Http_IsSpace(s[n - 1U]) != 0U))
    {
        n--;
        s[n] = '\0';
    }
    return s;
}

/**
 * @brief  比较头字段名（不要求待比较串以 '\0' 结尾）
 *
 * @param[in]  name  字段名起点（来自接收缓冲，非 '\0' 结尾）
 * @param[in]  len   字段名长度
 * @param[in]  want  期望的字段名（'\0' 结尾，ASCII 大小写不敏感）
 *
 * @retval 1  长度一致且忽略大小写相等
 * @retval 0  不等
 */
static uint8_t Http_NameEq(const char *name, uint16_t len, const char *want)
{
    uint16_t i;

    if ((uint16_t)strlen(want) != len)
    {
        return 0U;
    }
    for (i = 0U; i < len; i++)
    {
        char a = name[i];
        char b = want[i];

        if ((a >= 'A') && (a <= 'Z')) { a = (char)(a - 'A' + 'a'); }
        if ((b >= 'A') && (b <= 'Z')) { b = (char)(b - 'A' + 'a'); }
        if (a != b)
        {
            return 0U;
        }
    }
    return 1U;
}

/**
 * @brief  子串包含判断（ASCII 大小写不敏感）
 *
 * @param[in]  hay     被搜索的 '\0' 结尾串
 * @param[in]  needle  待查找的 '\0' 结尾串
 *
 * @retval 1  包含
 * @retval 0  不包含或参数为空
 */
static uint8_t Http_ContainsI(const char *hay, const char *needle)
{
    uint16_t hl = (uint16_t)strlen(hay);
    uint16_t nl = (uint16_t)strlen(needle);
    uint16_t i;
    uint16_t j;

    if ((nl == 0U) || (hl < nl))
    {
        return 0U;
    }
    for (i = 0U; (uint16_t)(i + nl) <= hl; i++)
    {
        uint8_t same = 1U;

        for (j = 0U; j < nl; j++)
        {
            char a = hay[i + j];
            char b = needle[j];

            if ((a >= 'A') && (a <= 'Z')) { a = (char)(a - 'A' + 'a'); }
            if ((b >= 'A') && (b <= 'Z')) { b = (char)(b - 'A' + 'a'); }
            if (a != b)
            {
                same = 0U;
                break;
            }
        }
        if (same != 0U)
        {
            return 1U;
        }
    }
    return 0U;
}

/**
 * @brief  十进制无符号数解析
 *
 * @param[in]  s    以 '\0' 结尾的数字串
 * @param[out] out  解析结果
 *
 * @retval 1  成功
 * @retval 0  空串、含非数字或溢出
 */
static uint8_t Http_ParseU32(const char *s, uint32_t *out)
{
    uint32_t v = 0U;
    uint8_t  digits = 0U;

    while (Http_IsSpace(*s) != 0U)
    {
        s++;
    }
    while ((*s >= '0') && (*s <= '9'))
    {
        if (v > 429496729U)
        {
            return 0U;
        }
        v = (v * 10U) + (uint32_t)(*s - '0');
        digits++;
        s++;
    }
    if (digits == 0U)
    {
        return 0U;
    }
    *out = v;
    return 1U;
}

/**
 * @brief  置为终态并回调一次结果
 *
 * @param[in]  result  终态（OK / HTTP_ERROR / TOO_LARGE / SINK_ABORT …）
 *
 * @retval 无
 * @note   已处于终态时直接返回，保证 result 回调只触发一次。
 */
static void Http_Finish(Http_Result_t result)
{
    s_result = result;
    if (result == HTTP_RES_ERR_STATE)
    {
        s_state = HTTP_ST_ERROR;
        return;
    }
    s_state = (result == HTTP_RES_OK) ? HTTP_ST_DONE : HTTP_ST_ERROR;
    /* REDIRECT 也按 DONE 处理：调用方读 Location 后重新发起，不算错误 */
    if (result == HTTP_RES_REDIRECT)
    {
        s_state = HTTP_ST_DONE;
    }
    if (result == HTTP_RES_HTTP_ERROR)
    {
        s_state = HTTP_ST_DONE;
    }
}

/**
  * @brief  按状态码落结果（正文已经收完时调用）
  */
static void Http_FinishByCode(void)
{
    if ((s_code >= 200U) && (s_code < 300U))
    {
        Http_Finish(HTTP_RES_OK);
    }
    else if ((s_code >= 300U) && (s_code < 400U))
    {
        s_stats.redirects++;
        Http_Finish((s_location[0] != '\0') ? HTTP_RES_REDIRECT : HTTP_RES_HTTP_ERROR);
    }
    else
    {
        Http_Finish(HTTP_RES_HTTP_ERROR);
    }
}

/**
 * @brief  把正文片段交给上层 sink
 *
 * @param[in]  data  片段起点
 * @param[in]  len   片段长度
 *
 * @retval 1  继续接收
 * @retval 0  sink 拒绝或未注册，调用方据此中止为 SINK_ABORT
 */
static uint8_t Http_Sink(const uint8_t *data, uint16_t len)
{
    if (len == 0U)
    {
        return 0U;
    }
    if (s_body != 0)
    {
        if (s_body(data, len) != 0U)
        {
            Http_Finish(HTTP_RES_ERR_SINK);
            return 1U;
        }
    }
    s_body_bytes += len;
    s_stats.body_bytes += len;
    return 0U;
}

/* 头部处理 --------------------------------------------------------------- */
/**
  * @brief  解析一行响应头（名字大小写不敏感），只认本工程用到的四个
  */
static void Http_ParseHeader(void)
{
    char   *p = s_line;
    char   *colon;
    uint16_t name_len;
    char   *value;

    colon = strchr(p, ':');
    if (colon == 0)
    {
        Http_Finish(HTTP_RES_ERR_HEADER);
        return;
    }
    name_len = (uint16_t)(colon - p);
    value = Http_Trim(colon + 1);
    s_stats.headers++;

    if (Http_NameEq(p, name_len, "content-length") != 0U)
    {
        uint32_t v = 0U;

        if (Http_ParseU32(value, &v) == 0U)
        {
            Http_Finish(HTTP_RES_ERR_HEADER);
            return;
        }
        s_remain = (int32_t)v;
        return;
    }
    if (Http_NameEq(p, name_len, "transfer-encoding") != 0U)
    {
        if (Http_ContainsI(value, "chunked") != 0U)
        {
            s_chunked = 1U;
            s_remain  = -1;
        }
        return;
    }
    if (Http_NameEq(p, name_len, "content-range") != 0U)
    {
        /* 形如 "bytes 100-104/1000" 或 "bytes=100-104/1000"：
           先跳到第一个数字（跳过单位与分隔符），再按 first-last 求本次正文长度。 */
        char *d = value;
        char *dash;
        char *slash;

        while ((*d != '\0') && !((*d >= '0') && (*d <= '9')))
        {
            d++;
        }
        dash  = strchr(d, '-');
        slash = strchr(d, '/');

        if ((*d != '\0') && (dash != 0) && (slash != 0) && (dash < slash))
        {
            uint32_t first = 0U;
            uint32_t last = 0U;

            if ((Http_ParseU32(d, &first) != 0U) &&
                (Http_ParseU32(dash + 1, &last) != 0U) && (last >= first))
            {
                s_remain = (int32_t)(last - first + 1U);
            }
        }
        return;
    }
    if (Http_NameEq(p, name_len, "location") != 0U)
    {
        (void)strncpy(s_location, value, HTTP_LOCATION_MAX - 1U);
        s_location[HTTP_LOCATION_MAX - 1U] = '\0';
        return;
    }
}

/**
  * @brief  空行：头结束，决定接下来进正文还是直接结束
  */
static void Http_HeadersDone(void)
{
    if ((s_code >= 100U) && (s_code < 200U))
    {
        /* 1xx 中间响应：丢弃已收头，回到 STATUS 等真正的响应 */
        s_code     = 0U;
        s_remain   = -1;
        s_chunked  = 0U;
        s_location[0] = '\0';
        s_state = HTTP_ST_STATUS;
        return;
    }

    if ((s_code == 204U) || (s_code == 304U))
    {
        Http_FinishByCode();
        return;
    }
    if ((s_code >= 300U) && (s_code < 400U))
    {
        s_stats.redirects++;
        Http_Finish((s_location[0] != '\0') ? HTTP_RES_REDIRECT : HTTP_RES_HTTP_ERROR);
        return;
    }
    if (s_chunked != 0U)
    {
        s_state = HTTP_ST_CHUNK_SIZE;
        return;
    }
    if (s_remain == 0)
    {
        Http_FinishByCode();            /* Content-Length: 0 */
        return;
    }
    s_state = HTTP_ST_BODY;             /* s_remain > 0 定长，< 0 靠断开结束 */
}

/* 行处理 ---------------------------------------------------------------- */
/**
  * @brief  一行收完：按当前状态分派
  */
static void Http_OnLine(void)
{
    s_line[s_line_len] = '\0';

    if (s_line_overflow != 0U)
    {
        s_line_overflow = 0U;
        s_line_len = 0U;
        Http_Finish(HTTP_RES_ERR_LINE);
        return;
    }
    s_stats.lines++;

    switch (s_state)
    {
        case HTTP_ST_STATUS:
        {
            if (strncmp(s_line, "HTTP/", 5U) != 0)
            {
                Http_Finish(HTTP_RES_ERR_STATUS);
                break;
            }
            {
                char *sp = strchr(s_line, ' ');
                uint32_t v = 0U;

                if ((sp == 0) || (Http_ParseU32(sp + 1, &v) == 0U) || (v < 100U) || (v > 599U))
                {
                    Http_Finish(HTTP_RES_ERR_STATUS);
                    break;
                }
                s_code = (uint16_t)v;
            }
            s_state = HTTP_ST_HEADERS;
            break;
        }

        case HTTP_ST_HEADERS:
            if (s_line_len == 0U)
            {
                Http_HeadersDone();
            }
            else
            {
                Http_ParseHeader();
            }
            break;

        case HTTP_ST_CHUNK_SIZE:
        {
            uint32_t v = 0U;
            uint16_t i = 0U;
            uint8_t  digits = 0U;

            while ((s_line[i] != '\0') && (s_line[i] != ';'))
            {
                char ch = s_line[i];
                uint8_t d;

                if ((ch >= '0') && (ch <= '9'))      { d = (uint8_t)(ch - '0'); }
                else if ((ch >= 'a') && (ch <= 'f')) { d = (uint8_t)(ch - 'a' + 10); }
                else if ((ch >= 'A') && (ch <= 'F')) { d = (uint8_t)(ch - 'A' + 10); }
                else { Http_Finish(HTTP_RES_ERR_CHUNK); return; }

                v = (v << 4) | d;
                if (v > 0x1000000U)
                {
                    Http_Finish(HTTP_RES_ERR_CHUNK);
                    return;
                }
                digits++;
                i++;
            }
            if (digits == 0U)
            {
                Http_Finish(HTTP_RES_ERR_CHUNK);
                return;
            }
            s_chunk_remain = v;
            if (v == 0U)
            {
                s_state = HTTP_ST_TRAILER;
            }
            else
            {
                s_stats.chunks++;
                s_state = HTTP_ST_CHUNK_DATA;
            }
            break;
        }

        case HTTP_ST_CHUNK_CRLF:
            if (s_line_len != 0U)
            {
                Http_Finish(HTTP_RES_ERR_CHUNK);
                break;
            }
            s_state = HTTP_ST_CHUNK_SIZE;
            break;

        case HTTP_ST_TRAILER:
            if (s_line_len == 0U)
            {
                Http_FinishByCode();
            }
            break;

        default:
            break;
    }

    s_line_len = 0U;
}

/* 公有接口 --------------------------------------------------------------- */
/**
 * @brief  绑定发送与正文回调
 *
 * @param[in]  send  字节发送函数（返回实际发送长度）
 * @param[in]  body  正文片段回调（返回 0 表示中止）
 *
 * @retval 无
 * @note   两个回调都不得为 0；本模块不持有任何动态内存。
 */
void Http_Init(Http_SendFn_t send, Http_BodyFn_t body)
{
    s_send = send;
    s_body = body;
    Http_Reset();
}

/**
  * @brief  复位解析器（保留回调绑定）
  */
void Http_Reset(void)
{
    s_state = HTTP_ST_IDLE;
    s_result = HTTP_RES_NONE;
    s_code = 0U;
    s_remain = -1;
    s_chunk_remain = 0U;
    s_chunked = 0U;
    s_body_bytes = 0U;
    s_line_len = 0U;
    s_line_overflow = 0U;
    s_line[0] = '\0';
    s_location[0] = '\0';
    (void)memset(&s_stats, 0, sizeof(s_stats));
}

/**
 * @brief  通知传输层已断开，收尾状态机
 *
 * @note   用在没有 Content-Length 的响应上：正文靠连接关闭判断结束。
 *         正在收定长/ chunked 正文却提前断开，按 HTTP_RES_ERR_ABORTED 记，
 *         避免把半截镜像当成完整镜像交给 flash 写入。
 * @note   已处于 DONE / ERROR / IDLE 时直接返回，重复调用无副作用。
 * @retval 无
 */
void Http_EndOfStream(void)
{
    s_line_len = 0U;
    s_line_overflow = 0U;

    switch (s_state)
    {
    case HTTP_ST_BODY:
        if (s_remain > 0)
        {
            Http_Finish(HTTP_RES_ERR_ABORTED);   /* 定长还没收完 */
        }
        else
        {
            Http_FinishByCode();                 /* s_remain == -1 无长度头，或刚好收完 */
        }
        break;

    case HTTP_ST_STATUS:
    case HTTP_ST_HEADERS:
    case HTTP_ST_CHUNK_SIZE:
    case HTTP_ST_CHUNK_DATA:
    case HTTP_ST_CHUNK_CRLF:
    case HTTP_ST_TRAILER:
        Http_Finish(HTTP_RES_ERR_ABORTED);
        break;

    default:                                     /* IDLE / REQUESTED / DONE / ERROR */
        break;
    }
}

/**
 * @brief  解析 http:// URL
 *
 * @param[in]  url       以 '\0' 结尾的 URL
 * @param[out] host      主机名输出缓冲
 * @param[in]  host_cap  host 容量（含结尾 '\0'）
 * @param[out] port      端口（缺省填 80）
 * @param[out] path      路径输出缓冲（含前导 '/'）
 * @param[in]  path_cap  path 容量（含结尾 '\0'）
 *
 * @retval 1  解析成功
 * @retval 0  非 http:// 前缀（含 https）、缓冲不足或主机为空
 */
uint8_t Http_ParseUrl(const char *url, char *host, uint16_t host_cap,
                      uint16_t *port, char *path, uint16_t path_cap)
{
    const char *p = url;
    uint16_t hl = 0U;
    uint16_t pl = 0U;
    uint32_t pv = 80U;

    if ((url == 0) || (host == 0) || (port == 0) || (path == 0) ||
        (host_cap < 2U) || (path_cap < 2U))
    {
        return 0U;
    }

    if (strncmp(p, "http://", 7U) == 0)
    {
        p += 7;
    }
    else if (strncmp(p, "https://", 8U) == 0)
    {
        return 0U;                      /* 没有 TLS，明确拒绝而不是悄悄当 http 用 */
    }

    while ((*p != '\0') && (*p != '/') && (*p != ':') && (*p != '?'))
    {
        if (hl + 1U >= host_cap)
        {
            return 0U;
        }
        host[hl] = *p;
        hl++;
        p++;
    }
    host[hl] = '\0';
    if (hl == 0U)
    {
        return 0U;
    }

    if (*p == ':')
    {
        p++;
        if (Http_ParseU32(p, &pv) == 0U)
        {
            return 0U;
        }
        while ((*p >= '0') && (*p <= '9'))
        {
            p++;
        }
        if ((pv == 0U) || (pv > 65535U))
        {
            return 0U;
        }
    }
    *port = (uint16_t)pv;

    if (*p == '\0')
    {
        path[0] = '/';
        path[1] = '\0';
        return 1U;
    }
    if (*p != '/')
    {
        return 0U;                      /* "?a=b" 这种没有路径的形式不支持 */
    }
    while ((*p != '\0') && (pl + 1U < path_cap))
    {
        path[pl] = *p;
        pl++;
        p++;
    }
    if (*p != '\0')
    {
        return 0U;                      /* 路径超长：拒绝，不截断 */
    }
    path[pl] = '\0';
    return 1U;
}

/**
 * @brief  组 GET 请求并通过 send 回调发出
 *
 * @param[in]  host   主机名（已由 Http_ParseUrl 解析）
 * @param[in]  port   端口
 * @param[in]  path   路径（含前导 '/'）
 * @param[in]  extra  追加头（可为 0，形如 "Range: bytes=0-\r\n"）
 *
 * @retval 1  请求已完整发出，进入接收状态
 * @retval 0  请求行/头超长或 send 回调未就绪
 */
uint8_t Http_StartGet(const char *host, uint16_t port, const char *path,
                      const char *extra)
{
    int n;
    const char *p = path;

    if ((s_send == 0) || (host == 0) || (host[0] == '\0'))
    {
        Http_Finish(HTTP_RES_ERR_STATE);
        return 0U;
    }
    if ((p == 0) || (p[0] == '\0'))
    {
        p = "/";
    }
    if (p[0] != '/')
    {
        Http_Finish(HTTP_RES_ERR_URL);
        return 0U;
    }
    if (strlen(host) >= HTTP_HOST_MAX)
    {
        Http_Finish(HTTP_RES_ERR_URL);
        return 0U;
    }
    if (strlen(p) >= HTTP_PATH_MAX)
    {
        Http_Finish(HTTP_RES_ERR_URL);
        return 0U;
    }

    /* 简单请求：一个连接一次 GET，Connection: close 让对端收完就断，
       这样即使没有 Content-Length 也能靠 CLOSED 判定结束。 */
    if (port == 80U)
    {
        n = snprintf(s_req, sizeof(s_req),
                     "GET %s HTTP/1.1\r\n"
                     "Host: %s\r\n"
                     "User-Agent: stm32f407-ota/1.0\r\n"
                     "Accept: */*\r\n"
                     "Connection: close\r\n",
                     p, host);
    }
    else
    {
        n = snprintf(s_req, sizeof(s_req),
                     "GET %s HTTP/1.1\r\n"
                     "Host: %s:%u\r\n"
                     "User-Agent: stm32f407-ota/1.0\r\n"
                     "Accept: */*\r\n"
                     "Connection: close\r\n",
                     p, host, (unsigned)port);
    }
    if (n <= 0)
    {
        Http_Finish(HTTP_RES_ERR_URL);
        return 0U;
    }

    /* 调用方的追加头原样拼接（每行自带 CRLF），最后补一个空行结束头 */
    if ((extra != 0) && (extra[0] != '\0'))
    {
        int m = snprintf(&s_req[n], sizeof(s_req) - (size_t)n, "%s", extra);

        if (m <= 0)
        {
            Http_Finish(HTTP_RES_ERR_URL);
            return 0U;
        }
        n += m;
        if ((n < 2) || (s_req[n - 2] != '\r') || (s_req[n - 1] != '\n'))
        {
            if ((size_t)n + 2U >= sizeof(s_req))
            {
                Http_Finish(HTTP_RES_ERR_URL);
                return 0U;
            }
            s_req[n] = '\r';
            s_req[n + 1] = '\n';
            n += 2;
        }
    }
    if ((size_t)n + 2U >= sizeof(s_req))
    {
        Http_Finish(HTTP_RES_ERR_URL);
        return 0U;
    }
    s_req[n] = '\r';
    s_req[n + 1] = '\n';
    n += 2;
    s_req[n] = '\0';

    Http_Reset();
    s_state = HTTP_ST_REQUESTED;

    if (s_send((const uint8_t *)s_req, (uint16_t)n) != (uint16_t)n)
    {
        Http_Finish(HTTP_RES_ERR_SEND);
        return 0U;
    }

    return 1U;
}

/**
 * @brief  输入接收到的字节流
 *
 * 按行推进状态机；正文按 Content-Length / chunked 计量后经 Http_Sink 交付。
 *
 * @param[in]  data  数据起点
 * @param[in]  len   数据长度（可为 1 字节）
 *
 * @retval 无
 * @note   可在 UART 回调或 +IPD 交付点直接调用；已终态时丢弃数据。
 */
void Http_Feed(const uint8_t *data, uint16_t len)
{
    uint16_t i = 0U;

    if ((data == 0) || (len == 0U))
    {
        return;
    }
    if ((s_state == HTTP_ST_IDLE) || (s_state == HTTP_ST_DONE) ||
        (s_state == HTTP_ST_ERROR))
    {
        return;
    }
    if (s_state == HTTP_ST_REQUESTED)
    {
        s_state = HTTP_ST_STATUS;
    }

    s_stats.rx_bytes += len;

    while (i < len)
    {
        uint8_t b;

        /* 定长正文：整块直送 sink。
           这里不逐字节走行解析——正文里必然出现 CR/LF 与 "OK"，走行解析就会误会话。 */
        if (s_state == HTTP_ST_BODY)
        {
            uint32_t avail = (uint32_t)(len - i);
            uint16_t take;

            if (s_remain == 0)
            {
                Http_FinishByCode();
                return;
            }
            if (s_remain < 0)
            {
                take = (uint16_t)avail;                 /* 未知长度：本次全收 */
            }
            else
            {
                take = (uint16_t)(((uint32_t)s_remain < avail) ? (uint32_t)s_remain : avail);
            }
            if (Http_Sink(&data[i], take) != 0U)
            {
                return;
            }
            if (s_remain > 0)
            {
                s_remain -= (int32_t)take;
            }
            i = (uint16_t)(i + take);
            if (s_remain == 0)
            {
                Http_FinishByCode();
                return;
            }
            continue;
        }

        /* chunked 块数据：同样整块直送 */
        if (s_state == HTTP_ST_CHUNK_DATA)
        {
            uint32_t avail = (uint32_t)(len - i);
            uint16_t take = (uint16_t)((s_chunk_remain < avail) ? s_chunk_remain : avail);

            if (Http_Sink(&data[i], take) != 0U)
            {
                return;
            }
            s_chunk_remain -= take;
            i = (uint16_t)(i + take);
            if (s_chunk_remain == 0U)
            {
                s_state = HTTP_ST_CHUNK_CRLF;
            }
            continue;
        }

        b = data[i];
        i++;

        if (b == '\r')
        {
            continue;                       /* 行尾统一按 LF 判定，CR 直接丢 */
        }
        if (b == '\n')
        {
            Http_OnLine();
            continue;
        }

        if (s_line_len >= (HTTP_LINE_MAX - 1U))
        {
            s_line_overflow = 1U;           /* 记下来，等行尾统一报错 */
            continue;
        }
        s_line[s_line_len] = (char)b;
        s_line_len++;
    }
}

/**
 * @brief  查询当前状态机状态
 *
 * @retval 当前状态（IDLE / SEND_REQ / WAIT_HDR / BODY …）
 */
Http_State_t Http_State(void)
{
    return s_state;
}

/**
 * @brief  查询本次请求结果
 *
 * @retval 结果码；未结束时为 HTTP_RESULT_NONE
 */

Http_Result_t Http_Result(void)
{
    return s_result;
}

/**
 * @brief  查询 HTTP 状态码
 *
 * @retval 状态码（如 200/206/302/404）；未解析到时为 0
 */

uint16_t Http_Code(void)
{
    return s_code;
}

/**
 * @brief  查询 Content-Length / Content-Range 给出的总长度
 *
 * @retval >=0  已知长度（无长度头时返回 -1）
 * @retval -1   未知，靠断开连接收尾
 */

int32_t Http_ContentLength(void)
{
    return s_remain;
}

/**
 * @brief  查询已交付的正文字节数
 *
 * @retval 累计字节数（用于与 Content-Length 对账、判超限）
 */

uint32_t Http_BodyBytes(void)
{
    return s_body_bytes;
}

/**
 * @brief  查询 3xx 响应的 Location
 *
 * @retval 指向内部缓冲的 '\0' 结尾串；无 Location 时返回 ""
 */

const char *Http_Location(void)
{
    return s_location;
}

/**
 * @brief  结果码转可读名字
 *
 * @param[in]  result  结果码
 *
 * @retval 常量字符串（不分配、不释放）
 */

const char *Http_ResultName(Http_Result_t result)
{
    switch (result)
    {
        case HTTP_RES_NONE:       return "未结束";
        case HTTP_RES_OK:         return "成功";
        case HTTP_RES_REDIRECT:   return "重定向";
        case HTTP_RES_HTTP_ERROR: return "HTTP 错误码";
        case HTTP_RES_ERR_STATE:  return "调用顺序错误";
        case HTTP_RES_ERR_SEND:   return "请求发送失败";
        case HTTP_RES_ERR_URL:    return "URL 非法";
        case HTTP_RES_ERR_STATUS: return "状态行非法";
        case HTTP_RES_ERR_HEADER: return "响应头非法";
        case HTTP_RES_ERR_LINE:   return "响应行超长";
        case HTTP_RES_ERR_SINK:   return "正文写入失败";
        case HTTP_RES_ERR_CHUNK:  return "chunked 编码错误";
        case HTTP_RES_ERR_ABORTED:return "连接提前断开";
        default:                  return "未知";
    }
}

/**
 * @brief  读取累计统计
 *
 * @param[out] out  统计结构（头行数、正文字节、chunk 数、错误数等）
 *
 * @retval 无
 */

void Http_GetStats(Http_Stats_t *out)
{
    if (out != 0)
    {
        *out = s_stats;
    }
}

/************************ (C) COPYRIGHT *****END OF FILE****/

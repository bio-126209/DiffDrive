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
/** 字节发送回调；Http_Init 绑定，0 = 未绑定（发请求直接失败） */
static Http_SendFn_t  s_send  = 0;
/** 正文片段回调；0 = 不交付，只累计字节数 */
static Http_BodyFn_t  s_body  = 0;

/** 解析器状态（Http_State_t 枚举），上电为 IDLE */
static Http_State_t   s_state  = HTTP_ST_IDLE;
/** 本次请求结果码；未收尾时为 HTTP_RES_NONE */
static Http_Result_t  s_result = HTTP_RES_NONE;

/** 已解析的 HTTP 状态码，范围 100..599；0 = 尚未解析到 */
static uint16_t s_code = 0U;
/** 定长正文剩余字节；-1 = 未知（靠断开连接或 chunked 收尾） */
static int32_t  s_remain = -1;
/** 当前 chunk 尚未消费的字节数，单位字节 */
static uint32_t s_chunk_remain = 0U;
/** 1 = 响应带 Transfer-Encoding: chunked；0 = 按定长或断开处理 */
static uint8_t  s_chunked = 0U;
/** 已交付正文累计字节数，用于与 Content-Length 对账 */
static uint32_t s_body_bytes = 0U;

/** 状态行与头行缓冲，'\0' 结尾，最大 HTTP_LINE_MAX 字节 */
static char     s_line[HTTP_LINE_MAX];
/** 行缓冲有效长度，单位字节，范围 0..HTTP_LINE_MAX-1 */
static uint16_t s_line_len = 0U;
/** 1 = 本行已超长，丢弃到行尾后统一报 ERR_LINE */
static uint8_t  s_line_overflow = 0U;

/** 3xx 响应的 Location 值，'\0' 结尾，超长截断 */
static char     s_location[HTTP_LOCATION_MAX];
/** 累计统计：收发字节、行数、chunk 数、重定向与正文长度 */
static Http_Stats_t s_stats;

/** GET 请求组包缓冲，含全部头与结尾空行 */
static char     s_req[HTTP_REQUEST_MAX];

/* 小工具 ----------------------------------------------------------------- */
/**
 * @brief  判断字符是否为行内空白（空格或制表符）。
 *
 * @param[in]  ch  待判断字符
 * @return 1 = 空格或 '\t'；0 = 其他
 * @note   只认空格与制表符；CR/LF 由行解析单独处理。
 */
static uint8_t Http_IsSpace(char ch)
{
    return (uint8_t)((ch == ' ') || (ch == '\t'));
}

/**
 * @brief  就地去掉字符串首尾空白并返回有效起点。
 *
 * @param[in,out]  s  以 '\0' 结尾的字符串，内容被就地修改
 * @return 指向首个非空白字符的指针；全空白时指向结尾 '\0'
 * @note   不分配内存，尾部空白直接写 '\0'。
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
 * @brief  按长度比较头字段名，ASCII 大小写不敏感。
 *
 * @param[in]  name  字段名起点，来自接收缓冲，可非 '\0' 结尾
 * @param[in]  len   字段名长度，单位字节
 * @param[in]  want  期望的字段名，'\0' 结尾
 * @return 1 = 长度一致且忽略大小写相等；0 = 不等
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
 * @brief  子串包含判断，ASCII 大小写不敏感。
 *
 * @param[in]  hay     被搜索的 '\0' 结尾串
 * @param[in]  needle  待查找的 '\0' 结尾串
 * @return 1 = 包含；0 = 不包含、needle 为空或 hay 更短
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
 * @brief  解析十进制无符号 32 位整数。
 *
 * @param[in]  s    以 '\0' 结尾的数字串，允许前导空格与制表符
 * @param[out] out  解析结果，仅在返回 1 时写出
 * @return 1 = 成功；0 = 无数字或数值溢出（> 4294967295）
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
 * @brief  置终态并记录本次请求结果码。
 *
 * @param[in]  result  终态结果码（OK / REDIRECT / HTTP_ERROR / ERR_*）
 * @note   每次调用都会覆盖结果码，因此各收尾路径只走一次；REDIRECT 与 HTTP_ERROR
 *         落 DONE（上层据状态码与 Location 处理），其余非 OK 值落 ERROR。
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
 * @brief  按已解析的状态码落最终结果（正文已收完时调用）。
 *
 * @note   2xx 记成功；3xx 累加 redirects 并在有 Location 时记重定向，否则记 HTTP 错误；
 *         其余一律记 HTTP 错误。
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
 * @brief  把一段正文交给上层 sink 并累计字节数。
 *
 * @param[in]  data  正文片段起点
 * @param[in]  len   片段长度，单位字节
 * @return 1 = 本轮接收需要中止（len 为 0，或 sink 返回非 0 并已落 ERR_SINK）；
 *         0 = 已交付，可继续接收
 * @note   sink 未注册时只累计字节数、不交付。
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
 * @brief  解析一行响应头，只取本工程用到的四个字段。
 *
 * @note   识别 content-length、transfer-encoding: chunked、content-range（换算本次正文长度）
 *         与 location；字段名不区分大小写，缺冒号或数值非法落 ERR_HEADER。
 *         其余字段只计入 headers 统计后忽略。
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
 * @brief  空行到达时决定进正文还是直接收尾。
 *
 * @note   1xx 丢弃已收头回到 STATUS；204/304 直接落结果；3xx 记重定向；
 *         chunked 进 CHUNK_SIZE；Content-Length 为 0 直接收尾；其余进 BODY。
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
 * @brief  一行收完后按当前状态分派处理。
 *
 * @note   行超长统一在此报 ERR_LINE；STATUS 校验 "HTTP/" 前缀与 100..599 状态码；
 *         HEADERS 分派空行与字段解析；CHUNK_SIZE 解析十六进制块长；TRAILER 收空行后收尾。
 *         返回前清空行缓冲长度。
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
 * @brief  绑定发送与正文回调并复位解析器。
 *
 * @param[in]  send  字节发送函数，返回实际发送长度
 * @param[in]  body  正文片段回调，返回非 0 表示中止；传 0 表示只计数不交付
 * @note   本模块不持有动态内存；重复调用会重新绑定并清空状态与统计。
 */
void Http_Init(Http_SendFn_t send, Http_BodyFn_t body)
{
    s_send = send;
    s_body = body;
    Http_Reset();
}

/**
 * @brief  复位解析器与统计，保留回调绑定。
 *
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
 * @brief  通知传输层已断开并收尾状态机。
 *
 * @note   用于无 Content-Length 的响应：正文靠连接关闭判定结束。
 *         定长或 chunked 正文未收完就断开记 ERR_ABORTED，避免半截镜像被当成完整镜像。
 *         IDLE/DONE/ERROR 下调用无副作用。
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
 * @brief  解析 http:// URL 的 host、port 与 path。
 *
 * @param[in]  url       以 '\0' 结尾的 URL，支持 http:// 前缀或裸主机名
 * @param[out] host      主机名输出缓冲，写成 '\0' 结尾串
 * @param[in]  host_cap  host 容量（含结尾 '\0'），至少 2
 * @param[out] port      端口输出，缺省写 80，有效范围 1..65535
 * @param[out] path      路径输出缓冲，至少写入 "/"，含前导 '/'
 * @param[in]  path_cap  path 容量（含结尾 '\0'），至少 2
 * @return 1 = 解析成功；0 = 是 https、缓冲不足、主机为空、端口非法或路径超长
 * @note   超长一律拒绝不截断；"host?a=b" 这种没有路径的形式不支持。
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
 * @brief  组 GET 请求并通过 send 回调整帧发出。
 *
 * @param[in]  host   主机名，非空，长度 < HTTP_HOST_MAX
 * @param[in]  port   端口，等于 80 时 Host 头不带端口号
 * @param[in]  path   请求路径，含前导 '/'；NULL 或空串按 "/" 处理
 * @param[in]  extra  追加头文本，可为 0；每行自带 CRLF，末尾缺 CRLF 会自动补
 * @return 1 = 请求已发完，进入接收状态；0 = 回调未绑定、参数非法、组包超长或发送失败
 * @note   固定 Connection: close，无长度头时可靠断开收尾；失败时已落对应 ERR_* 结果。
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
 * @brief  把收到的字节流喂给解析状态机。
 *
 * @param[in]  data  数据起点，NULL 时忽略
 * @param[in]  len   数据长度，单位字节，0 时忽略
 * @note   可在 UART 回调或 +IPD 交付点直接调用；IDLE/DONE/ERROR 状态下丢弃数据。
 *         定长正文与 chunk 数据整块直送 sink，绝不逐字节做文本匹配。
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
 * @brief  查询解析器当前状态。
 *
 * @return 当前状态枚举（IDLE、REQUESTED、STATUS、HEADERS、BODY、CHUNK 各态、TRAILER、DONE、ERROR）
 */
Http_State_t Http_State(void)
{
    return s_state;
}

/**
 * @brief  查询本次请求的结果码。
 *
 * @return 结果码；尚未收尾时为 HTTP_RES_NONE
 */
Http_Result_t Http_Result(void)
{
    return s_result;
}

/**
 * @brief  查询已解析的 HTTP 状态码。
 *
 * @return 状态码（如 200/206/302/404）；未解析到状态行时为 0
 */
uint16_t Http_Code(void)
{
    return s_code;
}

/**
 * @brief  查询 Content-Length 或 Content-Range 给出的正文长度。
 *
 * @return >= 0 本次正文字节数；-1 未知（靠连接关闭或 chunked 收尾）
 */
int32_t Http_ContentLength(void)
{
    return s_remain;
}

/**
 * @brief  查询已交付给 sink 的正文字节数。
 *
 * @return 累计字节数，用于与 Content-Length 对账、判超限
 */
uint32_t Http_BodyBytes(void)
{
    return s_body_bytes;
}

/**
 * @brief  查询 3xx 响应的 Location。
 *
 * @return 指向内部缓冲的 '\0' 结尾串；无 Location 时返回空串
 * @note   缓冲在下一次 Http_Reset 或 Http_StartGet 前有效。
 */
const char *Http_Location(void)
{
    return s_location;
}

/**
 * @brief  把结果码转成可读中文名。
 *
 * @param[in]  result  结果码
 * @return 常量字符串，不分配不释放；未知码返回 "未知"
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
 * @brief  读取累计统计的副本。
 *
 * @param[out]  out  统计结构指针，NULL 时忽略
 */
void Http_GetStats(Http_Stats_t *out)
{
    if (out != 0)
    {
        *out = s_stats;
    }
}

/************************ (C) COPYRIGHT *****END OF FILE****/

/**
  ******************************************************************************
  * @file    HttpClient.h
  * @brief   HTTP/1.1 客户端（只做 GET，跑在 ESP-01S 的 AT+CIPSTART 之上，T029）
  * @author  DSH
  * @date    2026-12-08
  *
  * 为什么自己写
  * ------------
  *   模块固件 1471 是 MQTT 透传 AT 版，只有 socket 命令（CIPSTART/CIPSEND），
  *   没有 AT+HTTPCLIENT / AT+HTTPGETSIZE。要么换固件，要么在 STM32 侧拼报文。
  *   这里选后者：报文格式固定，解析逻辑可控，还能顺便支持 Range 续传和 chunked。
  *
  * 分层
  * ----
  *   HttpClient   ：拼请求、解析响应（状态行/头/正文），不碰串口、不碰 flash
  *   Http_BodyFn_t：正文像流水一样交给上层，上层自己决定写 flash 还是算 SHA
  *   Http_SendFn_t：把请求字节交给 AT 层（Esp01s_BeginCipSend）
  *
  * 设计约束
  * --------
  *   1) 不缓冲正文：候选镜像 275 KB，任何整包缓冲都是错的；
  *   2) 不动态分配：全部静态缓冲，总占用 < 1 KB；
  *   3) 逐字节可拆：串口 +IPD 的切分点任意，解析器必须能吃任意边界；
  *   4) 不重试：重连/重试由上层状态机决定，解析器只报结果。
  *
  * 支持的响应形态
  * --------------
  *   Content-Length 定长、Transfer-Encoding: chunked、206 + Content-Range、
  *   连接关闭即结束（无长度头，靠 Http_EndOfStream 收尾）、3xx 重定向（取 Location）。
  *
  * 不支持（明确不做，避免误以为有）
  * ------------------------------
  *   HTTPS/TLS、压缩正文（不发 Accept-Encoding，收到 gzip 会当二进制写坏）、
  *   100-continue、multipart 解析、Cookie 保存、HTTP/2。
  ******************************************************************************
  */

#ifndef __HTTP_CLIENT_H
#define __HTTP_CLIENT_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 容量 ------------------------------------------------------------------- */
#define HTTP_HOST_MAX         96U    /* 域名上限（含结束符） */
#define HTTP_PATH_MAX        192U    /* 路径 + 查询串上限（含结束符） */
#define HTTP_LINE_MAX        200U    /* 状态行/头行长上限（含结束符） */
#define HTTP_LOCATION_MAX    128U    /* Location 记录上限（含结束符） */
#define HTTP_REQUEST_MAX     640U    /* 请求报文上限（含结束符） */

/* 状态（供上层状态机与日志解释） ----------------------------------------- */
typedef enum
{
    HTTP_ST_IDLE = 0,      /* 还没发请求 */
    HTTP_ST_REQUESTED,     /* 请求已交给传输层，等第一个响应字节 */
    HTTP_ST_STATUS,        /* 收状态行 */
    HTTP_ST_HEADERS,       /* 收响应头 */
    HTTP_ST_BODY,          /* 定长正文（Content-Length 或 Content-Range） */
    HTTP_ST_CHUNK_SIZE,    /* chunked：等块长度行 */
    HTTP_ST_CHUNK_DATA,    /* chunked：块数据 */
    HTTP_ST_CHUNK_CRLF,    /* chunked：块尾 CRLF */
    HTTP_ST_TRAILER,       /* chunked：0 块之后的 trailer 行 */
    HTTP_ST_DONE,          /* 正常收完 */
    HTTP_ST_ERROR          /* 失败（原因见 Http_Result） */
} Http_State_t;

/* 结果 ------------------------------------------------------------------- */
typedef enum
{
    HTTP_RES_NONE = 0,     /* 未结束 */
    HTTP_RES_OK,           /* 2xx 收完 */
    HTTP_RES_REDIRECT,     /* 3xx 且有 Location，正文未取 */
    HTTP_RES_HTTP_ERROR,   /* 4xx/5xx 收完（正文可能已交给 sink） */
    HTTP_RES_ERR_STATE,    /* 调用顺序错 */
    HTTP_RES_ERR_SEND,     /* 传输层没把请求吃下去 */
    HTTP_RES_ERR_URL,      /* host/path 非法或超长 */
    HTTP_RES_ERR_STATUS,   /* 状态行不是 HTTP/1.x */
    HTTP_RES_ERR_HEADER,   /* 头行格式错/数值非法 */
    HTTP_RES_ERR_LINE,     /* 行超长 */
    HTTP_RES_ERR_SINK,     /* 正文 sink 返回失败（写 flash 失败等） */
    HTTP_RES_ERR_CHUNK,    /* chunked 编码错 */
    HTTP_RES_ERR_ABORTED   /* 连接在收完之前断开 */
} Http_Result_t;

/* 统计（现场排查用） ----------------------------------------------------- */
typedef struct
{
    uint32_t rx_bytes;     /* 喂进来的字节数 */
    uint32_t lines;        /* 完整行数 */
    uint32_t headers;      /* 解析成功的头个数 */
    uint32_t body_bytes;   /* 交给 sink 的正文字节数 */
    uint32_t chunks;       /* chunked 块个数 */
    uint32_t redirects;    /* 见到的 3xx 次数 */
} Http_Stats_t;

/* 传输层：把请求字节交给 AT 层，返回实际接受字节数 ---------------------- */
typedef uint16_t (*Http_SendFn_t)(const uint8_t *data, uint16_t len);
/* 正文 sink：返回 0 表示继续，非 0 表示中止（解析器转 ERROR） ------------ */
typedef uint8_t  (*Http_BodyFn_t)(const uint8_t *data, uint16_t len);

/**
  * @brief  初始化：绑定发送回调与正文回调
  * @param[in] send  发送回调（不可为 NULL）
  * @param[in] body  正文回调（可为 NULL，则只解析不取正文）
  */
void Http_Init(Http_SendFn_t send, Http_BodyFn_t body);

/** @brief 复位解析器（丢半行、清结果与统计；不清 host/path 之外的配置） */
void Http_Reset(void);

/**
  * @brief  组装并发出一个 GET 请求
  * @param[in] host  域名或点分 IP
  * @param[in] port  端口（写进 Host 头：80 省略，其它端口带 :port）
  * @param[in] path  以 '/' 开头的路径（含查询串）
  * @param[in] extra 追加的自定义头（每条以 CRLF 结尾；可为 NULL）
  * @retval 1 已发出；0 失败（看 Http_Result）
  * @note   连接必须已经建好（AT+CIPSTART 返回 CONNECT + OK）。
  */
uint8_t Http_StartGet(const char *host, uint16_t port, const char *path,
                      const char *extra);

/**
  * @brief  喂入 TCP 收到的响应字节（任意切分）
  */
void Http_Feed(const uint8_t *data, uint16_t len);

/**
  * @brief  对端关闭连接（半开/正常结束都要调）
  * @note   定长与 chunked 没读完时按 HTTP_RES_ERR_ABORTED 记；无长度头时按正常结束。
  */
void Http_EndOfStream(void);

/**
  * @brief  解析 "http://host[:port]/path" 或 "host[:port]/path"
  * @retval 1 成功；0 失败
  */
uint8_t Http_ParseUrl(const char *url, char *host, uint16_t host_cap,
                      uint16_t *port, char *path, uint16_t path_cap);

Http_State_t   Http_State(void);
Http_Result_t  Http_Result(void);
uint16_t       Http_Code(void);
int32_t        Http_ContentLength(void);   /* -1 = 未知（chunked 或靠断开结束） */
uint32_t       Http_BodyBytes(void);
const char    *Http_Location(void);
const char    *Http_ResultName(Http_Result_t result);
void           Http_GetStats(Http_Stats_t *out);

#ifdef __cplusplus
}
#endif

#endif /* __HTTP_CLIENT_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

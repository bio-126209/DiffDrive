/**
  ******************************************************************************
  * @file    app_Net.h
  * @brief   ESP-01S 联网与 MQTT 业务任务接口（T021/V1）
  * @author  DSH
  * @date    2026-12-08
  *
  * 分层关系
  * --------
  *   app_Net（本文件）   ：唯一的 USART3 写者、唯一的 ESP 事务发起者、状态机与配置检查
  *   ESP01S          ：流式 AT 解析、单事务、RAW 发布的三段式
  *   Usart3              ：循环 DMA 收 + TXE 中断发
  *   app_Net_Cfg.h       ：SSID / Broker / 账号 / 主题等集中配置
  *
  * 任务与优先级
  * -----------
  *   任务优先级 1，栈 512 words（2048 B），低于 IMU(3) 与 GUI(2)，
  *   因此联网再忙也不会抢走桌面刷新和惯导解析的 CPU；
  *   等待用 ulTaskNotifyTake(pdTRUE, 20 ms)，不忙轮询。
  *
  * 对外只有三件事：创建任务、发布一帧、读快照。
  * 其它调用方（GUI/按键/未来业务）不需要知道 AT 的存在。
  ******************************************************************************
  */

#ifndef __APP_NET_H
#define __APP_NET_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>

#include "FreeRTOS.h"
#include "task.h"

/* 任务与节拍 ------------------------------------------------------------- */
/* 2026-12-04：1 -> 3。原来定在 1（全工程最低），只要 [MOTOR] 日志任务(3)每 100 ms
 * 阻塞发一行 170 B，NET 就排不上，AT 事务被切开、应答落在没处理的窗口里被覆盖，
 * 现场表现是「卡在 探测模块(AT)，收=0」；关掉电机日志就立刻连上。
 * 现在与 GUI/IMU/LOG 同级时间片轮转，仍低于电机闭环(4)，不抢 10 ms 控制拍。 */
#define APP_NET_TASK_PRIORITY      3U
#define APP_NET_TASK_STACK_WORDS   512U    /* 2048 B；最坏路径只用十几个局部变量 */
#define APP_NET_WAIT_MS            20U     /* 轮询节拍；FIFO 有约 177 ms 余量 */
#define APP_NET_READ_CHUNK         128U    /* = USART3_READ_MAX，一次最多取这么多 */
#define APP_NET_RETRY_MAX          2U      /* 同一阶段最多立刻重发 2 次，再走退避 */

/* 对外发布缓冲上限：与 ESP01S 的 payload 上限一致 -------------------- */
#define APP_NET_PUB_TOPIC_MAX      96U
#define APP_NET_PUB_PAYLOAD_MAX    384U

/* 运行状态（顺序固定，日志与快照都按这个值解释） ------------------------- */
typedef enum
{
    APP_NET_STATE_OFF = 0,        /* 宏关闭，未初始化 */
    APP_NET_STATE_NO_MODULE,      /* USART3 未就绪 */
    APP_NET_STATE_WAIT_WIFI_CFG,  /* SSID 为空：等人填 app_Net_Cfg.h */
    APP_NET_STATE_WAIT_BROKER_CFG,/* Broker 为空：等人填配置 */
    APP_NET_STATE_PROBING,        /* AT/ATE0/GMR/SYSSTORE/CWMODE */
    APP_NET_STATE_JOINING,        /* AT+CWJAP 入网中 */
    APP_NET_STATE_MQTT_CONNECTING,/* MQTTUSERCFG/CONNCFG/CONN */
    APP_NET_STATE_MQTT_SUBSCRIBING,/* AT+MQTTSUB */
    APP_NET_STATE_READY,          /* 已订阅，可收发 */
    APP_NET_STATE_BACKOFF,        /* 退避等待（1/2/4/8/16/30 s） */
    APP_NET_STATE_NEED_RESET      /* 模块需人工复位（RAW 半途失败） */
} App_Net_State_t;

/* 发布结果 --------------------------------------------------------------- */
typedef enum
{
    APP_NET_PUB_OK = 0,      /* 已放进发送槽，稍后由网络任务发出 */
    APP_NET_PUB_BUSY,        /* 上一帧还没发完 */
    APP_NET_PUB_NOT_READY,   /* 未订阅就绪 */
    APP_NET_PUB_TOO_LONG,    /* 主题或 payload 超限 */
    APP_NET_PUB_PARAM        /* 空指针/空主题/含 CR/LF */
} App_Net_PubResult_t;

/* 有界状态快照（给 GUI/串口诊断用；不含任何缓冲地址） ------------------- */
typedef struct
{
    uint8_t  state;        /* App_Net_State_t */
    uint8_t  step;         /* 当前 AT 步骤号 */
    uint8_t  retry;        /* 当前阶段已重试次数 */
    uint8_t  backoff_s;    /* 当前退避秒数 */

    uint8_t  wifi_ok;      /* 已入网拿到 IP */
    uint8_t  mqtt_ok;      /* MQTT 已连接 */
    uint8_t  sub_ok;       /* 已订阅 */
    uint8_t  pub_busy;     /* 发送槽被占用 */
    uint8_t  cfg_error;    /* 配置里有模块不接受的字符（CR/LF/引号/超长） */

    uint32_t ip;           /* AT+CIPSTA? 解析出的 IPv4（网络字节序数值，0=未知） */

    uint32_t cmds_ok;      /* 成功的 AT 事务数 */
    uint32_t cmds_fail;    /* 失败的 AT 事务数（含超时） */
    uint32_t timeouts;     /* 超时次数 */
    uint32_t wifi_downs;   /* Wi-Fi 掉线次数 */
    uint32_t mqtt_downs;   /* MQTT 掉线次数 */
    uint32_t reconnects;   /* 重新连接次数 */
    uint32_t rx_msgs;      /* 收到的 SUBRECV 条数 */
    uint32_t rx_bytes;     /* 收到的 payload 总字节 */
    uint32_t tx_ok;        /* 发布成功次数 */
    uint32_t tx_fail;      /* 发布失败次数 */
    uint32_t tx_busy_drop; /* 因发送槽被占用被拒的次数 */

    uint32_t stack_min;    /* 任务栈高水位（剩余 words） */
} App_Net_Snapshot_t;

/* 可观察量（Keil Watch 直接展开） --------------------------------------- */
extern TaskHandle_t     g_app_net_task;
extern volatile uint8_t g_app_net_state;
extern volatile uint8_t g_app_net_step;
extern volatile uint32_t g_app_net_ip;
extern volatile uint8_t g_app_net_wifi_ok;
extern volatile uint8_t g_app_net_mqtt_ok;
extern volatile uint32_t g_app_net_rx_msgs;
extern volatile uint32_t g_app_net_tx_ok;
extern volatile uint32_t g_app_net_timeouts;
extern volatile uint16_t g_app_net_stack_min;

/**
  * @brief  初始化 USART3 与 AT 解析器（在调度器启动前调用）
  * @retval 1 成功；0 USART3 未就绪（GPIO/DMA/时钟起不来）
  * @note   APP_NET_ENABLE 为 0 时直接返回 1、不初始化串口/DMA（AT.5 要求）；
  *         配置为空不在这里报错，任务会进入等待配置态（不阻塞其它任务）。
  */
uint8_t App_Net_Init(void);

/**
  * @brief  创建网络任务
  * @retval pdPASS 成功；pdFAIL 失败（调用方按既有约定走 App_Tasks_Fault）
  */
BaseType_t App_Net_Create(void);

/**
  * @brief  中断侧"有新字节"通知（由 stm32f4xx_it.c 调用，FromISR 安全）
  * @note   任务还没创建时直接返回，绝不通知无效句柄。
  */
void App_Net_IsrNotify(void);

/**
  * @brief  提交一帧待发布数据（任意任务上下文；拷进静态槽即返回，不阻塞）
  * @param[in] topic 主题（≤ APP_NET_PUB_TOPIC_MAX-1，不含 CR/LF/引号）
  * @param[in] data  payload（可为二进制，可含 CR/LF/"OK"）
  * @param[in] len   长度（≤ APP_NET_PUB_PAYLOAD_MAX）
  * @retval App_Net_PubResult_t
  * @note   单槽、不排队、不自动重放：控制命令丢了宁可让上层重发，也不在网络层
  *         制造看不见的重试队列（AT.5 要求）。
  */
App_Net_PubResult_t App_Net_Publish(const char *topic, const uint8_t *data, uint16_t len);

/**
  * @brief  读取有界状态快照
  */
void App_Net_GetSnapshot(App_Net_Snapshot_t *out);

/**
  * @brief  取最近一条订阅消息（诊断用，拷贝）
  * @retval payload 长度；0 表示还没有收到过
  */
uint16_t App_Net_GetLastMessage(uint8_t *dst, uint16_t cap,
                                char *topic, uint16_t topic_cap);

#ifdef __cplusplus
}
#endif

#endif /* __APP_NET_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

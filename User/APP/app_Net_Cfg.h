/**
  ******************************************************************************
  * @file    app_Net_Cfg.h
  * @brief   ESP-01S 联网与 MQTT 集中配置（T021/V1）
  * @author  DSH
  * @date    2026-12-08
  *
  * 怎么改
  * ------
  *   只改本文件，不需要动任何 .c。改完重新构建、烧录即可；运行中空配置会让任务停在
  *   APP_NET_STATE_WAIT_WIFI_CFG / WAIT_BROKER_CFG，不会反复去连、也不会阻塞其它任务
  *   （GUI、按键、电机、IMU 照常工作）。
  *
  * 当前部署参数（2026-12-01 用户提供，设备 devices/esp01s-01）
  * ------------------------------------------------
  *   Wi-Fi   ：2.4 GHz 热点，SSID/密码见下；ESP-01S 不支持 5 GHz，双频合一必须单独开 2.4G
  *   Broker  ：公网域名，对外端口 1884；1883 只绑定在服务器回环地址，从设备侧连不通
  *   keepalive：固定 60 s（ESP01S.c 的 AT+MQTTCONNCFG=0,60,0,"","",0,0），
  *             broker 侧 max_keepalive=120，60 s 一次心跳落在 90 s 离线判定内
  *   主题    ：上行 devices/esp01s-01/telemetry，下行 devices/esp01s-01/ack；
  *             心跳与上下线走 devices/esp01s-01/status（App_Net_Publish 显式传主题）
  *
  * 空值语义
  * -------
  *   SSID 为空        -> 停在 WAIT_WIFI_CFG，不发 AT+CWJAP
  *   Broker 主机为空  -> 停在 WAIT_BROKER_CFG，不发任何 MQTT 命令
  *   订阅主题为空     -> 连接成功后跳过订阅，仍算"已连接"，但 PUB 会返回 NOT_READY
  *   用户名/密码为空  -> 按"匿名"发给模块（MQTTUSERCFG 的 "" 合法）
  *
  * 安全约定
  * -------
  *   1. 本文件含该设备的专用凭据，属于本地部署配置：不要外发、不要提交到公开仓库；
  *      要给别人做样例时把 SSID / 用户名 / 密码置空。
  *   2. 所有字符串在发送前都做 CR/LF/引号/反斜杠检查（ESP01S.c 内），
  *      即使误填也不能靠换行注入第二条 AT 命令。
  *   3. 凭据不进日志：Net_Log 只打印状态、计数和 IP；ATE0 之后的回显已关闭，
  *      含密命令不会被模块回显，也无法归类的行只解析 IP、不打印原文。
  ******************************************************************************
  */

#ifndef __APP_NET_CFG_H
#define __APP_NET_CFG_H

/* ---- Wi-Fi（Station 模式，AP 配网不做） -------------------------------- */
#define APP_NET_WIFI_SSID            "zhengbang"      /* 必须是 2.4 GHz 热点 */
#define APP_NET_WIFI_PASSWORD        "yyb123456"      /* WPA2 口令；置空表示开放网络 */

/* ---- MQTT Broker ------------------------------------------------------ */
#define APP_NET_MQTT_HOST            "www.biovs428949.cn"  /* 已解析到 111.231.88.71；DNS 异常时可临时填该 IP 排除变量 */
#define APP_NET_MQTT_PORT            1884U      /* 服务器对外监听端口；1883 只绑 127.0.0.1 */
#define APP_NET_MQTT_CLIENT_ID       "esp01s-01-client"   /* 必须唯一：撞 ID 会把先连的设备踢下线 */
#define APP_NET_MQTT_USERNAME        "esp01s-01"          /* ACL 按该用户名放开 devices/esp01s-01/ 下全部主题 */
#define APP_NET_MQTT_PASSWORD        "JEvTNpxUUzhb5JfQI9D5bs-TMmCSMYwq"

/* ---- 主题 ------------------------------------------------------------- */
#define APP_NET_MQTT_SUB_TOPIC       "devices/esp01s-01/ack"        /* 下行：后端对每条遥测的确认 */
#define APP_NET_MQTT_PUB_TOPIC       "devices/esp01s-01/telemetry"  /* 上行默认主题（App_Net_Publish 仍可显式指定） */

/* ---- 超时（毫秒） ----------------------------------------------------- */
#define APP_NET_CMD_TIMEOUT_MS       2000U   /* 普通命令：AT/ATE0/GMR/SYSSTORE/CWMODE/SUB */
#define APP_NET_JOIN_TIMEOUT_MS      30000U  /* AT+CWJAP：路由器认证 + DHCP */
#define APP_NET_MQTT_TIMEOUT_MS      30000U  /* AT+MQTTCONN：DNS + TCP + CONNECT */
#define APP_NET_PUB_TIMEOUT_MS       10000U  /* RAW 发布全过程 */

/* ---- 重连退避（秒）：1 -> 2 -> 4 -> 8 -> 16 -> 30 封顶 ----------------- */
#define APP_NET_BACKOFF_MIN_S        1U
#define APP_NET_BACKOFF_MAX_S        30U

/* ---- 日志 ------------------------------------------------------------- */
#define APP_NET_LOG_ENABLE           1       /* 0 = 完全静默 */
#define APP_NET_LOG_CN               1       /* 1 = 中文标签；0 = 纯 ASCII */
#define APP_NET_LOG_PERIOD_MS        2000U   /* 周期摘要间隔；状态变化时立即打印一次 */

/* ---- 编译期一致性检查 ------------------------------------------------- */
#if (APP_NET_MQTT_PORT == 0U)
#error "APP_NET_MQTT_PORT 不能为 0"
#endif

#endif /* __APP_NET_CFG_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

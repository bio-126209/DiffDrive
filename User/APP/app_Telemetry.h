/**
  ******************************************************************************
  * @file    app_Telemetry.h
  * @brief   v2 遥测采集与上报（T022/V1，配合 DeviceCloud 3.3 协议）
  * @author  DSH
  * @date    2026-12-08
  *
  * 职责
  * ----
  *   1. 采集：电机 B/C 转速与占空比、使能状态（读 app_MotorCtrl 已有快照，不碰编码器）、
  *      IMU 姿态（App_Imu_GetSnapshot）、DHT11 温湿度（本模块独立 5 s 节拍读取）。
  *   2. 组包：按 schema_version=3 的固定字段顺序拼 JSON，整数定点，不用浮点格式化库。
  *   3. 上报：遥测 1 s 一条、状态心跳 30 s 一条；单槽待确认，收到 ACK 才出队。
  *   4. ACK：解析 devices/{id}/ack 的 telemetry_ack，按 boot_id + seq 匹配。
  *
  * 数值约定（与协议一致）
  * ----------------------
  *   rpm      ：整数 r/min，负值表示反转
  *   pwm      ：占空比 0..100（正数，方向由 rpm 的符号表达）
  *   imu_*    ：0.1° 定点整数，yaw 归一化到 0..3600
  *   dht_*    ：整数 ℃ / %RH（DHT11 本身只有 1℃ 分辨率）
  *   *_ok=0   ：对应数值字段整段省略（协议允许省略或 null，省略更省字节）
  *
  * 判重与重发
  * ----------
  *   boot_id 每次上电重新生成并保证不同：备份寄存器里的启动计数（跨软件复位/看门狗复位/
  *   有 VBAT 的冷上电都递增）+ UID + DWT 周期 + SysTick 相位，哈希成 16 位十六进制；网络重连不变；
  *   seq 在本 boot 内从 1 单调递增；重发时原样发出缓存字节，不重新拼串，
  *   否则 dht_age_s / uptime_s 变了会被后端判 conflict。
  ******************************************************************************
  */

#ifndef __APP_TELEMETRY_H
#define __APP_TELEMETRY_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"

/* ---- 任务参数 ---------------------------------------------------------- */
#define APP_TELEMETRY_TASK_PRIORITY      1U
#define APP_TELEMETRY_TASK_STACK_WORDS   512U
#define APP_TELEMETRY_TASK_NAME          "TLM"

/* DHT11 采集任务参数。
   单总线靠高电平宽度区分 0/1，一次读取约 4 ms，期间被任何任务抢占都会让宽度
   测错、校验失败；因此取全工程最高优先级（LVGL=2、IMU=3、其余=1，
   configMAX_PRIORITIES=5，合法上限为 4），保证运行期间无人能抢占。
   栈 256 words：只用到 snprintf 与 DHT11 驱动，深度很浅。 */
#define APP_TELEMETRY_DHT_TASK_PRIORITY      4U
#define APP_TELEMETRY_DHT_TASK_STACK_WORDS   256U
#define APP_TELEMETRY_DHT_TASK_NAME          "DHT"

/* ---- 节奏 -------------------------------------------------------------- */
#define APP_TELEMETRY_PERIOD_MS          1000U    /* 遥测间隔：1 s */
#define APP_TELEMETRY_HEARTBEAT_S        30U      /* 状态心跳间隔：30 s */
#define APP_TELEMETRY_DHT_PERIOD_S       5U       /* DHT11 真实采集间隔：5 s */

/* ---- GNSS 位置上报（T025 后续：经纬度上云） ---------------------------- */
/* 1 = 正常业务（APP_TIMING_TEST_ENABLE==0）下把 GNSS 快照定时发到
 *     devices/{id}/gnss；需要 APP_GNSS_ENABLE!=0，否则 App_Gnss_GetSnapshot
 *     不存在、链接失败。阶段 1~13 不创建遥测任务，本开关不影响它们。 */
#ifndef APP_TELEMETRY_GNSS_ENABLE
#define APP_TELEMETRY_GNSS_ENABLE        1
#endif
#define APP_TELEMETRY_GNSS_PERIOD_S      5U       /* 位置上报周期（秒）：模块本身 1 Hz */
/* 按位移补发（3 m 级）留到下一轮：需要按纬度把微度换算成米，且静止时定位抖动
 * 会误触发，先把 5 s 固定周期跑稳。 */
/* 调度原则（2026-12-04 按 Codex UP-R06 定）：一拍只发一条，不为“保住同秒遥测”
 * 增加任何等待循环。GNSS 发出的那一秒普通遥测自然少一条（tx_skip++），
 * 慢 ACK 由既有的有界重发兜住；不设 gnss_ack_wait 这类指标，也不要求它为 0。 */

/* ---- 有效性判据 -------------------------------------------------------- */
#define APP_TELEMETRY_IMU_TIMEOUT_MS     1500U    /* 超过该时长没有新帧视为姿态失效 */
#define APP_TELEMETRY_DHT_TIMEOUT_S      300U     /* 距上次成功超过该秒数，dht_ok 强制 0 */

/* ---- 报文与重试 -------------------------------------------------------- */
/* 端云契约版本号（2026-12-05 冻结 v4）：
 *   v2 = 电机（rpm/pwm/en）/温湿度/姿态；v3 = 追加 b_tgt/b_flt/b_vld/iage，
 *   删除恒等于 motor_b_en 的 motor_c_en，取消未经双方确认的 trunc 降级标记；
 *   v4 = T026 起 B/C 双路闭环：追加 c_tgt/c_flt/c_vld，并把
 *        motor_b_rpm/motor_b_pwm/motor_b_en/motor_c_rpm/motor_c_pwm
 *        缩短为 b_rpm/b_pwm/b_en/c_rpm/c_pwm（否则最坏长度超 384 B 上限）。
 * 每拍都发完整帧：装不下就整条放弃并 too_long++，不发半帧、不改写 ok 语义。
 * 服务端过渡期必须同时接受 2、3、4；v4 的字段表以本文件、readme 第十五节
 * 与联调 4.2 为准，任一端改字段必须同时改版本号。 */
#define APP_TELEMETRY_SCHEMA_VERSION     4U
#define APP_TELEMETRY_PAYLOAD_MAX        384U     /* 与 APP_NET_PUB_PAYLOAD_MAX 一致；payload 上限，不含 NUL */
#define APP_TELEMETRY_ACK_TIMEOUT_MS     3000U    /* 发出后等 ACK 的时长 */
#define APP_TELEMETRY_RETRY_MAX          2U       /* 超时后原样重发的最大次数 */
#define APP_TELEMETRY_DEVICE_ID_MAX      16U      /* device_id 上限，守住了最大报文才装得下 */

/* ---- 日志 -------------------------------------------------------------- */
#ifndef APP_TELEMETRY_LOG_ENABLE
#define APP_TELEMETRY_LOG_ENABLE         0       /* 0=只关周期统计与配置提示；DHT11 采集日志始终输出 */
#endif
#ifndef APP_TELEMETRY_LOG_CN
#define APP_TELEMETRY_LOG_CN             1
#endif
#define APP_TELEMETRY_LOG_PERIOD_MS      5000U    /* 周期摘要间隔；异常时立即打印 */

/* ---- 串口文本总开关（T023/V1 C 段：USART1 只留 [NET] 与 [MOTOR]） ------- */
/* 0 = 本模块不向 USART1 输出任何文本：DHT11 采集、组包、发布、ACK 处理与全部
 *     统计计数照旧运行，只是不打印；
 * 1 = 恢复原有文本输出（周期摘要仍受上面的 APP_TELEMETRY_LOG_ENABLE 控制）。
 * 为什么需要单独一个开关：DHT11 读数/失败行、ACK 拒收/未知行、组包超长行、
 * 启动提示与 30 s 节奏摘要原先都不受 APP_TELEMETRY_LOG_ENABLE 控制，只关那个
 * 宏并不能让串口安静下来。[NET] 与 [MOTOR] 不在本模块内，不受此开关影响。 */
#ifndef APP_TELEMETRY_TEXT_ENABLE
#define APP_TELEMETRY_TEXT_ENABLE        0
#endif

/* ---- 节奏测量（供定位“发布/ACK”耗时，Codex O.5） ----------------------- */
#ifndef APP_TELEMETRY_STAT_ENABLE
#define APP_TELEMETRY_STAT_ENABLE        1        /* 1 = 每 30 s 一条测量摘要（关掉不影响业务） */
#endif
#define APP_TELEMETRY_STAT_PERIOD_S      30U      /* 测量摘要间隔（秒） */

/**
  * @brief 遥测模块运行统计，供串口摘要与 Watch 观察。
  */
typedef struct
{
    uint32_t tx_new;        /* 新遥测报文交给网络的次数（心跳不等确认，不计入） */
    uint32_t tx_ok;         /* 被 ACK 确认（status=ok） */
    uint32_t tx_dup;        /* ACK 判重（status=duplicate，同样出队） */
    uint32_t tx_reject;     /* ACK 拒收（status=rejected） */
    uint32_t tx_timeout;    /* 等 ACK 超时 */
    uint32_t tx_retry;      /* 原样重发次数 */
    uint32_t tx_drop;       /* 放弃的报文（重试用尽或网络未就绪） */
    uint32_t tx_skip;       /* 上一拍未确认而跳过的新报文（不积压） */
    uint32_t hb_sent;       /* 心跳发出次数 */
    uint32_t dht_reads;     /* DHT11 采集次数 */
    uint32_t dht_ok;        /* DHT11 采集成功次数 */
    uint32_t dht_fail;      /* DHT11 采集失败次数 */
    uint32_t imu_invalid;   /* 判断为无效姿态的次数 */
    uint32_t too_long;      /* 组包超长被整条放弃的次数（不发半帧、不做截短） */
    uint32_t pub_busy;      /* 网络发布槽忙导致未发出 */
    uint32_t stack_min;     /* 任务栈高水位（剩余 words） */
    uint32_t tx_retry_fail; /* 重发时被网络侧拒绝（BUSY/NOT_READY）的次数，与 tx_retry 区分 */
    uint32_t tx_norng;      /* 因 boot_id 不可信（RNG 失败）而暂停上传的拍数 */
    uint32_t gnss_tx;       /* GNSS 位置报文交给网络的次数 */
    uint32_t gnss_skip;     /* GNSS 拍因槽位被占或网络未就绪而跳过 */
    uint32_t gnss_nofix;    /* 无有效定位但仍发出状态帧的次数（带 fix=0） */
    uint32_t ack_rtt_ms_last;/* 最近一条：从交给网络到 ACK 匹配的耗时（ms） */
    uint32_t ack_rtt_ms_max; /* 历史最长一次 ACK 往返（ms） */
    uint32_t dht_crit_us_max;/* DHT11 单次屏蔽中断的最长实测时长（us） */
} App_Telemetry_Stats_t;

/**
  * @brief  初始化遥测模块：生成 boot_id、解析上报主题、确保 DWT 就绪、配置 DHT11 引脚。
  *
  * @param  无
  *   
  * @retval 无
  */
void         App_Telemetry_Init(void);

/**
  * @brief  创建遥测任务（优先级 1、栈 512 words、周期 1 s）与 DHT11 采集任务
  *         （优先级 4、栈 256 words、周期 5 s）。
  *
  * @param  无
  *   
  * @retval pdPASS = 创建成功；其它 = 失败，调用方按任务创建故障处理。
  */
BaseType_t   App_Telemetry_Create(void);

/**
  * @brief  阶段 4 专用：只创建 DHT11 采集任务（仅 APP_TIMING_TEST_ENABLE == 4 时有实现）。
  * @note   隔离测试用：不建遥测主任务，只让 5 s 一次的 DHT11 采集成为唯一额外负载。
  * @retval pdPASS = 创建成功；其它 = xTaskCreate 错误码。
  */
BaseType_t   App_Telemetry_DhtTaskCreate(void);

/**
  * @brief  读一份运行统计副本（含任务栈高水位）。
  *
  * @param  out  输出结构，NULL 时直接返回
  *   
  * @retval 无
  */
void         App_Telemetry_GetStats(App_Telemetry_Stats_t *out);

/**
  * @brief  读取 DHT11 缓存温度/湿度，供屏幕显示（T026/V1 新增）。
  *
  * @param  t_x10  温度输出（×10 ℃），可为 NULL
  * @param  h_x10  湿度输出（×10 %RH），可为 NULL
  * @param  ok     有效性输出：1 = 有效；0 = 从未采集到或已超时，可为 NULL
  *
  * @retval 无
  */
void         App_Telemetry_GetEnv(int16_t *t_x10, uint16_t *h_x10, uint8_t *ok);

extern TaskHandle_t      g_app_telemetry_task;
extern TaskHandle_t      g_app_telemetry_dht_task;  /* DHT11 采集任务 */
extern volatile uint32_t g_app_telemetry_seq;       /* 当前已使用到的 seq */
extern volatile uint32_t g_app_telemetry_stack_min; /* 栈高水位 */
extern char              g_app_telemetry_boot_id[17];/* 16 位十六进制 + 结束符 */
extern uint8_t           g_app_telemetry_rng_ok;      /* 1 = boot_id 用到了片内 RNG，0 = 已回落 */

#ifdef __cplusplus
}
#endif

#endif /* __APP_TELEMETRY_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

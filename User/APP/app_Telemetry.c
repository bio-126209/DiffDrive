/**
  ******************************************************************************
  * @file    app_Telemetry.c
  * @brief   v2 遥测采集与上报任务（T022/V1，配合 DeviceCloud 3.3 协议）
  * @author  DSH
  * @date    2026-12-08
  *
  * 数据来源（全部是只读快照，不重复采样）
  * ------------------------------------
  *   电机 B/C 转速：`g_app_motor_ctrl_b_rpm_x10` / `g_app_motor_ctrl_c_rpm_x10`（0.1 RPM）
  *                  —— 由 app_MotorCtrl 的测速窗口写入，本模块只读，绝不再调 EncoderX_ReadSpeed
  *   电机 B/C 占空比：`g_app_motor_ctrl_b_duty` / `g_app_motor_ctrl_c_duty`（-100..100）
  *   驱动使能：`Motor_IsEnabled()`
  *   姿态：`App_Imu_GetSnapshot()`，要求 online + has_frame + age_ms 未超时 + 帧内含欧拉角
  *   温湿度：由独立的 `DHT` 任务（优先级 4）每 5 s 调一次 `DHT11_Read()`，
  *          本模块只读它刷新后的缓存，绝不自己碰单总线。
  *          DHT11 靠高电平宽度区分 0/1（26..28 us 为 0、70 us 为 1），一次读取
  *          全程约 4 ms；这期间只要被别的任务抢占，测出的宽度就会错乱、校验必然
  *          失败。所以该任务取全工程最高优先级（LVGL=2、IMU=3、其余=1），运行
  *          期间无人能抢占它——这正是它不能和遥测任务合并的原因。
  *
  * 报文格式（字段顺序固定，整数定点，无浮点格式化）
  * ----------------------------------------------
  *   telemetry : {"schema_version":3,"device_id":..,"boot_id":..,"seq":..,"uptime_s":..,
  *                "motor_b_*":..,"motor_c_*":..,"dht_ok":..[,"dht_t":..,"dht_h":..],
  *                "dht_age_s":..,"imu_ok":..[,"imu_pitch":..,"imu_roll":..,"imu_yaw":..]}
  *   心跳      : 发到 devices/{id}/status，state="heartbeat"，带 uptime_s 与 firmware_version
  *
  * 判重与重发
  * ----------
  *   后端判重键是 UNIQUE(device_id, boot_id, seq)，因此心跳也占用 seq，保证全设备级别单调；
  *   重发时把首次组好的字节原样再发（dht_age_s / uptime_s 不重算），否则会被判 conflict。
  *   单槽待确认：上一拍没确认就跳过新报文（tx_skip++），绝不积压离线历史。
  ******************************************************************************
  */

/* --------------------------------------------------------------------------- */
/* 头文件                                                                       */
/* --------------------------------------------------------------------------- */

#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "stm32f4xx.h"
#include "stm32f4xx_flash.h"   /* OTP 冷上电计数（T022-R01） */

#include "FreeRTOS.h"
#include "task.h"

#include "app_Telemetry.h"
#include "app_Net.h"
#include "app_Net_Cfg.h"
#include "app_Imu.h"
#include "app_MotorCtrl.h"
#include "app_version.h"
#include "Motor.h"
#include "DHT11.h"
#include "Dwt.h"
#include "Usart1.h"
#include "app_Log.h"
#include "app_Bsp.h"        /* APP_TIMING_TEST_ENABLE：隔离阶段开关（唯一定义在 app_Bsp.h） */

/* GNSS 位置上报（T025 后续）：只在正常业务下把快照发到 devices/{id}/gnss。
 * APP_GNSS_ENABLE 定义在 APP.h，这里显式包含以保证两个宏的组合在编译期就被检查。 */
#if (APP_TELEMETRY_GNSS_ENABLE != 0)
#include "APP.h"
#include "app_Gnss.h"
#if (APP_GNSS_ENABLE == 0)
#error "APP_TELEMETRY_GNSS_ENABLE=1 需要 APP_GNSS_ENABLE!=0，否则 App_Gnss_GetSnapshot 无定义"
#endif
#endif

/* --------------------------------------------------------------------------- */
/* 本地宏                                                                       */
/* --------------------------------------------------------------------------- */

#define TLM_UID_ADDR          0x1FFF7A10UL   /* 96 位唯一 ID 起始地址 */
#define TLM_BOOT_MAGIC        0x544C4D42UL   /* "TLMB"：标记备份寄存器已被本模块占用 */
#define TLM_BKP_MAGIC         RTC_BKP_DR0    /* 备份寄存器 0：有效标记 */
#define TLM_BKP_COUNT         RTC_BKP_DR1    /* 备份寄存器 1：启动计数 */
#define TLM_BOOT_ID_MAX       17U            /* 16 位十六进制 + 结束符 */
/* 片内 RNG（F407 有该外设，RM0090 §24；直接操作寄存器，不依赖库的 rng.c 参与编译） */
#define TLM_RNG_CR             (*(volatile uint32_t *)0x50060800UL)
#define TLM_RNG_SR             (*(volatile uint32_t *)0x50060804UL)
#define TLM_RNG_DR             (*(volatile uint32_t *)0x50060808UL)
#define TLM_RNG_CR_RNGEN       (1UL << 2)
#define TLM_RNG_SR_DRDY        (1UL << 0)   /* 数据就绪 */
#define TLM_RNG_SR_CECS        (1UL << 1)   /* 时钟错误“当前状态”：只读 */
#define TLM_RNG_SR_SECS        (1UL << 2)   /* 种子错误“当前状态”：只读 */
#define TLM_RNG_SR_CEIS        (1UL << 5)   /* 时钟错误“锁存”：SR 内写 0 清除 */
#define TLM_RNG_SR_SEIS        (1UL << 6)   /* 种子错误“锁存”：SR 内写 0 清除 */
#define TLM_RNG_TIMEOUT_CYC    16800UL      /* 等一个随机字的超时：100 us @168 MHz */
#define TLM_RNG_AHB2EN_BIT     (1UL << 6)   /* RCC->AHB2ENR 的 RNGEN 位（用常量，避免依赖库宏分支） */
#define TLM_TOPIC_PREFIX      "devices/"     /* 主题前缀，用于从订阅主题反推 device_id */
#define TLM_TOPIC_PREFIX_LEN  (sizeof(TLM_TOPIC_PREFIX) - 1U)
#define TLM_LOG_LINE_MAX      256U
#define TLM_ACK_BUF_MAX       384U

#if (APP_TELEMETRY_LOG_CN != 0)
#define TLM_L_READY   "[TLM] 启动 boot=%s dev=%s\r\n"
#define TLM_L_RNGOK   "[TLM] 片内 RNG 就绪，boot_id 由随机数与 UID 生成\r\n"
#define TLM_L_CFG     "[TLM] 订阅主题解析失败，遥测停发\r\n"
#define TLM_L_STAT    "[TLM] seq=%lu ok=%lu dup=%lu rej=%lu tmo=%lu retry=%lu drop=%lu skip=%lu dht=%lu/%lu imu!%lu\r\n"
#define TLM_L_PACE    "[TLM] 节奏 seq=%lu ok=%lu dup=%lu rej=%lu tmo=%lu 重发=%lu/失败%lu 弃=%lu 跳=%lu 忙=%lu 往返=%lu/%lu ms dht=%lu/%lu 屏蔽最长=%luus 无随机=%lu\r\n"
#define TLM_L_REJECT  "[TLM] ACK 拒收 seq=%lu reason=%s\r\n"
#define TLM_L_TOO     "[TLM] 组包超长已降级 seq=%lu\r\n"
#define TLM_L_DHTFAIL "[TLM] DHT11 失败 status=%u 收=%u bit=%u st=%u %02X %02X %02X %02X %02X\r\n"
#define TLM_L_ACKUNK  "[TLM] ACK 状态未知 seq=%lu status=%s，继续等待\r\n"
#define TLM_L_DHTINIT "[TLM] DHT11 已初始化（PG9 单总线，每 %u s 采集一次）\r\n"
#define TLM_L_DHTBUS  "[TLM] DHT11 总线自检 释放=%u 拉低=%u（释放=1且拉低=0：电气正常，读不到数据就是模块没响应或时序被打断；释放=0：总线被外部拉死，查 U19 插针与模块 DATA 是否接错位）\r\n"
#define TLM_L_DHTOK   "[TLM] DHT11 温度 %s%ld.%ld℃ 湿度 %ld.%ld%%RH\r\n"
#else
#define TLM_L_READY   "[TLM] start boot=%s dev=%s\r\n"
#define TLM_L_RNGBAD  "[TLM] RNG 取数失败（DWT/超时/种子错误），boot_id 退回备份域计数 + DWT + SysTick 相位\r\n"
#define TLM_L_CFG     "[TLM] topic parse failed, telemetry disabled\r\n"
#define TLM_L_STAT    "[TLM] seq=%lu ok=%lu dup=%lu rej=%lu tmo=%lu retry=%lu drop=%lu skip=%lu dht=%lu/%lu imu!%lu\r\n"
#define TLM_L_PACE    "[TLM] pace seq=%lu ok=%lu dup=%lu rej=%lu tmo=%lu retry=%lu/fail%lu drop=%lu skip=%lu busy=%lu rtt=%lu/%lu ms dht=%lu/%lu crit_max=%luus norng=%lu\r\n"
#define TLM_L_REJECT  "[TLM] ACK rejected seq=%lu reason=%s\r\n"
#define TLM_L_TOO     "[TLM] payload too long, dropped seq=%lu\r\n"
#define TLM_L_DHTFAIL "[TLM] DHT11 fail status=%u got=%u bit=%u st=%u %02X %02X %02X %02X %02X\r\n"
#define TLM_L_ACKUNK  "[TLM] ACK status unknown seq=%lu status=%s, still waiting\r\n"
#define TLM_L_DHTINIT "[TLM] DHT11 init done (PG9 1-wire, sample every %u s)\r\n"
#define TLM_L_DHTBUS  "[TLM] DHT11 bus self-test released=%u driven_low=%u (released=1 and driven_low=0: wiring ok, so no data means module silent or timing broken; released=0: bus is held low externally, check U19 header vs module DATA pin)\r\n"
#define TLM_L_DHTOK   "[TLM] DHT11 temp %s%ld.%ldC humi %ld.%ld%%RH\r\n"
#endif

/* --------------------------------------------------------------------------- */
/* 内部类型                                                                     */
/* --------------------------------------------------------------------------- */

/**
  * @brief 一次采集得到的待上报快照。
  */
typedef struct
{
    int32_t  b_rpm;         /* B 路转速，r/min，负值反转 */
    int32_t  b_pwm;         /* B 路占空比 0..100 */
    uint8_t  b_en;          /* 驱动使能 0/1：驱动层是全局使能，B/C 两路共用 */
    int32_t  c_rpm;         /* C 路转速，r/min */
    int32_t  c_pwm;         /* C 路占空比 0..100 */
    int32_t  b_tgt_rpm;     /* B 路目标转速，r/min（PI 给定值） */
    int32_t  b_flt;         /* B 路闭环锁存的故障码（App_MotorCtrl_Fault_t，0=无故障） */
    uint8_t  b_vld;         /* B 路编码器样本有效 1/0 */
    int32_t  c_tgt_rpm;     /* C 路目标转速，r/min（T026 起 C 路也闭环） */
    int32_t  c_flt;         /* C 路闭环锁存的故障码，0=无故障 */
    uint8_t  c_vld;         /* C 路编码器样本有效 1/0 */
    uint8_t  dht_ok;        /* 温湿度是否有效 */
    int32_t  dht_t;         /* 温度，整数 ℃ */
    int32_t  dht_h;         /* 湿度，整数 %RH */
    int32_t  dht_age_s;     /* 距上次成功采集的秒数 */
    uint8_t  imu_ok;        /* 姿态是否有效 */
    int32_t  imu_pitch;     /* 俯仰，0.1° */
    int32_t  imu_roll;      /* 横滚，0.1° */
    int32_t  imu_yaw;       /* 航向，0.1°，0..3600 */
    int32_t  imu_age_ms;    /* 距最近一次姿态帧的 ms；从未收到帧 = -1（哨兵），
                               否则夹在 0..3600000。与 imu_ok 独立上报，imu_ok=0
                               时它就是这个“多久没数据”的凭证 */
    /* ---- GNSS 位置（定点整数：整条报文不依赖浮点格式化） ---- */
    uint8_t  gps_link;      /* 1 = 3 s 内收到过合法 NMEA 句 */
    uint8_t  gps_valid;     /* 1 = 当前有有效定位解（fix_valid） */
    uint8_t  gps_kind;      /* 0=无解 1=卫星解 2=推算 */
    uint8_t  gps_sats;      /* 参与定位卫星数 */
    uint16_t gps_hdop_x100; /* HDOP×100 */
    int32_t  gps_lat_udeg;  /* 纬度，微度（1e-6°），南纬为负 */
    int32_t  gps_lon_udeg;  /* 经度，微度（1e-6°），西经为负 */
    int32_t  gps_alt_cm;    /* 海拔，厘米 */
    int32_t  gps_spd_cms;   /* 地速，厘米/秒 */
    int32_t  gps_cog_mdeg;  /* 真航向，毫度（1e-3°） */
    uint32_t gps_age_ms;    /* 距上次有效位置的时间，0xFFFFFFFF = 从未定位 */
} Tlm_Sample_t;

/* --------------------------------------------------------------------------- */
/* 模块内变量                                                                   */
/* --------------------------------------------------------------------------- */

TaskHandle_t      g_app_telemetry_task = NULL;
TaskHandle_t      g_app_telemetry_dht_task = NULL;           /* 独立 DHT11 采集任务 */
volatile uint32_t g_app_telemetry_seq = 0U;
volatile uint32_t g_app_telemetry_stack_min = 0U;
char              g_app_telemetry_boot_id[TLM_BOOT_ID_MAX] = "0000000000000000";
uint8_t           g_app_telemetry_rng_ok = 0U;              /* 1 = boot_id 用到了片内 RNG */

static App_Telemetry_Stats_t s_stats;                        /* 运行统计 */
static uint8_t   s_inited = 0U;                              /* 1 = Init 已执行 */
static uint8_t   s_topic_ok = 0U;                            /* 1 = 主题与 device_id 解析成功 */
static char      s_dev_id[APP_TELEMETRY_DEVICE_ID_MAX + 1U]; /* 与主题第二段一致 */
static char      s_pub_topic[APP_NET_PUB_TOPIC_MAX];         /* devices/{id}/telemetry */
static char      s_status_topic[APP_NET_PUB_TOPIC_MAX];      /* devices/{id}/status */
static char      s_ack_topic[APP_NET_PUB_TOPIC_MAX];         /* 订阅的 ack 主题原文 */
#if (APP_TELEMETRY_GNSS_ENABLE != 0)
static char      s_gnss_topic[APP_NET_PUB_TOPIC_MAX];        /* devices/{id}/gnss */
#endif

static char      s_buf[APP_TELEMETRY_PAYLOAD_MAX + 1U];      /* 组包缓冲 */
static char      s_pend[APP_TELEMETRY_PAYLOAD_MAX + 1U];     /* 待确认报文原文 */
static char      s_pend_topic[APP_NET_PUB_TOPIC_MAX];        /* 待确认报文主题 */
static uint16_t  s_pend_len = 0U;                            /* 待确认报文长度 */
static uint32_t  s_pend_seq = 0U;                            /* 待确认报文 seq */
static TickType_t s_pend_tick = 0U;                          /* 最近一次发出/重发时刻（超时判据） */
static TickType_t s_pend_born = 0U;                          /* 首次交给网络的时刻（重发不改，用于算总等待） */
static uint8_t   s_pend_retry = 0U;                          /* 已重发次数 */
static uint8_t   s_pend_active = 0U;                         /* 1 = 有报文在等 ACK */

static uint8_t   s_dht_ok = 0U;                              /* 最近一次采集是否成功 */
static uint8_t   s_dht_seen = 0U;                            /* 是否成功采集过至少一次 */
static int32_t   s_dht_t = 0;                                /* 缓存温度 */
static int32_t   s_dht_h = 0;                                /* 缓存湿度 */
static TickType_t s_dht_ok_tick = 0U;                        /* 最近一次成功时刻 */

static uint32_t  s_last_rx_msgs = 0U;                        /* 已处理到的下行计数器 */
#if (APP_TELEMETRY_TEXT_ENABLE != 0)
static char      s_log[TLM_LOG_LINE_MAX];                    /* 日志拼串缓冲（仅遥测任务用） */
static char      s_dht_log[TLM_LOG_LINE_MAX];                /* DHT 任务独立缓冲：它是
                                                               最高优先级，共用 s_log 会
                                                               打断遥测任务正在拼的行 */
#endif
static char      s_ack_buf[TLM_ACK_BUF_MAX + 1U];            /* ACK 读取缓冲 */
static App_Imu_Snapshot_t s_imu_snap;                        /* IMU 快照（较大，放静态区） */
#if (APP_TELEMETRY_GNSS_ENABLE != 0)
static App_Gnss_Snapshot_t s_gps_snap;                       /* GNSS 快照（约 200 B，放静态区，
                                                                不占遥测任务的 512 words 栈） */
static uint8_t s_gnss_pending = 0U;                           /* 1 = 已到期但没抢到单槽，
                                                                 拿到下一次空闲机会就发最新位置 */
#endif

/* --------------------------------------------------------------------------- */
/* 内部函数声明                                                                 */
/* --------------------------------------------------------------------------- */

static TickType_t Tlm_Now(void);
static uint32_t   Tlm_Hash32(const uint8_t *data, uint32_t len);
static uint8_t    Tlm_ReadRng(uint32_t *dst, uint8_t count);
static void       Tlm_DhtWaitMs(uint32_t ms);
static void       Tlm_StatLine(void);
static void       Tlm_MakeBootId(void);
static void       Tlm_CopyStr(char *dst, uint32_t cap, const char *src);
static void       Tlm_ParseTopics(void);
static int32_t    Tlm_Clamp(int32_t v, int32_t lo, int32_t hi);
static int32_t    Tlm_RpmFromX10(int16_t rpm_x10);
static int32_t    Tlm_PwmFromDuty(int16_t duty);
static int32_t    Tlm_AngleX10(float deg, int32_t lo, int32_t hi);
static int32_t    Tlm_YawX10(float deg);
static int        Tlm_Append(char *buf, uint32_t cap, int used, const char *fmt, ...);
static void       Tlm_ReadDht(TickType_t now);
static void       Tlm_Collect(Tlm_Sample_t *out, TickType_t now);
static int        Tlm_BuildTelemetry(const Tlm_Sample_t *s, uint32_t seq, uint32_t uptime_s,
                                     char *buf, uint32_t cap);
static int        Tlm_BuildHeartbeat(uint32_t seq, uint32_t uptime_s, char *buf, uint32_t cap);
#if (APP_TELEMETRY_GNSS_ENABLE != 0)
static int32_t    Tlm_DegToUdeg(double deg);
static void       Tlm_CollectGps(Tlm_Sample_t *out);
static uint8_t    Tlm_GnssDue(uint32_t uptime_s);
static int        Tlm_BuildGnss(const Tlm_Sample_t *s, uint32_t seq, uint32_t uptime_s,
                                char *buf, uint32_t cap);
#endif
static uint8_t    Tlm_Publish(const char *topic, const char *buf, uint16_t len, uint32_t seq);
static void       Tlm_PollAck(void);
static void       Tlm_ServicePending(void);
static const char *Tlm_FindValue(const char *json, const char *key, char *out, uint32_t cap);
static void       Tlm_Log(uint8_t force);
static void       Tlm_Task(void *arg);
static void       Tlm_DhtTask(void *arg);

/* --------------------------------------------------------------------------- */
/* 小工具                                                                       */
/* --------------------------------------------------------------------------- */

/**
  * @brief  取当前 tick 计数，作为超时与节拍的统一时基。
  *
  * @param  无
  *   
  * @retval 当前系统 tick（1 tick = 1 ms）
  */
static TickType_t Tlm_Now(void)
{
    return xTaskGetTickCount();
}

/**
  * @brief  32 位 FNV-1a 哈希，用于把 UID 与上电周期计数压成 boot_id。
  *
  * @param  data  参与哈希的字节
  * @param  len   字节数
  *   
  * @retval 哈希结果
  */
static uint32_t Tlm_Hash32(const uint8_t *data, uint32_t len)
{
    uint32_t h = 2166136261UL;
    uint32_t i;

    for (i = 0U; i < len; i++)
    {
        h ^= (uint32_t)data[i];
        h *= 16777619UL;
    }

    return h;
}

/**
  * @brief  在 RTC 备份域里把"启动计数"加一，得到本次启动的序号。
  *
  * @param  无
  *   
  * @retval 本次启动的计数（首次启动或备份域掉电后为 1）
  */
static uint32_t Tlm_BumpBootCount(void)
{
    uint32_t cnt;

    /* 备份寄存器在 RTC 域：软件复位、看门狗复位都不会清，
       所以这里的计数能保证这几种复位各自拿到不同的值；
       备份域本身掉电（首次上电/换电池）时退回从 1 开始。 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_PWR, ENABLE);
    PWR_BackupAccessCmd(ENABLE);

    if (RTC_ReadBackupRegister(TLM_BKP_MAGIC) == TLM_BOOT_MAGIC)
    {
        cnt = RTC_ReadBackupRegister(TLM_BKP_COUNT) + 1UL;
    }
    else
    {
        cnt = 1UL;
    }

    RTC_WriteBackupRegister(TLM_BKP_MAGIC, TLM_BOOT_MAGIC);
    RTC_WriteBackupRegister(TLM_BKP_COUNT, cnt);
    PWR_BackupAccessCmd(DISABLE);

    return cnt;
}

/**
  * @brief  用片内 RNG 取随机数（寄存器直连，不依赖库文件 stm32f4xx_rng.c 是否参与编译）。
  *
  * @param  dst    输出缓冲，按需写 dst[0..count-1]
  * @param  count  需要的 32 位字个数（1 或 2）
  *   
  * @retval 实际取到的字数；0 = DWT 未就绪 / 超时 / 种子错误
  *
  * @note   每次调用都会开关一次 RNG 时钟，重新播种约需几十 us，只在启动时用。
  */
static uint8_t Tlm_ReadRng(uint32_t *dst, uint8_t count)
{
    uint8_t  got = 0U;
    uint8_t  retry;
    uint32_t t0;
    uint32_t sr;

    if ((dst == NULL) || (count == 0U) || (Dwt_IsReady() == 0U))
    {
        return 0U;
    }

    RCC->AHB2ENR |= TLM_RNG_AHB2EN_BIT;
    (void)RCC->AHB2ENR;                  /* 读回，保证时钟已真正打开 */
    TLM_RNG_CR = TLM_RNG_CR_RNGEN;       /* 不使能中断，只轮询 DRDY */

    for (retry = 0U; (retry < 3U) && (got < count); retry++)
    {
        t0 = Dwt_GetCycles();
        while ((uint32_t)(Dwt_GetCycles() - t0) < TLM_RNG_TIMEOUT_CYC)
        {
            sr = TLM_RNG_SR;

            /* 先判错误再取数据，且“当前状态”与“锁存”都要查：
                 SECS/CECS 是只读的当前状态，SR 里清不掉；
                 SEIS/CEIS 是 SR 里的锁存位，本寄存器内写 0 即可清除。
               漏查锁存位会把已经离场、但仍挂着的错误当成正常数据（RM0090 §24.4）。
               两类错误的处置不同：种子错误可以靠关断再使能 RNGEN 重新播种清除；
               时钟错误（CECS）反映的是 RNG 时钟本身不满足要求，重启 RNGEN 修不了，
               只能清锁存位后重试，时钟源问题要在系统时钟侧解决。 */
            if ((sr & (TLM_RNG_SR_SECS | TLM_RNG_SR_CECS |
                       TLM_RNG_SR_SEIS | TLM_RNG_SR_CEIS)) != 0U)
            {
                TLM_RNG_SR = sr & ~(TLM_RNG_SR_SEIS | TLM_RNG_SR_CEIS);  /* 写 0 清两个锁存位 */
                got = 0U;                    /* 已取到的部分样本一并作废 */

                if ((sr & (TLM_RNG_SR_SECS | TLM_RNG_SR_SEIS)) != 0U)
                {
                    TLM_RNG_CR = 0U;
                    TLM_RNG_CR = TLM_RNG_CR_RNGEN;   /* 种子错误：关断后重新使能才重新播种 */
                }
                break;                       /* 本轮作废，进下一轮重试 */
            }

            if ((sr & TLM_RNG_SR_DRDY) != 0U)
            {
                dst[got] = TLM_RNG_DR;
                got++;
                if (got >= count)
                {
                    break;
                }
            }
        }
    }

    TLM_RNG_CR = 0U;
    RCC->AHB2ENR &= ~TLM_RNG_AHB2EN_BIT;

    return got;
}

/**
  * @brief  生成本次启动的 boot_id（16 位十六进制），网络重连时不再改变。
  *  
  * @param  无
  *   
  * @retval 无
  */
static void Tlm_MakeBootId(void)
{
    uint8_t  seed[28];
    uint32_t uid0 = *(const volatile uint32_t *)(TLM_UID_ADDR + 0U);
    uint32_t uid1 = *(const volatile uint32_t *)(TLM_UID_ADDR + 4U);
    uint32_t uid2 = *(const volatile uint32_t *)(TLM_UID_ADDR + 8U);
    uint32_t cnt;
    uint32_t rng[2];
    uint8_t  rng_ok;
    uint32_t cyc;
    uint32_t phase;
    uint32_t h1;
    uint32_t h2;
    uint32_t i;

    cnt = Tlm_BumpBootCount();

    /* DWT 周期计数每次上电都从 0 开始，单靠它区分不了复位，只当附加熵 */
    if (Dwt_IsReady() == 0U)
    {
        Dwt_Init();
    }
    cyc = (Dwt_IsReady() != 0U) ? Dwt_GetCycles() : 0UL;

    /* SysTick 自由递减计数器：读到的相位随启动时序抖动，冷上电时提供额外区分度 */
    phase = SysTick->VAL;

    /* 主路径：片内 RNG 取两个随机字，冷上电/热复位都不依赖任何持久存储。
       取不到就退回“备份域计数 + DWT + SysTick 相位”，并把失败标志留给日志，
       绝不静默当成正常（T022-R01）。 */
    rng[0] = 0UL;
    rng[1] = 0UL;
    rng_ok = Tlm_ReadRng(rng, 2U);
    g_app_telemetry_rng_ok = (rng_ok == 2U) ? 1U : 0U;
    if (g_app_telemetry_rng_ok == 0U)
    {
        /* 失败时这里只是把种子填满，boot_id 仍会生成；
           但 g_app_telemetry_rng_ok = 0 会让上传整体暂停（见 Tlm_Publish），
           避免用可能重复的 ID 去撞服务端的 (boot_id, seq) 判重。 */
        rng[0] = phase;
        rng[1] = cyc ^ 0x5A5A5A5AUL;
    }

    for (i = 0U; i < 4U; i++)
    {
        seed[i]       = (uint8_t)(uid0 >> (8U * i));
        seed[4U + i]  = (uint8_t)(uid1 >> (8U * i));
        seed[8U + i]  = (uint8_t)(uid2 >> (8U * i));
        seed[12U + i] = (uint8_t)(cnt >> (8U * i));
        seed[16U + i] = (uint8_t)(rng[0] >> (8U * i));
        seed[24U + i] = (uint8_t)(rng[1] >> (8U * i));
        seed[20U + i] = (uint8_t)(cyc >> (8U * i));
    }

    h1 = Tlm_Hash32(seed, (uint32_t)sizeof(seed));
    h2 = Tlm_Hash32(&seed[5], (uint32_t)sizeof(seed) - 5U);  /* 换一段再哈希，凑成 64 位 */
    if ((h1 == 0UL) && (h2 == 0UL))
    {
        h1 = 0x9E3779B9UL;              /* 极端情况下避免出现全零 boot_id */
    }

    (void)snprintf(g_app_telemetry_boot_id, sizeof(g_app_telemetry_boot_id),
                   "%08lX%08lX", (unsigned long)h1, (unsigned long)h2);
}

/**
  * @brief  有界字符串拷贝，保证目标以 0 结尾。
  *
  * @param  dst  目标缓冲
  * @param  cap  目标容量（含结束符）
  * @param  src  源字符串
  *   
  * @retval 无
  */
static void Tlm_CopyStr(char *dst, uint32_t cap, const char *src)
{
    uint32_t i = 0U;

    if ((dst == NULL) || (cap == 0U))
    {
        return;
    }
    if (src != NULL)
    {
        while ((i + 1U < cap) && (src[i] != '\0'))
        {
            dst[i] = src[i];
            i++;
        }
    }
    dst[i] = '\0';
}

/**
  * @brief  从订阅主题 devices/{id}/ack 反推 device_id，并拼出上报与状态主题。
  *
  * @param  无
  *   
  * @retval 无
  */
static void Tlm_ParseTopics(void)
{
    const char *sub = APP_NET_MQTT_SUB_TOPIC;
    const char *p;
    uint32_t    len;

    s_topic_ok = 0U;

    if ((sub == NULL) || (strncmp(sub, TLM_TOPIC_PREFIX, TLM_TOPIC_PREFIX_LEN) != 0))
    {
        return;
    }

    p = sub + TLM_TOPIC_PREFIX_LEN;
    len = 0U;
    while ((p[len] != '\0') && (p[len] != '/'))
    {
        len++;
    }
    if ((len == 0U) || (len > APP_TELEMETRY_DEVICE_ID_MAX))
    {
        return;
    }

    (void)snprintf(s_dev_id, sizeof(s_dev_id), "%.*s", (int)len, p);
    (void)snprintf(s_pub_topic, sizeof(s_pub_topic), "devices/%s/telemetry", s_dev_id);
    (void)snprintf(s_status_topic, sizeof(s_status_topic), "devices/%s/status", s_dev_id);
#if (APP_TELEMETRY_GNSS_ENABLE != 0)
    (void)snprintf(s_gnss_topic, sizeof(s_gnss_topic), "devices/%s/gnss", s_dev_id);
#endif
    Tlm_CopyStr(s_ack_topic, sizeof(s_ack_topic), sub);
    s_topic_ok = 1U;
}

/**
  * @brief  把整数限制在闭区间内。
  *
  * @param  v   原值
  * @param  lo  下限
  * @param  hi  上限
  *   
  * @retval 限制后的值
  */
static int32_t Tlm_Clamp(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo)
    {
        return lo;
    }
    if (v > hi)
    {
        return hi;
    }
    return v;
}

/**
  * @brief  把 0.1 RPM 定点值换算成协议要求的整数 r/min。
  *
  * @param  rpm_x10  0.1 RPM 定点值
  *   
  * @retval 整数 r/min（负值表示反转）
  */
static int32_t Tlm_RpmFromX10(int16_t rpm_x10)
{
    int32_t v = (int32_t)rpm_x10;

    /* 四舍五入到 1 r/min，避免 0.5 以下被截断成 0 而看不出转动 */
    if (v >= 0)
    {
        v = (v + 5) / 10;
    }
    else
    {
        v = (v - 5) / 10;
    }

    return Tlm_Clamp(v, -32767, 32767);
}

/**
  * @brief  把带符号占空比换算成协议要求的 0..100（方向由 rpm 符号表达）。
  *
  * @param  duty  -100..100 的占空比
  *   
  * @retval 0..100 的占空比
  */
static int32_t Tlm_PwmFromDuty(int16_t duty)
{
    int32_t v = (int32_t)duty;

    if (v < 0)
    {
        v = -v;
    }

    return Tlm_Clamp(v, 0, 100);
}

/**
  * @brief  把角度（度）换算成 0.1° 定点整数并限制范围。
  *
  * @param  deg  角度，单位度
  * @param  lo   定点下限
  * @param  hi   定点上限
  *   
  * @retval 0.1° 定点整数
  */
static int32_t Tlm_AngleX10(float deg, int32_t lo, int32_t hi)
{
    float  v = deg * 10.0f;
    int32_t out;

    if (v >= 0.0f)
    {
        out = (int32_t)(v + 0.5f);
    }
    else
    {
        out = (int32_t)(v - 0.5f);
    }

    return Tlm_Clamp(out, lo, hi);
}

/**
  * @brief  把航向角归一化到 0..3600（0.1°）。
  *
  * @param  deg  航向角，单位度，可为负值或超过 360
  *   
  * @retval 0..3600 的 0.1° 定点值
  */
static int32_t Tlm_YawX10(float deg)
{
    float v = deg;

    while (v < 0.0f)
    {
        v += 360.0f;
    }
    while (v >= 360.0f)
    {
        v -= 360.0f;
    }

    return Tlm_AngleX10(v, 0, 3600);
}

/**
 * @brief  向固定缓冲追加格式化文本
 *
 * @param[in]     buf  目标缓冲
 * @param[in]     cap  缓冲容量
 * @param[in]     used  已用长度
 * @param[in]     fmt  printf 风格格式串
 * @param[in]     ...  格式参数
 *
 * @retval 追加后的长度；空间不足时原样返回 used
 */
static int Tlm_Append(char *buf, uint32_t cap, int used, const char *fmt, ...)
{
    va_list ap;
    int     n;

    if ((used < 0) || ((uint32_t)used >= cap))
    {
        return -1;
    }

    va_start(ap, fmt);
    n = vsnprintf(buf + used, (size_t)(cap - (uint32_t)used), fmt, ap);
    va_end(ap);

    if ((n < 0) || ((uint32_t)(used + n) >= cap))
    {
        return -1;
    }

    return used + n;
}

/* --------------------------------------------------------------------------- */
/* 采集                                                                         */
/* --------------------------------------------------------------------------- */

/**
  * @brief  读一次 DHT11 并刷新缓存；失败立即置 dht_ok=0，不把旧值当新值上报。
  *
  * @param  now  当前 tick
  *   
  * @retval 无
  */
/**
  * @brief  事务轮询回调：让出 CPU 一个 tick。
  *
  * @param  ms  让出的毫秒数（驱动固定传 1）
  *   
  * @retval 无
  *
  * @note   物理时序由 TIM6（起始 20 ms 硬件释放）与 EXTI9（40 bit 边沿捕获）
  *         保证，这里只负责让出 CPU，不忙等、不挂起调度器（T026-R01/R03）。
  */
static void Tlm_DhtWaitMs(uint32_t ms)
{
    if (ms == 0U)
    {
        ms = 1U;
    }

    vTaskDelay(pdMS_TO_TICKS(ms));
}

/**
  * @brief  读一次 DHT11，成功/失败都写进统计与共享缓存（独立任务调用）。
  *
  * @param  now  当前 tick
  *   
  * @retval 无
  */
static void Tlm_ReadDht(TickType_t now)
{
    DHT11_Data_t    data;
    DHT11_Status_t  status;

    status = DHT11_Read(&data);

    if (status == DHT11_STATUS_OK)
    {
        /* 先在栈上算好再进临界区：临界区里只做赋值，尽量短 */
        int32_t t = Tlm_Clamp((int32_t)data.temperature_x10 / 10, -40, 80);
        int32_t h = Tlm_Clamp((int32_t)data.humidity_x10 / 10, 0, 100);

        taskENTER_CRITICAL();
        s_dht_t       = t;
        s_dht_h       = h;
        s_dht_ok      = 1U;
        s_dht_seen    = 1U;
        s_dht_ok_tick = now;
        s_stats.dht_reads++;
        s_stats.dht_ok++;
        taskEXIT_CRITICAL();

        /* 实测值打印：0.1 单位拆成整数与小数位，不链接浮点 printf。
           负温度先取符号再打绝对值，避免 -3/10 == 0 打成 "0.-3"。 */
#if (APP_TELEMETRY_TEXT_ENABLE != 0)
        {
            int32_t     t10  = (int32_t)data.temperature_x10;
            const char *sign = (t10 < 0) ? "-" : "";
            int32_t     tabs = (t10 < 0) ? -t10 : t10;

            (void)snprintf(s_dht_log, sizeof(s_dht_log), TLM_L_DHTOK,
                           sign,
                           (long)(tabs / 10), (long)(tabs % 10),
                           (long)(data.humidity_x10 / 10U), (long)(data.humidity_x10 % 10U));
            App_Log_Raw(s_dht_log);
        }
#endif
    }
    else
    {
        taskENTER_CRITICAL();
        s_dht_ok = 0U;
        s_stats.dht_reads++;
        s_stats.dht_fail++;
        taskEXIT_CRITICAL();

        /* 失败不再补发“总线活动探针”：探针本身要关中断采样 4 ms，会与 UART5
         * 的 RXNE 接收抢时间（T026-R02）。失败证据改为统计里的 stage /
         * fall_count / ack_delay_us，由屏幕或 Watch 判读。 */

#if (APP_TELEMETRY_TEXT_ENABLE != 0)
        {
            DHT11_Stats_t st;

            DHT11_GetStats(&st);
            (void)snprintf(s_dht_log, sizeof(s_dht_log), TLM_L_DHTFAIL,
                           (unsigned int)status, (unsigned int)st.raw_len,
                           (unsigned int)st.bit_index, (unsigned int)st.stage,
                           (unsigned int)st.raw[0], (unsigned int)st.raw[1],
                           (unsigned int)st.raw[2], (unsigned int)st.raw[3],
                           (unsigned int)st.raw[4]);
            App_Log_Raw(s_dht_log);
        }
#endif
    }
}

/**
  * @brief  采集一次完整快照：电机、温湿度、姿态（全部只读，不触发任何采样）。
  *
  * @param  out  输出快照
  * @param  now  当前 tick
  *   
  * @retval 无
  */
static void Tlm_Collect(Tlm_Sample_t *out, TickType_t now)
{
    uint32_t age_s;
    TickType_t dht_age;
    App_MotorCtrl_Snapshot_t mot;
    uint8_t  mot_ok;

    /* ---- 电机：整块读 app_MotorCtrl 发布的一致快照（T026-R05），
     *      不再逐个读全局量，避免 B/C 两路拼出跨拍组合 ---- */
    mot_ok = App_MotorCtrl_GetSnapshot(&mot);
    if (mot_ok == 0U)
    {
        mot.b_rpm_x10 = 0;
        mot.c_rpm_x10 = 0;
        mot.b_duty = 0;
        mot.c_duty = 0;
        mot.b_target_rpm = 0;
        mot.c_target_rpm = 0;
        mot.b_flt = 0U;
        mot.c_flt = 0U;
        mot.b_vld = 0U;
        mot.c_vld = 0U;
        mot.motor_on = 0U;
    }

    out->b_rpm = Tlm_RpmFromX10(mot.b_rpm_x10);
    out->c_rpm = Tlm_RpmFromX10(mot.c_rpm_x10);
    out->b_pwm = Tlm_PwmFromDuty(mot.b_duty);
    out->c_pwm = Tlm_PwmFromDuty(mot.c_duty);
    out->b_en  = (uint8_t)(mot.motor_on != 0U ? 1U : 0U);

    /* ---- 闭环给定与保护状态：同一份快照 ----
     * T026 起 B、C 两路都闭环，两路各有一组目标/故障/采样有效性；
     * 服务器看 *_tgt 与 *_rpm 的差值就是该路 PI 的跟随误差，
     * *_flt 是该路锁存的故障码（见 App_MotorCtrl_Fault_t，0 表示无故障），
     * *_vld 是该路编码器样本有效，用来区分“正常停车”和“编码器断线”。 */
    out->b_tgt_rpm = Tlm_Clamp((int32_t)mot.b_target_rpm, -1000, 1000);
    out->b_flt = Tlm_Clamp((int32_t)mot.b_flt, 0, 99);
    out->b_vld = (uint8_t)((mot.b_vld != 0U) ? 1U : 0U);
    out->c_tgt_rpm = Tlm_Clamp((int32_t)mot.c_target_rpm, -1000, 1000);
    out->c_flt = Tlm_Clamp((int32_t)mot.c_flt, 0, 99);
    out->c_vld = (uint8_t)((mot.c_vld != 0U) ? 1U : 0U);

    /* ---- 温湿度：读 DHT 任务刷新的缓存。缓存由另一个任务写，整段进临界区一次取走，
     *      避免读到"ok=1 但 t/h 还是上一轮"的半新半旧组合。
     *      成功过才给 age，失败时 ok=0 并保留 age 供页面显示"多久没采到"。 ---- */
    taskENTER_CRITICAL();
    age_s = 0U;
    if (s_dht_seen != 0U)
    {
        dht_age = (TickType_t)(now - s_dht_ok_tick);
        age_s   = (uint32_t)(dht_age / (TickType_t)portTICK_PERIOD_MS) / 1000U;
    }
    if (age_s > (uint32_t)APP_TELEMETRY_DHT_TIMEOUT_S)
    {
        s_dht_ok = 0U;                      /* 太久没采到，旧值一律不认 */
    }
    out->dht_age_s = (int32_t)Tlm_Clamp((int32_t)age_s, 0, 3600);
    out->dht_ok    = s_dht_ok;
    out->dht_t     = s_dht_t;
    out->dht_h     = s_dht_h;
    taskEXIT_CRITICAL();

    /* ---- 姿态：online + 有新帧 + 未超时 + 帧里确实带欧拉角 ---- */
    App_Imu_GetSnapshot(&s_imu_snap);
    out->imu_ok = 0U;
    out->imu_pitch = 0;
    out->imu_roll  = 0;
    out->imu_yaw   = 0;
    /* 姿态年龄：从来没收到过帧时给 -1（区别于“刚收到，age=0”），
     * 否则按 ms 夹到 1 小时以内，避免 0xFFFFFFFF 这类哨兵值直接进 JSON。 */
    out->imu_age_ms = (s_imu_snap.has_frame != 0U)
                      ? Tlm_Clamp((int32_t)s_imu_snap.age_ms, 0, 3600000)
                      : -1;

    if ((s_imu_snap.online != 0U) && (s_imu_snap.has_frame != 0U) &&
        (s_imu_snap.age_ms <= (uint32_t)APP_TELEMETRY_IMU_TIMEOUT_MS) &&
        ((s_imu_snap.frame.valid_mask & IMU_F_EULER) != 0U))
    {
        out->imu_ok    = 1U;
        /* Imu.h 约定 euler[3] 的顺序是 pitch、roll、yaw（单位 deg） */
        out->imu_pitch = Tlm_AngleX10(s_imu_snap.frame.euler[0], -1800, 1800);
        out->imu_roll  = Tlm_AngleX10(s_imu_snap.frame.euler[1], -1800, 1800);
        out->imu_yaw   = Tlm_YawX10(s_imu_snap.frame.euler[2]);
    }
    else
    {
        s_stats.imu_invalid++;
    }

#if (APP_TELEMETRY_GNSS_ENABLE != 0)
    /* GNSS 字段单独取：GNSS 上报路径也要刷新这几个字段，但不应重复做 DHT/IMU 采集
     * （重复采集会让 imu_invalid 之类的计数翻倍） */
    Tlm_CollectGps(out);
#endif
}

#if (APP_TELEMETRY_GNSS_ENABLE != 0)
/**
  * @brief  度 → 微度（1e-6°），四舍五入。
  *
  * @note   直接截断会系统性偏小半个微度（约 5 cm）并且能在地图上看出来是固定偏置，
  *         所以这里加 0.5 再取整；上报与位移判据必须用同一个函数，否则抖动会误触发补发。
  *
  * @param  deg  十进制度
  *
  * @retval 微度整数
  */
static int32_t Tlm_DegToUdeg(double deg)
{
    if (deg >= 0.0)
    {
        return (int32_t)((deg * 1000000.0) + 0.5);
    }
    return (int32_t)((deg * 1000000.0) - 0.5);
}

/**
  * @brief  读 GNSS 快照并换算成定点整数（只填 gps_* 字段）。
  *
  * @note   1) 只在 fix_valid!=0 时换算坐标：未定位时快照里的坐标本来就是 0，若照样
  *            下发，地图会把它画到几内亚湾（0°N 0°E），比不发更糟；
  *         2) 微度/厘米/毫度都在 int32 范围内（±180e6 / ±2.1e9）。
  *
  * @param  out  输出快照
  *
  * @retval 无
  */
static void Tlm_CollectGps(Tlm_Sample_t *out)
{
    App_Gnss_GetSnapshot(&s_gps_snap);

    out->gps_link      = s_gps_snap.gnss.link_alive;
    out->gps_valid     = s_gps_snap.gnss.fix_valid;
    out->gps_kind      = s_gps_snap.gnss.fix_kind;
    out->gps_sats      = s_gps_snap.gnss.satellites;
    out->gps_age_ms    = s_gps_snap.gnss.position_age_ms;
    out->gps_hdop_x100 = (uint16_t)Tlm_Clamp((int32_t)(s_gps_snap.gnss.hdop * 100.0f),
                                             0, 65535);

    if (out->gps_valid != 0U)
    {
        out->gps_lat_udeg = Tlm_DegToUdeg(s_gps_snap.gnss.latitude_deg);
        out->gps_lon_udeg = Tlm_DegToUdeg(s_gps_snap.gnss.longitude_deg);
        out->gps_alt_cm   = (int32_t)(s_gps_snap.gnss.altitude_m * 100.0f);
        out->gps_spd_cms  = (int32_t)(s_gps_snap.gnss.speed_mps * 100.0f);
        out->gps_cog_mdeg = Tlm_Clamp((int32_t)(s_gps_snap.gnss.course_deg * 1000.0f),
                                      0, 360000);
    }
    else
    {
        out->gps_lat_udeg = 0;
        out->gps_lon_udeg = 0;
        out->gps_alt_cm   = 0;
        out->gps_spd_cms  = 0;
        out->gps_cog_mdeg = 0;
    }
}
#endif

/* --------------------------------------------------------------------------- */
/* 组包                                                                         */
/* --------------------------------------------------------------------------- */

/**
 * @brief  组装一帧遥测 JSON
 *
 * @param[in]     s  采样快照
 * @param[in]     seq  帧序号
 * @param[in]     uptime_s  开机秒数
 * @param[out]     buf  输出缓冲
 * @param[in]     cap  缓冲容量
 *
 * @retval 写入长度；<= 0 表示缓冲不足
 */
static int Tlm_BuildTelemetry(const Tlm_Sample_t *s, uint32_t seq, uint32_t uptime_s,
                              char *buf, uint32_t cap)
{
    int used = 0;

    used = Tlm_Append(buf, cap, used,
                      "{\"schema_version\":%u,\"device_id\":\"%s\",\"boot_id\":\"%s\","
                      "\"seq\":%lu,\"uptime_s\":%lu",
                      (unsigned)APP_TELEMETRY_SCHEMA_VERSION,
                      s_dev_id, g_app_telemetry_boot_id,
                      (unsigned long)seq, (unsigned long)uptime_s);
    if (used < 0)
    {
        return -1;
    }

    used = Tlm_Append(buf, cap, used,
                      ",\"b_rpm\":%ld,\"b_pwm\":%ld,\"b_en\":%u"
                      ",\"c_rpm\":%ld,\"c_pwm\":%ld",
                      (long)s->b_rpm, (long)s->b_pwm, (unsigned)s->b_en,
                      (long)s->c_rpm, (long)s->c_pwm);
    if (used < 0)
    {
        return -1;
    }

    /* 闭环给定与保护状态（B、C 各一组三件套）：*_tgt=目标转速(r/min)、
     * *_flt=该路锁存故障码、*_vld=该路编码器样本有效。
     * 字段名取短是为压进 384 B 上限，映射见 readme 第十五节。 */
    used = Tlm_Append(buf, cap, used,
                      ",\"b_tgt\":%ld,\"b_flt\":%ld,\"b_vld\":%u"
                      ",\"c_tgt\":%ld,\"c_flt\":%ld,\"c_vld\":%u",
                      (long)s->b_tgt_rpm, (long)s->b_flt, (unsigned)s->b_vld,
                      (long)s->c_tgt_rpm, (long)s->c_flt, (unsigned)s->c_vld);
    if (used < 0)
    {
        return -1;
    }

    used = Tlm_Append(buf, cap, used, ",\"dht_ok\":%u", (unsigned)s->dht_ok);
    if (used < 0)
    {
        return -1;
    }
    /* dht_ok=1 必定带数值：没有 compact 分支，契约里不存在“ok=1 但没数值”的帧 */
    if (s->dht_ok != 0U)
    {
        used = Tlm_Append(buf, cap, used, ",\"dht_t\":%ld,\"dht_h\":%ld",
                          (long)s->dht_t, (long)s->dht_h);
        if (used < 0)
        {
            return -1;
        }
    }

    used = Tlm_Append(buf, cap, used, ",\"dht_age_s\":%ld", (long)s->dht_age_s);
    if (used < 0)
    {
        return -1;
    }

    /* 姿态年龄独立上报：先于 imu_ok 发出，imu_ok=0 时它依然在，
     * -1 表示从未收到过姿态帧，其余为 0..3600000 ms。 */
    used = Tlm_Append(buf, cap, used, ",\"iage\":%ld", (long)s->imu_age_ms);
    if (used < 0)
    {
        return -1;
    }

    used = Tlm_Append(buf, cap, used, ",\"imu_ok\":%u", (unsigned)s->imu_ok);
    if (used < 0)
    {
        return -1;
    }
    if (s->imu_ok != 0U)
    {
        used = Tlm_Append(buf, cap, used,
                          ",\"imu_pitch\":%ld,\"imu_roll\":%ld,\"imu_yaw\":%ld",
                          (long)s->imu_pitch, (long)s->imu_roll, (long)s->imu_yaw);
        if (used < 0)
        {
            return -1;
        }
    }

    used = Tlm_Append(buf, cap, used, "}");
    if (used < 0)
    {
        return -1;
    }

    return used;
}

/**
  * @brief  拼一条状态心跳（发往 devices/{id}/status），可不带传感器字段。
  *
  * @param  seq       本条报文的序号
  * @param  uptime_s  开机秒数
  * @param  buf       输出缓冲
  * @param  cap       缓冲容量（含结束符）
  *   
  * @retval 报文长度；-1 表示超长或失败
  */
static int Tlm_BuildHeartbeat(uint32_t seq, uint32_t uptime_s, char *buf, uint32_t cap)
{
    int used;

    used = Tlm_Append(buf, cap, 0,
                      "{\"schema_version\":%u,\"device_id\":\"%s\",\"boot_id\":\"%s\","
                      "\"seq\":%lu,\"type\":\"heartbeat\",\"state\":\"heartbeat\","
                      "\"uptime_s\":%lu,\"firmware_version\":\"%s\"}",
                      (unsigned)APP_TELEMETRY_SCHEMA_VERSION,
                      s_dev_id, g_app_telemetry_boot_id,
                      (unsigned long)seq, (unsigned long)uptime_s,
                      APP_FW_VERSION);
    if (used < 0)
    {
        return -1;
    }

    return used;
}

#if (APP_TELEMETRY_GNSS_ENABLE != 0)
/**
  * @brief  判断这一拍是否到 GNSS 上报时刻。
  *
  * @note   第一版只做固定 5 s 周期：位移补发要按纬度把微度换算成米（1 微度纬度
  *         约 11 cm，经度还要乘 cos(lat)），而且静止时定位抖动会误触发补发；
  *         先把固定周期与单槽调度跑稳，再加按米的位移触发。
  *
  * @param  uptime_s  真实 RTOS 开机秒数（`Tlm_Now()/configTICK_RATE_HZ`），
  *                   不用任务循环计数 tick_s，否则漏拍会让相位漂移。
  *
  * @retval 1 = 该发；0 = 本拍不发
  */
static uint8_t Tlm_GnssDue(uint32_t uptime_s)
{
    /* 定时拍：uptime_s 单调递增，按周期取模，不依赖启动时刻对齐 */
    if ((uptime_s % (uint32_t)APP_TELEMETRY_GNSS_PERIOD_S) == 0U)
    {
        return 1U;
    }

    return 0U;
}

/**
  * @brief  拼一条 GNSS 位置报文（发往 devices/{id}/gnss）。
  *
  * @note   无有效定位时不带坐标字段，只带 link/fix/sats/hdop/age_ms，
  *         让服务器能把“模块在线但没星”和“模块断线”区分开。
  *
  * @param  s         采集快照
  * @param  seq       本条报文序号
  * @param  uptime_s  开机秒数
  * @param  buf       输出缓冲
  * @param  cap       缓冲容量（含结束符）
  *
  * @retval 报文长度；-1 表示超长或失败
  */
static int Tlm_BuildGnss(const Tlm_Sample_t *s, uint32_t seq, uint32_t uptime_s,
                         char *buf, uint32_t cap)
{
    int used = 0;

    used = Tlm_Append(buf, cap, used,
                      "{\"schema_version\":1,\"device_id\":\"%s\",\"boot_id\":\"%s\","
                      "\"seq\":%lu,\"uptime_s\":%lu,\"type\":\"gnss\","
                      "\"link\":%u,\"fix\":%u,\"kind\":%u,\"sats\":%u,"
                      "\"hdop\":%u,\"age_ms\":%lu",
                      s_dev_id, g_app_telemetry_boot_id,
                      (unsigned long)seq, (unsigned long)uptime_s,
                      (unsigned)s->gps_link, (unsigned)s->gps_valid,
                      (unsigned)s->gps_kind, (unsigned)s->gps_sats,
                      (unsigned)s->gps_hdop_x100, (unsigned long)s->gps_age_ms);
    if (used < 0)
    {
        return -1;
    }

    if (s->gps_valid != 0U)
    {
        used = Tlm_Append(buf, cap, used,
                          ",\"lat\":%ld,\"lon\":%ld,\"alt_cm\":%ld,\"spd_cms\":%ld,"
                          "\"cog_mdeg\":%ld",
                          (long)s->gps_lat_udeg, (long)s->gps_lon_udeg,
                          (long)s->gps_alt_cm, (long)s->gps_spd_cms,
                          (long)s->gps_cog_mdeg);
        if (used < 0)
        {
            return -1;
        }
    }

    used = Tlm_Append(buf, cap, used, "}");
    if (used < 0)
    {
        return -1;
    }

    return used;
}
#endif

/* --------------------------------------------------------------------------- */
/* 发送与 ACK                                                                   */
/* --------------------------------------------------------------------------- */

/**
  * @brief  交给 app_Net 发送；成功时把报文原文留在单槽里等 ACK。
  *
  * @param  topic  主题
  * @param  buf    报文
  * @param  len    长度
  * @param  seq    报文序号
  * 
  * @retval 1 = 已交给网络；0 = 未发出（未就绪/忙/太长）
  */
static uint8_t Tlm_Publish(const char *topic, const char *buf, uint16_t len, uint32_t seq)
{
    App_Net_PubResult_t r;

    /* 超过发布槽上限就不发：宁可丢这一拍，也不发半截报文让后端整条拒收 */
    if ((len == 0U) || (len > APP_TELEMETRY_PAYLOAD_MAX))
    {
        s_stats.tx_drop++;
        return 0U;
    }

    r = App_Net_Publish(topic, (const uint8_t *)buf, len);
    if (r == APP_NET_PUB_OK)
    {
        s_stats.tx_new++;
        (void)memcpy(s_pend, buf, len);
        s_pend[len] = '\0';
        s_pend_len  = len;
        Tlm_CopyStr(s_pend_topic, sizeof(s_pend_topic), topic);
        s_pend_seq    = seq;
        s_pend_tick   = Tlm_Now();
        s_pend_born   = s_pend_tick;     /* 总等待从这里起算，重发不重置 */
        s_pend_retry  = 0U;
        s_pend_active = 1U;
        return 1U;
    }

    if (r == APP_NET_PUB_BUSY)
    {
        s_stats.pub_busy++;
    }
    else if (r == APP_NET_PUB_NOT_READY)
    {
        s_stats.tx_skip++;   /* 网络还没就绪：这一拍本就不该发，不算丢包 */
    }
    else
    {
        s_stats.tx_drop++;
    }

    return 0U;
}

/**
  * @brief  从 JSON 文本里取一个字符串字段的值（不引第三方解析库）。
  *
  * @param  json  JSON 文本
  * @param  key   字段名，含引号，例如 "\"status\":"
  * @param  out   输出缓冲
  * @param  cap   输出容量
  *   
  * @retval 找到时返回 out，否则返回 NULL
  */
static const char *Tlm_FindValue(const char *json, const char *key, char *out, uint32_t cap)
{
    const char *p;
    const char *q;
    uint32_t    i = 0U;

    if ((json == NULL) || (key == NULL) || (out == NULL) || (cap == 0U))
    {
        return NULL;
    }

    p = strstr(json, key);
    if (p == NULL)
    {
        return NULL;
    }
    p += strlen(key);

    if (*p == '"')
    {
        p++;
        q = strchr(p, '"');
        if (q == NULL)
        {
            return NULL;
        }
        while ((p + i < q) && (i + 1U < cap))
        {
            out[i] = p[i];
            i++;
        }
        out[i] = '\0';
        return out;
    }

    /* 数字：取到下一个非数字字符 */
    while ((p[i] != '\0') && (p[i] != ',') && (p[i] != '}') && (i + 1U < cap))
    {
        out[i] = p[i];
        i++;
    }
    out[i] = '\0';

    return (i == 0U) ? NULL : out;
}

/**
  * @brief  读一条下行消息：只处理 devices/{id}/ack 上的 telemetry_ack。
  *
  * @param  无
  *   
  * @retval 无
  */
static void Tlm_PollAck(void)
{
    uint32_t    rx;
    uint16_t    n;
    char        topic[APP_NET_PUB_TOPIC_MAX];
    char        field[24];
#if (APP_TELEMETRY_TEXT_ENABLE != 0)
    char        reason[24];     /* 只用于拒收日志；关掉文本时不参与任何判断 */
#endif
    uint32_t    seq;

    rx = g_app_net_rx_msgs;
    if (rx == s_last_rx_msgs)
    {
        return;
    }
    s_last_rx_msgs = rx;

    n = App_Net_GetLastMessage((uint8_t *)s_ack_buf, (uint16_t)TLM_ACK_BUF_MAX,
                               topic, (uint16_t)sizeof(topic));
    if (n == 0U)
    {
        return;
    }
    /* 必须按"本次实际长度"截断：只写固定尾字节的话，短 ACK 会继续扫到
       上一条长 ACK 的旧内容，缺字段被旧数据补全。 */
    if (n > (uint16_t)TLM_ACK_BUF_MAX)
    {
        n = (uint16_t)TLM_ACK_BUF_MAX;
    }
    s_ack_buf[n] = '\0';

    if (s_topic_ok == 0U)
    {
        return;
    }
    if (strcmp(topic, s_ack_topic) != 0)
    {
        return;                             /* 不是 ack 主题，忽略 */
    }
    if (strstr(s_ack_buf, "\"type\":\"telemetry_ack\"") == NULL)
    {
        return;
    }
    if (Tlm_FindValue(s_ack_buf, "\"boot_id\":", field, sizeof(field)) == NULL)
    {
        return;
    }
    if (strcmp(field, g_app_telemetry_boot_id) != 0)
    {
        return;                             /* 不是本次上电的确认，丢掉 */
    }
    if (Tlm_FindValue(s_ack_buf, "\"seq\":", field, sizeof(field)) == NULL)
    {
        return;
    }
    seq = (uint32_t)strtoul(field, NULL, 10);

    if ((s_pend_active == 0U) || (seq != s_pend_seq))
    {
        return;                             /* 迟到或过期的确认 */
    }

    if (Tlm_FindValue(s_ack_buf, "\"status\":", field, sizeof(field)) == NULL)
    {
        return;
    }

    if ((strcmp(field, "ok") == 0) || (strcmp(field, "duplicate") == 0) ||
        (strcmp(field, "rejected") == 0))
    {
        /* 只有合法状态的 ACK 才计入往返：缺字段或未知 status 不代表这条报文处理完成，
           计进去会把实际等待算小（T022-R17）。 */
        uint32_t rtt_ms = (uint32_t)((Tlm_Now() - s_pend_born) * portTICK_PERIOD_MS);
        s_stats.ack_rtt_ms_last = rtt_ms;
        if (rtt_ms > s_stats.ack_rtt_ms_max)
        {
            s_stats.ack_rtt_ms_max = rtt_ms;
        }
    }

    if (strcmp(field, "ok") == 0)
    {
        s_stats.tx_ok++;
        s_pend_active = 0U;
    }
    else if (strcmp(field, "duplicate") == 0)
    {
        s_stats.tx_dup++;
        s_pend_active = 0U;
    }
    else if (strcmp(field, "rejected") == 0)
    {
        s_stats.tx_reject++;
        s_pend_active = 0U;
#if (APP_TELEMETRY_TEXT_ENABLE != 0)
        if (Tlm_FindValue(s_ack_buf, "\"reason\":", reason, sizeof(reason)) == NULL)
        {
            (void)snprintf(reason, sizeof(reason), "unknown");
        }
        (void)snprintf(s_log, sizeof(s_log), TLM_L_REJECT, (unsigned long)seq, reason);
        App_Log_Raw(s_log);
#endif
    }
    else
    {
        /* 未知 status 不能当作确认：保留待确认槽，让超时重发兜底，
           避免把服务端的其它结论误当成"已入库"。 */
#if (APP_TELEMETRY_TEXT_ENABLE != 0)
        (void)snprintf(s_log, sizeof(s_log), TLM_L_ACKUNK, (unsigned long)seq, field);
        App_Log_Raw(s_log);
#endif
    }
}

/**
  * @brief  等 ACK 超时后原样重发（最多 RETRY_MAX 次），用尽则丢弃不积压。
  *
  * @param  无
  *   
  * @retval 无
  */
static void Tlm_ServicePending(void)
{
    TickType_t now;
    TickType_t elapsed;

    if (s_pend_active == 0U)
    {
        return;
    }

    now     = Tlm_Now();
    elapsed = (TickType_t)(now - s_pend_tick);
    if (elapsed < pdMS_TO_TICKS(APP_TELEMETRY_ACK_TIMEOUT_MS))
    {
        return;
    }

    if (s_pend_retry < APP_TELEMETRY_RETRY_MAX)
    {
        /* 只有真的交给网络才计 tx_retry；被 BUSY/NOT_READY 拒绝的算 tx_retry_fail，
         * 但两种都推进重试计数，保证报文最终会放弃而不是无限挂住。 */
        if (App_Net_Publish(s_pend_topic, (const uint8_t *)s_pend, s_pend_len) == APP_NET_PUB_OK)
        {
            s_stats.tx_retry++;
        }
        else
        {
            s_stats.tx_retry_fail++;
        }
        s_pend_retry++;
        s_pend_tick = now;
    }
    else
    {
        s_stats.tx_timeout++;
        s_stats.tx_drop++;
        s_pend_active = 0U;
    }
}

/* --------------------------------------------------------------------------- */
/* 日志与任务                                                                   */
/* --------------------------------------------------------------------------- */

/**
  * @brief  输出一行运行摘要：始终整行一次写出，降低与其他任务日志交错的机会。
  *
  * @param  force  非 0 表示忽略节奏立即输出
  *   
  * @retval 无
  */
static void Tlm_Log(uint8_t force)
{
#if ((APP_TELEMETRY_LOG_ENABLE != 0) && (APP_TELEMETRY_TEXT_ENABLE != 0))
    static TickType_t s_last_tick = 0U;
    TickType_t now = Tlm_Now();

    if ((force == 0U) &&
        ((TickType_t)(now - s_last_tick) < pdMS_TO_TICKS(APP_TELEMETRY_LOG_PERIOD_MS)))
    {
        return;
    }
    s_last_tick = now;

    if (s_topic_ok == 0U)
    {
        App_Log_Raw(TLM_L_CFG);
        return;
    }

    (void)snprintf(s_log, sizeof(s_log), TLM_L_STAT,
                   (unsigned long)g_app_telemetry_seq,
                   (unsigned long)s_stats.tx_ok, (unsigned long)s_stats.tx_dup,
                   (unsigned long)s_stats.tx_reject, (unsigned long)s_stats.tx_timeout,
                   (unsigned long)s_stats.tx_retry, (unsigned long)s_stats.tx_drop,
                   (unsigned long)s_stats.tx_skip,
                   (unsigned long)s_stats.dht_ok, (unsigned long)s_stats.dht_reads,
                   (unsigned long)s_stats.imu_invalid);
    App_Log_Raw(s_log);
#else
    (void)force;
#endif
}

/**
  * @brief  每 30 s 打一条节奏与计数摘要，用于定位“发布/ACK 耗时”。
  *
  * @param  无
  *   
  * @retval 无
  *
  * @note   与 Tlm_Log() 分开：那条受 APP_TELEMETRY_LOG_ENABLE 控制，
  *         这条由 APP_TELEMETRY_STAT_ENABLE 单独开关，关掉业务日志也能单独取证。
  */
static void Tlm_StatLine(void)
{
#if (APP_TELEMETRY_STAT_ENABLE != 0)
    static TickType_t s_last_tick = 0U;
    TickType_t   now = Tlm_Now();
    DHT11_Stats_t dht;

    if ((TickType_t)(now - s_last_tick) < pdMS_TO_TICKS(APP_TELEMETRY_STAT_PERIOD_S * 1000U))
    {
        return;
    }
    s_last_tick = now;

    /* 旧指标“采集窗口屏蔽中断时长”：驱动已改为 TIM6 + EXTI9 非阻塞事务，
       不再关中断，该值恒为 0（字段保留只为对照旧日志，见 T026-R02）。 */
    DHT11_GetStats(&dht);
    s_stats.dht_crit_us_max = (uint32_t)dht.critical_us_max;

#if (APP_TELEMETRY_TEXT_ENABLE != 0)
    (void)snprintf(s_log, sizeof(s_log), TLM_L_PACE,
                   (unsigned long)g_app_telemetry_seq,
                   (unsigned long)s_stats.tx_ok, (unsigned long)s_stats.tx_dup,
                   (unsigned long)s_stats.tx_reject, (unsigned long)s_stats.tx_timeout,
                   (unsigned long)s_stats.tx_retry, (unsigned long)s_stats.tx_retry_fail,
                   (unsigned long)s_stats.tx_drop, (unsigned long)s_stats.tx_skip,
                   (unsigned long)s_stats.pub_busy,
                   (unsigned long)s_stats.ack_rtt_ms_last,
                   (unsigned long)s_stats.ack_rtt_ms_max,
                   (unsigned long)s_stats.dht_ok, (unsigned long)s_stats.dht_reads,
                   (unsigned long)s_stats.dht_crit_us_max,
                   (unsigned long)s_stats.tx_norng);
    App_Log_Raw(s_log);
#endif /* APP_TELEMETRY_TEXT_ENABLE */
#endif /* APP_TELEMETRY_STAT_ENABLE */
}

/**
  * @brief  遥测任务主体：1 s 一拍，采样→组包→发送→处理 ACK，30 s 一次心跳。
  *
  * @param  arg  未使用
  *   
  * @retval 无（不返回）
  */
static void Tlm_Task(void *arg)
{
    TickType_t   last;
    uint32_t     tick_s = 0U;
    uint32_t     uptime_s;
    int          len;
    uint8_t      heartbeat_tick;
    App_Net_PubResult_t hr;
    Tlm_Sample_t sample;

    (void)arg;

    last = Tlm_Now();

    for (;;)
    {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(APP_TELEMETRY_PERIOD_MS));
        tick_s++;

        /* 1. 先处理确认与超时，避免槽位一直被占 */
        Tlm_PollAck();
        Tlm_ServicePending();

        /* 1.5 boot_id 不可信时暂停上传（Codex O.4 第二条）：RNG 拿不到随机数时
         *     ID 可能与前一次冷启动重复，服务端按 (boot_id, seq) 判重会把新数据
         *     当 duplicate 丢掉甚至判冲突。本地采集、显示、ACK 维护都照常，
         *     只是不再产生新报文，等下次复位重新取随机数。 */
        if (g_app_telemetry_rng_ok == 0U)
        {
            s_stats.tx_norng++;
            g_app_telemetry_stack_min = uxTaskGetStackHighWaterMark(NULL);
            s_stats.stack_min = g_app_telemetry_stack_min;
            Tlm_Log(0U);
            Tlm_StatLine();
            continue;
        }

        /* 2. 温湿度由独立 DHT 任务采集（见 Tlm_DhtTask），本任务只读缓存；
         *    不在这里调 DHT11_Read()：单总线位时序经不起任务抢占。 */

        uptime_s = (uint32_t)(Tlm_Now() / (TickType_t)configTICK_RATE_HZ);

        /* 2.5 GNSS 到期标记：必须在这里维护，先于心跳、网络与槽位判断
         *     （Codex UP-R02）。以前把它放在“心跳没发、槽位空闲”的分支里，
         *     心跳那几拍（第 15/45/75 秒）压根不会置 pending，GNSS 就整条少掉，
         *     无法顺延到下一秒。现在用真实 RTOS 时间 uptime_s 判到期，
         *     标记在心跳/网络/忙任何分支之前置位；只有真正交给网络成功后才清。 */
#if (APP_TELEMETRY_GNSS_ENABLE != 0)
        App_Gnss_GetSnapshot(&s_gps_snap);      /* 轻量刷新：只为判到期 */
        if (Tlm_GnssDue(uptime_s) != 0U)
        {
            s_gnss_pending = 1U;
        }
#endif

        /* 3. 心跳错开半分钟：只发不等 ACK，原地组包（不碰待确认槽 s_pend），
         *    这一拍让给心跳、跳过遥测，避免两条报文同拍争用 app_Net 的发布槽。 */
        heartbeat_tick = 0U;
        if ((tick_s % (uint32_t)APP_TELEMETRY_HEARTBEAT_S) ==
            ((uint32_t)APP_TELEMETRY_HEARTBEAT_S / 2U))
        {
            len = Tlm_BuildHeartbeat(g_app_telemetry_seq + 1U, uptime_s, s_buf,
                                     sizeof(s_buf));
            if (len > 0)
            {
                hr = App_Net_Publish(s_status_topic, (const uint8_t *)s_buf, (uint16_t)len);
                if (hr == APP_NET_PUB_OK)
                {
                    g_app_telemetry_seq++;  /* 心跳同样占用序号，保证 (boot_id,seq) 全局唯一 */
                    s_stats.hb_sent++;
                    heartbeat_tick = 1U;
                }
                else if (hr == APP_NET_PUB_BUSY)
                {
                    s_stats.pub_busy++;
                }
                else if (hr == APP_NET_PUB_NOT_READY)
                {
                    s_stats.tx_skip++;   /* 网络未就绪：心跳这一拍跳过，不算丢包 */
                }
            }
        }

        /* 4. 选拍（单槽，一拍只发一条）：
         *    本拍心跳已发 → 只发心跳，GNSS 与遥测顺延一秒（GNSS 的待发标记在
         *      第 2.5 步已经置位，不会漏，下一秒接着发）；
         *    否则 GNSS 有到期标记且槽空闲 → 先发 GNSS；槽还被上一拍占着就
         *      gnss_skip++ 并保留标记，下一秒读最新位置再发，不补发历史报文；
         *    GNSS 之后不等待 ACK：本拍遥测自然少一条（tx_skip++），慢 ACK 由既有
         *      的有界重发兜住（Codex UP-R06：不为保住同秒遥测新增等待循环）。 */
        if ((heartbeat_tick == 0U) && (s_topic_ok != 0U))
        {
            uint8_t sent = 0U;

#if (APP_TELEMETRY_GNSS_ENABLE != 0)
            if (s_gnss_pending != 0U)
            {
                if (s_pend_active != 0U)
                {
                    s_stats.gnss_skip++;         /* 槽被上一拍占着，标记保留 */
                }
                else
                {
                    Tlm_CollectGps(&sample);     /* 只刷新 gps_*，不重做 DHT/IMU */
                    len = Tlm_BuildGnss(&sample, g_app_telemetry_seq + 1U, uptime_s,
                                        s_buf, sizeof(s_buf));
                    if (len > 0)
                    {
                        g_app_telemetry_seq++;
                        if (Tlm_Publish(s_gnss_topic, s_buf, (uint16_t)len,
                                        g_app_telemetry_seq) != 0U)
                        {
                            s_stats.gnss_tx++;
                            if (sample.gps_valid == 0U)
                            {
                                s_stats.gnss_nofix++;
                            }
                            s_gnss_pending = 0U; /* 真发出去了才清待发标记 */
                            sent = 1U;
                        }
                    }
                }
            }
#endif

            /* 4.1 普通遥测：GNSS 没发、且槽空闲才发；槽仍被占就跳过这一拍 */
            if ((sent == 0U) && (s_pend_active != 0U))
            {
                s_stats.tx_skip++;
            }
            else if ((sent == 0U) && (s_pend_active == 0U))
            {
                Tlm_Collect(&sample, Tlm_Now());
                len = Tlm_BuildTelemetry(&sample, g_app_telemetry_seq + 1U, uptime_s,
                                         s_buf, sizeof(s_buf));
                if (len <= 0)
                {
                    /* 字段上限已经逐项核算过（readme 第十五节），正常帧装得下；
                     * 真超长只可能是契约被改坏，整条放弃并计数报警，
                     * 不截短、不发半帧（Codex UP-R03）。 */
                    s_stats.too_long++;
#if (APP_TELEMETRY_TEXT_ENABLE != 0)
                    (void)snprintf(s_log, sizeof(s_log), TLM_L_TOO,
                                   (unsigned long)(g_app_telemetry_seq + 1U));
                    App_Log_Raw(s_log);
#endif
                }
                else
                {
                    g_app_telemetry_seq++;
                    (void)Tlm_Publish(s_pub_topic, s_buf, (uint16_t)len,
                                      g_app_telemetry_seq);
                }
            }
        }

        /* 5. 栈高水位与周期摘要 */
        g_app_telemetry_stack_min = uxTaskGetStackHighWaterMark(NULL);
        s_stats.stack_min = g_app_telemetry_stack_min;
        Tlm_Log(0U);
        Tlm_StatLine();
    }
}

/* --------------------------------------------------------------------------- */
/* 公开接口                                                                     */
/* --------------------------------------------------------------------------- */

/**
  * @brief  DHT11 专用采集任务：定周期读一次单总线，结果写进共享缓存。
  *
  * @param  arg  未使用
  *   
  * @retval 无（不返回）
  */
static void Tlm_DhtTask(void *arg)
{
    TickType_t last;

    (void)arg;

    /* 上电后 DHT11 需要约 1 s 稳定（手册要求上电等待 >= 1 s 再读第一次），
       所以第一次采样延后 1 s，之后才进入 5 s 固定节拍。 */
    vTaskDelay(pdMS_TO_TICKS(1000U));

    last = Tlm_Now();

    for (;;)
    {
        Tlm_ReadDht(Tlm_Now());

        /* 周期从本次读完起算：读数耗时不会累积成漂移 */
        vTaskDelayUntil(&last, pdMS_TO_TICKS(APP_TELEMETRY_DHT_PERIOD_S * 1000U));
    }
}

/**
  * @brief  初始化遥测模块：生成 boot_id、解析主题、配置 DHT11 引脚。
  *
  * @param  无
  *   
  * @retval 无
  */
void App_Telemetry_Init(void)
{
    if (s_inited != 0U)
    {
        return;
    }

    (void)memset(&s_stats, 0, sizeof(s_stats));
    (void)memset(&s_imu_snap, 0, sizeof(s_imu_snap));
    s_pend_active = 0U;
    s_pend_len    = 0U;
    s_dht_ok      = 0U;
    s_dht_seen    = 0U;
    s_dht_t       = 0;
    s_dht_h       = 0;
    s_dht_ok_tick = 0U;
    g_app_telemetry_seq = 0U;

    Tlm_MakeBootId();
    Tlm_ParseTopics();

    /* DHT11 的位时序依赖 DWT 微秒计数；正常由屏幕/电机模块初始化，
     * 这里再兜一次，避免那几个模块被关掉时遥测一律返回 NOT_READY。 */
    if (Dwt_IsReady() == 0U)
    {
        Dwt_Init();
    }
    DHT11_Init();

    /* 事务等待回调：驱动用 TIM6 硬件释放起始低电平、EXTI9 捕获边沿，
     * 这里只负责在轮询点让出 CPU（T026-R01/R03，不再忙等、不挂起调度器）。 */
    DHT11_SetWaitFn(Tlm_DhtWaitMs);

    /* 总线自检：上电就把“电气通不通”打出来。
     * DHT11 模块排针是 VDD/GND/NC/DATA，而板上 U19 座是 VCC/DQ/NC/GND，
     * 两者顺序不同，插错位会把 DQ 接到 GND，表现就是永久超时。 */
#if (APP_TELEMETRY_TEXT_ENABLE != 0)
    {
        uint8_t bus_low  = 1U;
        uint8_t bus_high = 0U;

        (void)DHT11_BusSelfTest(&bus_low, &bus_high);
        (void)snprintf(s_log, sizeof(s_log), TLM_L_DHTBUS,
                       (unsigned int)bus_high, (unsigned int)bus_low);
        App_Log_Raw(s_log);
    }

    /* 上电就把 DHT11 的采集节拍打出来：现场能确认驱动已初始化，
       后面每 5 s 的读数/失败日志都能对上这条。 */
    (void)snprintf(s_log, sizeof(s_log), TLM_L_DHTINIT,
                   (unsigned int)APP_TELEMETRY_DHT_PERIOD_S);
    App_Log_Raw(s_log);

    /* boot_id 的熵来源要能在现场确认：RNG 失败时冷断电可能重复，必须看得见 */
    if (g_app_telemetry_rng_ok == 0U)
    {
        App_Log_Raw(TLM_L_RNGBAD);
    }
    else
    {
        App_Log_Raw(TLM_L_RNGOK);
    }
#else
    /* 文本关闭时不做总线自检：它只产出这行文字，没有别的副作用 */
#endif

    s_last_rx_msgs = g_app_net_rx_msgs;
    s_inited = 1U;

#if (APP_TELEMETRY_TEXT_ENABLE != 0)
    if (s_topic_ok != 0U)
    {
        (void)snprintf(s_log, sizeof(s_log), TLM_L_READY,
                       g_app_telemetry_boot_id, s_dev_id);
    }
    else
    {
        (void)snprintf(s_log, sizeof(s_log), TLM_L_CFG);
    }
    App_Log_Raw(s_log);
#endif /* APP_TELEMETRY_TEXT_ENABLE */
}

/**
  * @brief  创建遥测任务与 DHT11 采集任务。
  *
  * @param  无
  *   
  * @retval pdPASS = 两个任务都创建成功；其它 = 失败（调用方按任务创建故障处理）
  */
BaseType_t App_Telemetry_Create(void)
{
    BaseType_t ret;

    ret = xTaskCreate(Tlm_Task, APP_TELEMETRY_TASK_NAME, APP_TELEMETRY_TASK_STACK_WORDS,
                      NULL, APP_TELEMETRY_TASK_PRIORITY, &g_app_telemetry_task);
    if (ret != pdPASS)
    {
        g_app_telemetry_task = NULL;
        return ret;
    }

    /* DHT11 采集必须独占最高优先级：单总线位宽靠微秒计时，一被抢占就整帧作废 */
    ret = xTaskCreate(Tlm_DhtTask, APP_TELEMETRY_DHT_TASK_NAME, APP_TELEMETRY_DHT_TASK_STACK_WORDS,
                      NULL, APP_TELEMETRY_DHT_TASK_PRIORITY, &g_app_telemetry_dht_task);
    if (ret != pdPASS)
    {
        g_app_telemetry_dht_task = NULL;
    }

    return ret;
}

#if (APP_TIMING_TEST_ENABLE == 4)
/**
  * @brief  阶段 4 专用：只创建 DHT11 采集任务，不创建遥测主任务（声明见 app_Telemetry.h）。
  *
  *   遥测主任务 Tlm_Task 会把组包结果投递给网络层；隔离配置下网络没初始化，
  *   建它只会制造与本次测量无关的失败路径。这里只起 DHT 任务，专门观察
  *   "每 5 s 一次、读期间 __disable_irq() 数毫秒"这一个负载对 PF9 定拍的影响。
  *
  * @param  无
  *
  * @retval pdPASS = 创建成功；其它 = xTaskCreate 错误码
  */
BaseType_t App_Telemetry_DhtTaskCreate(void)
{
    BaseType_t ret;

    /* DHT11 采集必须独占最高优先级：单总线位宽靠微秒计时，一被抢占就整帧作废
     * （与 App_Telemetry_Create 里的那段保持同一取值与理由）。 */
    ret = xTaskCreate(Tlm_DhtTask, APP_TELEMETRY_DHT_TASK_NAME, APP_TELEMETRY_DHT_TASK_STACK_WORDS,
                      NULL, APP_TELEMETRY_DHT_TASK_PRIORITY, &g_app_telemetry_dht_task);
    if (ret != pdPASS)
    {
        g_app_telemetry_dht_task = NULL;
    }

    return ret;
}
#endif /* APP_TIMING_TEST_ENABLE == 4 */

/**
  * @brief  读运行统计副本。
  *
  * @param  out  输出结构
  *   
  * @retval 无
  */
void App_Telemetry_GetStats(App_Telemetry_Stats_t *out)
{
    if (out == NULL)
    {
        return;
    }

    *out = s_stats;
    out->stack_min = g_app_telemetry_stack_min;
}

/**
  * @brief  读取 DHT11 缓存温度/湿度，供屏幕显示（T026/V1 新增）。
  *
  *   屏幕不能自己去跑单总线时序（会与遥测任务的 5 s 采集撞车，也拖慢 GUI），
  *   所以只暴露 DHT 任务已经缓存的最近一次结果；缓存由另一个任务写，
  *   整段进临界区取走，避免读到"ok=1 但 t/h 还是上一轮"的组合。
  *
  * @param  t_x10  温度输出（×10 ℃），可为 NULL
  * @param  h_x10  湿度输出（×10 %RH），可为 NULL
  * @param  ok     有效性输出：1 = 有效；0 = 从未采集到或已超时，可为 NULL
  *
  * @retval 无
  */
void App_Telemetry_GetEnv(int16_t *t_x10, uint16_t *h_x10, uint8_t *ok)
{
    TickType_t age_ticks = 0U;
    uint8_t    valid     = 0U;

    taskENTER_CRITICAL();
    if (s_dht_seen != 0U)
    {
        age_ticks = (TickType_t)(xTaskGetTickCount() - s_dht_ok_tick);
    }
    valid = s_dht_ok;
    if (age_ticks > (TickType_t)pdMS_TO_TICKS((uint32_t)APP_TELEMETRY_DHT_TIMEOUT_S * 1000U))
    {
        valid = 0U;
    }

    if (valid != 0U)
    {
        if (t_x10 != NULL)
        {
            *t_x10 = (int16_t)(s_dht_t * 10);
        }
        if (h_x10 != NULL)
        {
            *h_x10 = (uint16_t)((s_dht_h > 0) ? (s_dht_h * 10) : 0);
        }
    }
    taskEXIT_CRITICAL();

    if (ok != NULL)
    {
        *ok = (valid != 0U) ? 1U : 0U;
    }
}

/************************ (C) COPYRIGHT *****END OF FILE****/

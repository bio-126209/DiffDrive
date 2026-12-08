/**
  ******************************************************************************
  * @file    app_Gnss.h
  * @brief   GNSS 接收调度 + 最新快照（T025/V1）。
  * @author  DSH
  * @date    2026-12-08
  *
  *          分工：Drivers/BSP/GNSS 只管“字节 -> 解析”，本层负责 UART5 取数
  *          节奏、快照发布和统计汇总；屏幕与服务器后续只读 App_Gnss_GetSnapshot()，
  *          不直接读 FIFO，也不自己做 NMEA 解析。
  *
  *          本轮不接 DMA、不接屏幕、不接服务器；UART5 的中断与 FIFO 保持 T008 现状，
  *          因此不新增任何 UART5 中断回调，避免和现有单点转发冲突。
  ******************************************************************************
  */

#ifndef __APP_GNSS_H
#define __APP_GNSS_H

#include "FreeRTOS.h"
#include "task.h"
#include "Gnss.h"
#include "Uart5.h"

/* 任务参数：优先级 2 介于 PF9 基准任务(1) 与 IMU(3) 之间，不抢基准时序 */
#define APP_GNSS_TASK_PRIORITY      2U
/* 384 字 = 1536 B：任务体最坏栈是 Gnss_Split 的 fields[20]（160 B）+ 几层 double
 * 换算（Cortex-M4F 只有单精度 FPU，double 走软件库）；正常业务全开时
 * configTOTAL_HEAP_SIZE=20 KB 只剩约 0.5 KB 余量，故不再按 IMU 的 2 KB 取。 */
#define APP_GNSS_TASK_STACK_WORDS   384U
#define APP_GNSS_WAIT_MS            10U
#define APP_GNSS_READ_CHUNK         64U     /* 不超过 UART5_READ_MAX(64) */
#define APP_GNSS_PASS_BYTES_MAX     256U    /* 单轮上限：9600 8N1 下仍远高于实际吞吐 */
#define APP_GNSS_STALE_MS           GNSS_STALE_MS_DEFAULT
#define APP_GNSS_LOG_ENABLE         0       /* 默认不打日志，尤其不转发原始 NMEA */
#define APP_GNSS_SELFTEST_ENABLE    0       /* 默认不自动跑解析自测 */

/**
  * @brief  对外统一快照：其他模块只读这里，不碰解析内部状态。
  */
typedef struct
{
    uint8_t          online;        /* 1=通信存活（过期窗口内收到过合法语句） */
    Gnss_Snapshot_t  gnss;          /* 解析快照：有效性与毫秒年龄已按发布时刻算好 */
    Uart5_Stats_t    uart;          /* UART5 收发统计：含 FIFO 溢出与帧错误 */
    Gnss_Stats_t     parse;         /* 解析统计：校验/格式/超长/未知类型计数 */
    uint32_t         stack_min;     /* 任务栈高水位（字 x sizeof(StackType_t)） */
    uint32_t         pass_max_ms;   /* 单轮读取+解析的最长耗时（ms），供时序回归用 */
} App_Gnss_Snapshot_t;

void       App_Gnss_Init(void);
BaseType_t App_Gnss_Create(void);
void       App_Gnss_GetSnapshot(App_Gnss_Snapshot_t *out);
uint8_t    App_Gnss_SelfTest(void);

extern TaskHandle_t      g_app_gnss_task;
extern volatile int32_t  g_app_gnss_create_ret;
extern volatile uint32_t g_app_gnss_bytes;
extern volatile uint32_t g_app_gnss_sentences;
extern volatile uint8_t  g_app_gnss_online;
extern volatile uint32_t g_app_gnss_stack_min;
extern volatile uint32_t g_app_gnss_pass_max_ms;
extern volatile uint8_t  g_app_gnss_selftest;
extern volatile uint32_t g_app_gnss_selftest_fail;

/* 定位状态镜像：Watch 直接读，不需要 \\app_Gnss\\s_pub 限定语法 */
extern volatile uint8_t  g_app_gnss_fix_valid;       /* 1=当前有有效解 */
extern volatile uint8_t  g_app_gnss_fix_kind;        /* 0=无解 1=卫星解 2=推算 */
extern volatile uint8_t  g_app_gnss_satellites;      /* 参与定位卫星数 */
extern volatile uint16_t g_app_gnss_hdop_x100;       /* HDOP×100 */
extern volatile double   g_app_gnss_lat_deg;         /* 十进制度，南纬负 */
extern volatile double   g_app_gnss_lon_deg;         /* 十进制度，西经负 */
extern volatile float    g_app_gnss_alt_m;           /* 海拔 m */
extern volatile uint32_t g_app_gnss_rmc_ok;          /* RMC 状态 A 累计 */
extern volatile uint32_t g_app_gnss_rmc_invalid;     /* RMC 状态 V 累计 */
extern volatile uint32_t g_app_gnss_gga_ok;          /* GGA 质量>=1 累计 */
extern volatile uint32_t g_app_gnss_drop_checksum;   /* 校验失败累计，应为 0 */
extern volatile uint32_t g_app_gnss_position_age_ms; /* 位置年龄 ms */

#endif /* __APP_GNSS_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

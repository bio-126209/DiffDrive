/**
  ******************************************************************************
  * @file    app_Imu.h
  * @brief   IMU 应用任务：串口驱动 + 协议解析 + 快照/在线状态/观测（T019/V1）
  * @author  DSH
  * @date    2026-12-08
  *
  * 分层：
  *   Usart6.c  只负责"把字节从 DMA 搬进 FIFO"（无 RTOS 依赖）
  *   Imu.c     只负责"把字节流解析成帧"（无硬件/RTOS 依赖）
  *   本模块    负责任务、通知适配、超时判定、一致性快照与可观察量
  *
  * 任务参数（AP.3）：
  *   优先级 3、栈 512 字（2048 字节）、通知唤醒、有限等待 20 ms 并检查超时。
  *   512 字是给解析与快照留的余量，实际用量看 g_app_imu_stack_min。
  *
  * 唤醒路径：
  *   USART6 / DMA2_Stream1 中断 -> Usart6_IrqHandler() -> 返回非 0
  *   -> App_Imu_IsrNotify()（只在任务首次运行后生效，避免调度器启动前调 FromISR）
  *   -> 任务 ulTaskNotifyTake() 返回 -> 循环读 FIFO 直到空 -> 解析 -> 刷新快照
  ******************************************************************************
  */

#ifndef __APP_IMU_H
#define __APP_IMU_H

#ifdef __cplusplus
extern "C" {
#endif

#include "FreeRTOS.h"
#include "task.h"

#include "Imu.h"
#include "Usart6.h"

/* 任务参数 ---------------------------------------------------------------- */
#define APP_IMU_TASK_PRIORITY        3
#define APP_IMU_TASK_STACK_WORDS     512
#define APP_IMU_WAIT_MS              20      /* 通知等待上限：兼顾响应与超时检测 */
#define APP_IMU_READ_CHUNK           128     /* 单次从 FIFO 取走的字节数 */
#define APP_IMU_TIMEOUT_MS           500     /* 超过该时长无数据判为离线 */

/* 日志与自检开关 ---------------------------------------------------------- */
/**
  * @brief  串口日志开关（用户 2026-11-30 要求：用串口助手直接看数据，故默认 1）
  *   1 = IMU 任务每 APP_IMU_LOG_PERIOD_MS 用 USART1 打印一行 ASCII 数据；
  *   0 = 完全不打印（仍可在 Watch 里看快照与统计）。
  * @note   打印走 USART1 阻塞发送，10 Hz × 约 120 字节 ≈ 1.2 KB/s，
  *         115200 8N1 下占约 10% 带宽；每行发送约 10 ms，期间任务让出 CPU，
  *         数据由 DMA + 2 KB FIFO 兜住（约 44 ms 余量），不影响 100 Hz 解析。
  */
#ifndef APP_IMU_LOG_ENABLE
#define APP_IMU_LOG_ENABLE           0       /* 0=静默：本轮只保留 DHT11 与 Wi-Fi 日志 */
#endif

/**
  * @brief  日志语言开关（默认 1 = 中文）
  *   1 = 标签与提示用中文，数据行形如：
  *       【IMU】在线=1 帧=12846 序号=37440 字段=01F 欧拉角 -0.727 0.638 -155.831 ...
  *   0 = 纯 ASCII 英文，便于串口助手不支持中文或换行错位时回退。
  * @note  中文串以 UTF-8 存放在 Flash 里（源文件即 UTF-8），串口助手请把
  *         编码设为 UTF-8；若助手只能按 ANSI/GBK 显示，把它改成 0 用英文。
  */
#ifndef APP_IMU_LOG_CN
#define APP_IMU_LOG_CN               1
#endif

#ifndef APP_IMU_SELFTEST_ENABLE
#define APP_IMU_SELFTEST_ENABLE      0
#endif

#define APP_IMU_LOG_PERIOD_MS        100     /* 10 Hz：串口助手够看，又不挤占带宽 */

/**
  * @brief  一致性快照：一次调用拿到在线状态、最新帧与两侧统计
  * @note   字段间可能相差一个任务周期（20 ms），但不会出现"半帧"。
  */
typedef struct
{
    uint8_t         online;        /* 1 = 最近 APP_IMU_TIMEOUT_MS 内有数据 */
    uint8_t         has_frame;     /* 1 = 至少解析过一帧有效数据 */
    uint32_t        age_ms;        /* 距最近一次解析出"含欧拉角的新帧"的时间：姿态自身的新鲜度 */
    uint32_t        rx_age_ms;     /* 距最近一次收到串口字节的时间：线路层诊断用 */
    uint32_t        frames;        /* 累计有效帧数 */
    uint32_t        rx_bytes;      /* 任务累计取走的字节数 */
    uint32_t        stack_min;     /* 任务栈历史最小剩余（字节） */
    Imu_Frame_t     frame;         /* 最近一帧（未出现过的字段 valid_mask 未置位） */
    Imu_Stats_t     parse;         /* 协议层统计 */
    Usart6_Stats_t  uart;          /* 驱动层统计 */
} App_Imu_Snapshot_t;

/* 接口 -------------------------------------------------------------------- */

/**
  * @brief  初始化协议层与 USART6（DMA 与中断随即开始接收）
  * @note   在 App_Init() 中、创建任务与启动调度器之前调用；
  *         失败不阻塞系统：串口初始化本身不会失败，自检失败只打印与记标志。
  */
void App_Imu_Init(void);

/**
  * @brief  创建 IMU 任务
  * @retval pdPASS 成功；其余为 xTaskCreate 错误码（由 APP.c 记录故障）
  */
BaseType_t App_Imu_Create(void);

/**
  * @brief  中断上下文调用：有新字节进入 FIFO 时唤醒解析任务
  * @note   任务首次运行前不调用 FromISR 接口，避免调度器未启动时触发断言。
  */
void App_Imu_IsrNotify(void);

/**
  * @brief  取一致性快照（任务上下文）
  */
void App_Imu_GetSnapshot(App_Imu_Snapshot_t *out);

/* 可观察量（Keil Watch 直接展开） ----------------------------------------- */
extern TaskHandle_t      g_app_imu_task;
extern volatile int32_t  g_app_imu_create_ret;
extern volatile uint32_t g_app_imu_frames;      /* 累计有效帧 */
extern volatile uint32_t g_app_imu_online;      /* 1 = 在线 */
extern volatile uint32_t g_app_imu_rx_bytes;    /* 任务取走的字节数 */
extern volatile uint32_t g_app_imu_stack_min;   /* 栈最小剩余（字节） */
extern volatile float    g_app_imu_gyro_z;      /* 最近角速度 Z（deg/s） */
extern volatile float    g_app_imu_yaw;         /* 最近 yaw（deg） */
extern volatile uint32_t g_app_imu_selftest;    /* 1 = 自检通过，0 = 未跑/失败 */
extern volatile uint32_t g_app_imu_selftest_fail; /* 自检失败位图（0 = 全通过） */

#ifdef __cplusplus
}
#endif

#endif /* __APP_IMU_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

/**
  ******************************************************************************
  * @file    app_MotorCtrl.h
  * @brief   双路直流电机闭环控制（B/C 两路各一套 PI，参数一致）
  * @author  DSH
  * @date    2026-12-08
  * @note    分层：本模块属 APP 层，只做业务编排与保护策略；
  *          驱动在 Drivers/BSP/Motor/Motor.c（开环占空比），
  *          编码器在 Drivers/BSP/Motor/EncoderB.c 与 EncoderC.c（转速测量），
  *          控制算法在 Drivers/BSP/PID/PID.c（通用 PI/PID 实例）。
  *
  *          T023/V1 只有 B 路单轮正向闭环；T026/V1 起 B、C 两路各自独立闭环，
  *          两套 PI 用同一组增益与同一套保护门限，但积分、目标、故障、
  *          采样有效性、保护累计量全部独立，一路故障不会把另一路拖停。
  *
  *          按键（每个控制周期 10 ms 采一次，按下沿触发一次，长按不连发）：
  *            KEY0   B 路目标转速 +1 档（+10 RPM）
  *            KEYUP  B 路目标转速 -1 档
  *            KEY1   C 路目标转速 +1 档
  *            KEY2   C 路目标转速 -1 档
  *          某一路处于故障锁存时，该路的任一按键先解除锁存（本次按键不再改目标），
  *          避免"锁存后没有任何手段恢复"。
  ******************************************************************************
  */

#ifndef __APP_MOTORCTRL_H
#define __APP_MOTORCTRL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"

/* --------------------------------------------------------------------------- */
/* 周期与任务                                                                   */
/* --------------------------------------------------------------------------- */

#define APP_MOTOR_CTRL_CTRL_PERIOD_MS      10U      /* 闭环周期（ms），DWT 定节拍 */
#define APP_MOTOR_CTRL_LOG_PERIOD_MS       100U     /* 日志周期（ms），仅 LOG_ENABLE=1 生效 */
#define APP_MOTOR_CTRL_DEBOUNCE_MS         20U      /* 按键消抖（ms） */
#define APP_MOTOR_CTRL_STACK_WORDS         512U     /* 双路 PI + 双路快照，留足余量 */
#define APP_MOTOR_CTRL_PRIORITY            4U
#define APP_MOTOR_CTRL_TASK_NAME           "MTR"

/* --------------------------------------------------------------------------- */
/* 目标转速                                                                     */
/* --------------------------------------------------------------------------- */

#define APP_MOTOR_CTRL_RPM_STEP            10       /* 每次按键的档位（RPM） */
#define APP_MOTOR_CTRL_RPM_MIN             0        /* 第一版只做正向，下限 0 */
#define APP_MOTOR_CTRL_RPM_MAX             60       /* 上限（RPM），两路共用 */

/* --------------------------------------------------------------------------- */
/* PI 参数（B、C 两路完全一致；Kd=0，第一版不用微分项）                          */
/* --------------------------------------------------------------------------- */

#define APP_MOTOR_CTRL_B_KP                0.5f     /* 比例（占空比 % / RPM） */
#define APP_MOTOR_CTRL_B_KI                0.8f     /* 积分（%/RPM/s） */
#define APP_MOTOR_CTRL_B_KD                0.0f

#define APP_MOTOR_CTRL_C_KP                APP_MOTOR_CTRL_B_KP   /* 与 B 路同参数 */
#define APP_MOTOR_CTRL_C_KI                APP_MOTOR_CTRL_B_KI
#define APP_MOTOR_CTRL_C_KD                APP_MOTOR_CTRL_B_KD

#define APP_MOTOR_CTRL_PWM_MAX_PCT         30.0f    /* 输出上限（%）：调试期限制转速与电流 */
#define APP_MOTOR_CTRL_PWM_MAX_INT         30       /* 同上，整型口径 */
#define APP_MOTOR_CTRL_PI_OUT_MIN_PCT      0.0f     /* 输出下限：禁止反向驱动 */
#define APP_MOTOR_CTRL_INTEGRAL_MIN_PCT    0.0f     /* 积分下限 */
#define APP_MOTOR_CTRL_INTEGRAL_MAX_PCT    30.0f    /* 积分上限（与时基无关的抗饱和） */

/* --------------------------------------------------------------------------- */
/* 保护门限（两路各自累计）                                                      */
/* --------------------------------------------------------------------------- */

#define APP_MOTOR_CTRL_DT_NOMINAL_US       10000U   /* 标称周期（us） */
#define APP_MOTOR_CTRL_DT_MIN_US           5000U    /* 小于半个周期视为挤拍 */
#define APP_MOTOR_CTRL_DT_MAX_US           30000U   /* 超过即本拍不下发 */
#define APP_MOTOR_CTRL_OVERRUN_LATCH       3U       /* 连续超限拍数 -> 锁存 */
#define APP_MOTOR_CTRL_FB_TIMEOUT_MS       100U     /* 反馈无效连续时长 -> 锁存 */
#define APP_MOTOR_CTRL_START_GRACE_MS      500U     /* 起步宽限：期间不判无反馈/反向 */
#define APP_MOTOR_CTRL_NO_FEEDBACK_RPM     1.0f     /* 低于此转速视为不转 */
#define APP_MOTOR_CTRL_NO_FEEDBACK_DUTY_PCT 5       /* 占空比达到此值仍不转 -> 计数 */
#define APP_MOTOR_CTRL_NO_FEEDBACK_MS      1500U    /* 持续时长 -> 锁存 */
#define APP_MOTOR_CTRL_REVERSE_RPM         1.0f     /* 反向判定阈值 */
#define APP_MOTOR_CTRL_REVERSE_MS          300U     /* 持续时长 -> 锁存 */

/* --------------------------------------------------------------------------- */
/* 日志（默认关闭：串口 1 只留 Wi-Fi 模块的输出）                                */
/* --------------------------------------------------------------------------- */

#define APP_MOTOR_CTRL_LOG_ENABLE          0
#define APP_MOTOR_CTRL_LOG_LINE_MAX        248U

/* --------------------------------------------------------------------------- */
/* 故障码                                                                       */
/* --------------------------------------------------------------------------- */

/**
  * @brief 电机闭环故障码（每一路独立保存）
  */
typedef enum
{
    MOTOR_CTRL_FAULT_NONE = 0,          /* 正常 */
    MOTOR_CTRL_FAULT_SAMPLE_INVALID,    /* 编码器长时间无效 */
    MOTOR_CTRL_FAULT_LOOP_OVERRUN,      /* 控制周期连续严重超限 */
    MOTOR_CTRL_FAULT_NO_FEEDBACK,       /* 给了占空比却不转（断线/堵转） */
    MOTOR_CTRL_FAULT_DIRECTION,         /* 反馈方向与命令相反 */
    MOTOR_CTRL_FAULT_PID,               /* PI 计算失败 */
    MOTOR_CTRL_FAULT_DRIVER            /* 驱动拒绝命令 */
} App_MotorCtrl_Fault_t;

/* --------------------------------------------------------------------------- */
/* 对外可观察量（全部 volatile，只读语义；只在控制任务里写）                      */
/* --------------------------------------------------------------------------- */

extern TaskHandle_t       g_app_motor_ctrl_task;
extern volatile int32_t   g_app_motor_ctrl_create_ret;

extern volatile int16_t   g_app_motor_ctrl_b_duty;      /* B 路当前占空比（%） */
extern volatile int16_t   g_app_motor_ctrl_c_duty;      /* C 路当前占空比（%） */
extern volatile uint32_t  g_app_motor_ctrl_b_status;    /* B 路最近一次驱动返回 */
extern volatile uint32_t  g_app_motor_ctrl_c_status;    /* C 路最近一次驱动返回 */
extern volatile uint32_t  g_app_motor_ctrl_scan_count;
extern volatile uint32_t  g_app_motor_ctrl_event_count;
extern volatile uint32_t  g_app_motor_ctrl_motor_on;    /* 1 = 共享 STBY 已使能 */

extern volatile int16_t   g_app_motor_ctrl_b_rpm_x10;   /* B 路实测转速 ×10 */
extern volatile int16_t   g_app_motor_ctrl_c_rpm_x10;   /* C 路实测转速 ×10 */
extern volatile int32_t   g_app_motor_ctrl_b_target_rpm;
extern volatile int32_t   g_app_motor_ctrl_c_target_rpm;
extern volatile int32_t   g_app_motor_ctrl_b_error_x10;
extern volatile int32_t   g_app_motor_ctrl_c_error_x10;
extern volatile int32_t   g_app_motor_ctrl_b_integral_x10;
extern volatile int32_t   g_app_motor_ctrl_c_integral_x10;
extern volatile uint32_t  g_app_motor_ctrl_sample_valid;   /* B 路采样有效 */
extern volatile uint32_t  g_app_motor_ctrl_c_sample_valid; /* C 路采样有效 */

extern volatile uint32_t  g_app_motor_ctrl_dt_us;
extern volatile uint32_t  g_app_motor_ctrl_dt_max_us;
extern volatile uint32_t  g_app_motor_ctrl_overrun_count;
extern volatile uint32_t  g_app_motor_ctrl_resync_count;
extern volatile uint32_t  g_app_motor_ctrl_pi_fail;

extern volatile uint32_t  g_app_motor_ctrl_fault;   /* B 路故障码 */
extern volatile uint32_t  g_app_motor_ctrl_c_fault; /* C 路故障码 */

extern volatile float     g_app_motor_ctrl_kp;      /* 两路共用的生效增益 */
extern volatile float     g_app_motor_ctrl_ki;
extern volatile float     g_app_motor_ctrl_kd;

/* --------------------------------------------------------------------------- */
/* 一致快照（T026-R05）                                                         */
/* --------------------------------------------------------------------------- */

/**
  * @brief  电机两路的一致快照：整块在同一临界区里发布与读取，
  *         避免遥测/屏幕把 B/C 两路不同控制周期的数值拼在一起。
  * @note   `b_flt/c_flt` 是故障码（0 = 无故障），`b_vld/c_vld` 只代表
  *         该路编码器采样是否有效，不表示另一路；`age_ms` 是本次发布的
  *         时刻距离读取时的毫秒数（0 表示刚发布）。
  */
typedef struct
{
    int16_t  b_target_rpm;
    int16_t  b_rpm_x10;
    int16_t  b_duty;
    uint16_t b_status;
    uint8_t  b_flt;
    uint8_t  b_vld;

    int16_t  c_target_rpm;
    int16_t  c_rpm_x10;
    int16_t  c_duty;
    uint16_t c_status;
    uint8_t  c_flt;
    uint8_t  c_vld;

    uint8_t  motor_on;          /* 1 = 共享 STBY 已使能 */
    uint8_t  reserved;
    uint32_t seq;               /* 发布序号，每拍 +1 */
    uint32_t tick;              /* 发布时的 RTOS tick（1 tick = 1 ms） */
} App_MotorCtrl_Snapshot_t;

/* --------------------------------------------------------------------------- */
/* 公开接口                                                                     */
/* --------------------------------------------------------------------------- */

BaseType_t App_MotorCtrl_Create(void);

/**
  * @brief  取电机两路的一致快照。
  * @param[out] out  输出；NULL 时为空操作
  * @retval 1 = 至少发布过一拍；0 = 尚未发布（映射为“无数据”）
  */
uint8_t App_MotorCtrl_GetSnapshot(App_MotorCtrl_Snapshot_t *out);

#ifdef __cplusplus
}
#endif

#endif /* __APP_MOTORCTRL_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

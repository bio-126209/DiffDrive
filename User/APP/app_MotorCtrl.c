/**
  ******************************************************************************
  * @file    app_MotorCtrl.c
  * @brief   双路直流电机闭环控制实现（B、C 两路各一套 PI，参数一致）
  * @author  DSH
  * @date    2026-12-08
  * @note    T023/V1：B 路单轮正向 PI 闭环（KEY0/KEY1 加减、KEYUP 切焦点、KEY2 停止）。
  *          T026/V1：B、C 两路各自独立闭环，键位改为
  *                  KEY0=B+ / KEYUP=B- / KEY1=C+ / KEY2=C-，
  *                  删除焦点调参（两路参数固定在 app_MotorCtrl.h）。
  *
  *          控制周期 10 ms（DWT 定节拍）：
  *            1) 按键事件 -> 改目标 / 解故障锁存
  *            2) 采样两路编码器 -> 转速快照
  *            3) 每路独立：目标为 0 -> 停机；故障 -> 停机；周期超限 -> 停机计数；
  *               采样无效 -> 停机累计；否则 PI -> 限幅 -> 下发 -> 保护判据
  *
  *          两路共享的东西只有 STBY 使能（Motor_Enable 同时打开两路），
  *          其余状态（PID 实例、目标、积分、故障、保护累计、起步时刻）全部独立。
  ******************************************************************************
  */

/* 头文件包含 */
#include "app_MotorCtrl.h"
#include "Key0.h"
#include "Key1.h"
#include "Key2.h"
#include "KeyUp.h"
#include "Motor.h"
#include "EncoderB.h"
#include "EncoderC.h"
#include "Dwt.h"
#include "PID.h"
#include "app_Tasks.h"
#include "app_Log.h"
#include "app_Wdg.h"
#include "app_Link.h"
#include "stdio.h"

/* --------------------------------------------------------------------------- */
/* 按键消抖状态                                                                 */
/* --------------------------------------------------------------------------- */

/**
  * @brief 单个按键的消抖状态
  */
typedef struct
{
    uint8_t    candidate;       /* 本次采样候选电平 */
    uint8_t    stable;          /* 已确认稳定电平 */
    TickType_t cand_tick;       /* 候选电平出现的时刻 */
    uint8_t    released_seen;   /* 是否见过一次确认松开（防按住上电就触发） */
} App_MotorCtrl_KeyState_t;

/* --------------------------------------------------------------------------- */
/* 单路闭环状态                                                                 */
/* --------------------------------------------------------------------------- */

/**
  * @brief 一路电机的完整闭环状态（B、C 各一份，互不影响）
  */
typedef struct
{
    PID_t                  pid;             /* PI 实例（积分在这里面） */
    int32_t                target_rpm;      /* 目标转速（RPM） */
    int32_t                measured_x10;    /* 实测转速 ×10 */
    int32_t                error_x10;       /* 误差 ×10 */
    int16_t                duty;            /* 当前占空比（%） */
    uint8_t                sample_valid;    /* 本拍采样是否有效 */
    App_MotorCtrl_Fault_t  fault;           /* 故障锁存 */
    uint64_t               start_us;        /* 本段起步时刻（宽限起点） */
    uint32_t               invalid_run_us;  /* 反馈无效累计 */
    uint32_t               overrun_run;     /* 周期超限连续拍数 */
    uint32_t               nofb_run_us;     /* 无反馈累计 */
    uint32_t               rev_run_us;      /* 反向累计 */
} App_MotorCtrl_Path_t;

#define APP_MOTOR_CTRL_PATH_B   0U          /* 路径索引：B 路 */
#define APP_MOTOR_CTRL_PATH_C   1U          /* 路径索引：C 路 */
#define APP_MOTOR_CTRL_PATH_NUM 2U

/* --------------------------------------------------------------------------- */
/* 模块内静态状态                                                               */
/* --------------------------------------------------------------------------- */

/* 按键状态（KEY0/KEYUP 归 B 路，KEY1/KEY2 归 C 路） */
static App_MotorCtrl_KeyState_t s_motor_ctrl_key0;      /* B + */
static App_MotorCtrl_KeyState_t s_motor_ctrl_keyup;     /* B - */
static App_MotorCtrl_KeyState_t s_motor_ctrl_key1;      /* C + */
static App_MotorCtrl_KeyState_t s_motor_ctrl_key2;      /* C - */

/* 两路闭环状态 */
static App_MotorCtrl_Path_t s_motor_ctrl_path[APP_MOTOR_CTRL_PATH_NUM];

/* 一致快照（T026-R05）：每个控制拍结束后在临界区里整块发布，
 * 屏幕/遥测只读这一份，不再逐个读全局量拼数据。 */
static App_MotorCtrl_Snapshot_t s_motor_ctrl_snap;
/** 一致快照是否已发布过至少一拍（0=从未发布，1=已发布） */
static uint8_t                  s_motor_ctrl_snap_ready = 0U;

/* 共用增益（两路同参数，保留变量是为了 PID_Init 与快照统一取值） */
static float s_motor_ctrl_kp = APP_MOTOR_CTRL_B_KP;
/** 两路共用的积分增益（%/RPM/s），供 PID_Init 与快照取值 */
static float s_motor_ctrl_ki = APP_MOTOR_CTRL_B_KI;
/** 两路共用的微分增益，第一版固定 0（不用微分项） */
static float s_motor_ctrl_kd = APP_MOTOR_CTRL_B_KD;

/* 共享 STBY 是否已使能 */
static uint8_t s_enabled = 0U;

/* 时基（DWT 周期数 -> us） */
static uint32_t s_dwt_cycles_last = 0U;
/** 自上电起的累计运行时长（us，64 位单调不回绕） */
static uint64_t s_uptime_us       = 0U;
/** 本拍实测周期（us），App_MotorCtrl_Tick 每拍刷新 */
static uint32_t s_dt_us           = 0U;
/** 上电以来实测周期的最大值（us），只在变大时更新 */
static uint32_t s_dt_max_us       = 0U;
#if (APP_MOTOR_CTRL_LOG_ENABLE != 0)
static uint32_t s_log_acc_us      = 0U;   /* 只在日志开启时存在：关闭时它是无人读的死变量 */
#endif

/* --------------------------------------------------------------------------- */
/* 对外可观察量（定义）                                                         */
/* --------------------------------------------------------------------------- */

/** 电机控制任务句柄；创建成功前为 NULL，调试器/看门狗可查 */
TaskHandle_t      g_app_motor_ctrl_task          = NULL;
/** xTaskCreate 的原始返回码（pdPASS 或错误码），跨调用保留 */
volatile int32_t  g_app_motor_ctrl_create_ret    = 0;

/** B 路当前占空比（%，0..30）；控制任务写，遥测/屏幕只读 */
volatile int16_t  g_app_motor_ctrl_b_duty        = 0;
/** C 路当前占空比（%，0..30）；控制任务写，遥测/屏幕只读 */
volatile int16_t  g_app_motor_ctrl_c_duty        = 0;
volatile uint32_t g_app_motor_ctrl_b_status      = (uint32_t)MOTOR_ST_NOT_READY;
volatile uint32_t g_app_motor_ctrl_c_status      = (uint32_t)MOTOR_ST_NOT_READY;
/** 已执行的控制拍数（累计，约 49.7 天回绕） */
volatile uint32_t g_app_motor_ctrl_scan_count    = 0;
/** 按键/链路成功改变目标的次数（每次变更 +1） */
volatile uint32_t g_app_motor_ctrl_event_count   = 0;
/** 共享 STBY 是否已使能（0=未使能，1=已使能，B/C 共用） */
volatile uint32_t g_app_motor_ctrl_motor_on      = 0;

/** B 路实测转速 ×10（RPM×10，int16 饱和后值，仅供显示） */
volatile int16_t  g_app_motor_ctrl_b_rpm_x10     = 0;
/** C 路实测转速 ×10（RPM×10，int16 饱和后值，仅供显示） */
volatile int16_t  g_app_motor_ctrl_c_rpm_x10     = 0;
/** B 路目标转速（RPM，0..60），闭环与快照同一时刻更新 */
volatile int32_t  g_app_motor_ctrl_b_target_rpm  = 0;
/** C 路目标转速（RPM，0..60），闭环与快照同一时刻更新 */
volatile int32_t  g_app_motor_ctrl_c_target_rpm  = 0;
/** B 路误差 ×10（目标×10 − 实测×10，单位 RPM×10） */
volatile int32_t  g_app_motor_ctrl_b_error_x10   = 0;
/** C 路误差 ×10（目标×10 − 实测×10，单位 RPM×10） */
volatile int32_t  g_app_motor_ctrl_c_error_x10   = 0;
/** B 路 PI 积分项 ×10（%，限幅 0..30） */
volatile int32_t  g_app_motor_ctrl_b_integral_x10 = 0;
/** C 路 PI 积分项 ×10（%，限幅 0..30） */
volatile int32_t  g_app_motor_ctrl_c_integral_x10 = 0;
/** B 路本拍编码器采样是否有效（0=无效，1=有效） */
volatile uint32_t g_app_motor_ctrl_sample_valid  = 0;
/** C 路本拍编码器采样是否有效（0=无效，1=有效） */
volatile uint32_t g_app_motor_ctrl_c_sample_valid = 0;

/** 本拍周期（us），与内部 s_dt_us 同值，供遥测/屏幕读取 */
volatile uint32_t g_app_motor_ctrl_dt_us          = 0;
/** 上电以来最大周期（us），判断调度是否被长期挤占 */
volatile uint32_t g_app_motor_ctrl_dt_max_us      = 0;
/** 周期超限（>30 ms）累计拍数，不清零，仅作现场诊断 */
volatile uint32_t g_app_motor_ctrl_overrun_count  = 0;
/** 节拍重同步次数（挤拍/落后超 4 周期/等待超时各 +1） */
volatile uint32_t g_app_motor_ctrl_resync_count   = 0;
/** PID_Calculate 返回非 OK 的累计次数（每次都会锁存故障） */
volatile uint32_t g_app_motor_ctrl_pi_fail        = 0;

volatile uint32_t g_app_motor_ctrl_fault          = (uint32_t)MOTOR_CTRL_FAULT_NONE;
volatile uint32_t g_app_motor_ctrl_c_fault        = (uint32_t)MOTOR_CTRL_FAULT_NONE;

/** 两路共用的比例增益（占空比 %/RPM），与 PID 实例内值一致 */
volatile float    g_app_motor_ctrl_kp             = APP_MOTOR_CTRL_B_KP;
/** 两路共用的积分增益（%/RPM/s），与 PID 实例内值一致 */
volatile float    g_app_motor_ctrl_ki             = APP_MOTOR_CTRL_B_KI;
/** 两路共用的微分增益，固定 0，与 PID 实例内值一致 */
volatile float    g_app_motor_ctrl_kd             = APP_MOTOR_CTRL_B_KD;

/* --------------------------------------------------------------------------- */
/* 时基与换算                                                                   */
/* --------------------------------------------------------------------------- */

/**
 * @brief 把 DWT 周期数换算成微秒，超 32 位饱和。
 *
 * @param[in] cycles 待换算的周期数（SystemCoreClock 域），0..2^64-1
 * @return 对应微秒数；超过 0xFFFFFFFF 时饱和到该值
 * @note 64 位中间量，长间隔不溢出；只在电机任务上下文调用。
 */
static uint32_t App_MotorCtrl_UsFromCycles(uint64_t cycles)
{
    uint64_t us = (cycles * 1000000ULL) / (uint64_t)SystemCoreClock;

    if (us > 0xFFFFFFFFULL)
    {
        us = 0xFFFFFFFFULL;
    }
    return (uint32_t)us;
}

/**
 * @brief 推进 DWT 时基并返回本拍实际间隔。
 *
 * @return 本拍与上一拍的间隔（us），由 32 位周期差换算
 * @note 无符号减法天然处理计数器回绕；只能在电机任务里调用。
 */
static uint32_t App_MotorCtrl_Tick(void)
{
    uint32_t now;
    uint32_t delta;

    now    = Dwt_GetCycles();
    delta  = now - s_dwt_cycles_last;   /* 无符号减法：天然处理 32 位回绕 */
    s_dwt_cycles_last = now;

    s_dt_us = App_MotorCtrl_UsFromCycles((uint64_t)delta);
    s_uptime_us += (uint64_t)s_dt_us;

    return s_dt_us;
}

/**
 * @brief 把 32 位转速值饱和到 int16 范围。
 *
 * @param[in] v 转速 ×10（RPM×10），-2^31..2^31-1
 * @return 饱和后的值（-32768..32767）
 * @note 只用于遥测/显示快照，闭环内部始终用 int32，不做窄化。
 */
static int16_t App_MotorCtrl_Saturate16(int32_t v)
{
    if (v > 32767)
    {
        return (int16_t)32767;
    }
    if (v < -32768)
    {
        return (int16_t)-32768;
    }
    return (int16_t)v;
}

/**
 * @brief 把浮点值四舍五入成 0.1 单位的整数。
 *
 * @param[in] v 待换算值（RPM、占空比 % 等）
 * @return v×10 的整数表示，四舍五入取整
 * @note 避免在 MCU 上用浮点 printf。
 */
static int32_t App_MotorCtrl_Tenths(float v)
{
    float s = v * 10.0f;

    if (s >= 0.0f)
    {
        return (int32_t)(s + 0.5f);
    }
    return (int32_t)(s - 0.5f);
}

/* --------------------------------------------------------------------------- */
/* 日志（USART1；只输出文本，任何开关都不影响采样、闭环与保护）                  */
/* --------------------------------------------------------------------------- */

#if (APP_MOTOR_CTRL_LOG_ENABLE != 0)

/** 日志行缓冲（APP_MOTOR_CTRL_LOG_LINE_MAX 字节），仅日志代码使用 */
static char s_motor_ctrl_line[APP_MOTOR_CTRL_LOG_LINE_MAX];

/**
 * @brief 把 ×10 的整数格式化成"符号+整数.一位小数"。
 *
 * @param[out] dst 输出缓冲，写入结果或以 "--" 表示无效
 * @param[in]  cap dst 容量（字节），0 时只调一次空 snprintf
 * @param[in]  ok  1=值可信；0=显示 "--"
 * @param[in]  x10 值 ×10（如转速 RPM×10、积分 %×10）
 * @note 仅在日志打开时编译；不做浮点运算。
 */
static void App_MotorCtrl_FormatTenth(char *dst, uint32_t cap, uint8_t ok, int32_t x10)
{
    int32_t mag;

    if ((ok == 0U) || (dst == NULL) || (cap == 0U))
    {
        (void)snprintf(dst, (size_t)cap, "--");
        return;
    }

    mag = (x10 < 0) ? -x10 : x10;
    (void)snprintf(dst, (size_t)cap, "%s%ld.%ld",
                   (x10 < 0) ? "-" : "",
                   (long)(mag / 10), (long)(mag % 10));
}

/**
 * @brief 把故障码转成日志用短名。
 *
 * @param[in] fault 故障码（0..6，超出返回 "unknown"）
 * @return 指向静态字符串的指针，调用方不得释放
 */
static const char *App_MotorCtrl_FaultText(uint32_t fault)
{
    switch (fault)
    {
        case (uint32_t)MOTOR_CTRL_FAULT_NONE:           return "none";
        case (uint32_t)MOTOR_CTRL_FAULT_SAMPLE_INVALID: return "sample_invalid";
        case (uint32_t)MOTOR_CTRL_FAULT_LOOP_OVERRUN:   return "loop_overrun";
        case (uint32_t)MOTOR_CTRL_FAULT_NO_FEEDBACK:    return "no_feedback";
        case (uint32_t)MOTOR_CTRL_FAULT_DIRECTION:      return "direction";
        case (uint32_t)MOTOR_CTRL_FAULT_PID:            return "pid";
        case (uint32_t)MOTOR_CTRL_FAULT_DRIVER:         return "driver";
        default:                                        return "unknown";
    }
}

/**
 * @brief 上电时打印一次两路共用的参数行。
 *
 * @note 只在 App_MotorCtrlTask 初始化末尾调用一次；LOG_ENABLE=0 时整段宏替换为空。
 */
static void App_MotorCtrl_LogInit(void)
{
    (void)snprintf(s_motor_ctrl_line, sizeof(s_motor_ctrl_line),
                   "[MOTOR] evt=init paths=B,C kp=%.1f ki=%.1f kd=%.1f pwm_max=%d rpm_range=%d..%d dt_ms=%u\r\n",
                   (double)s_motor_ctrl_kp, (double)s_motor_ctrl_ki, (double)s_motor_ctrl_kd,
                   (int)APP_MOTOR_CTRL_PWM_MAX_INT,
                   (int)APP_MOTOR_CTRL_RPM_MIN, (int)APP_MOTOR_CTRL_RPM_MAX,
                   (unsigned)APP_MOTOR_CTRL_CTRL_PERIOD_MS);
    App_Log_Raw(s_motor_ctrl_line);
}

/**
 * @brief 记录一路目标转速的变更事件。
 *
 * @param[in] idx 路径索引（0=B，1=C）
 * @param[in] target_rpm 新的目标转速（RPM，0..60）
 */
static void App_MotorCtrl_LogTarget(uint8_t idx, int32_t target_rpm)
{
    (void)snprintf(s_motor_ctrl_line, sizeof(s_motor_ctrl_line),
                   "[MOTOR] evt=target path=%c target_rpm=%ld\r\n",
                   (idx == APP_MOTOR_CTRL_PATH_B) ? 'B' : 'C', (long)target_rpm);
    App_Log_Raw(s_motor_ctrl_line);
}

/**
 * @brief 记录一路从 0 起转并带上宽限时长。
 *
 * @param[in] idx 路径索引（0=B，1=C）
 * @param[in] target_rpm 本次起转目标（RPM，1..60）
 * @note 宽限 APP_MOTOR_CTRL_START_GRACE_MS（500 ms）内不判无反馈/反向。
 */
static void App_MotorCtrl_LogStart(uint8_t idx, int32_t target_rpm)
{
    (void)snprintf(s_motor_ctrl_line, sizeof(s_motor_ctrl_line),
                   "[MOTOR] evt=start path=%c target_rpm=%ld grace_ms=%u\r\n",
                   (idx == APP_MOTOR_CTRL_PATH_B) ? 'B' : 'C', (long)target_rpm,
                   (unsigned)APP_MOTOR_CTRL_START_GRACE_MS);
    App_Log_Raw(s_motor_ctrl_line);
}

/**
 * @brief 记录一路停机事件、原因与锁存状态。
 *
 * @param[in] idx 路径索引（0=B，1=C）
 * @param[in] why 停机原因短 ASCII（"rpm0"/"link0"/"keyclear"），可为 NULL
 * @param[in] prev_rpm 停机前的目标转速（RPM）
 * @param[in] fault 停机后的故障码（0..6）
 * @param[in] cleared 1=本次同时解除锁存；0=保持
 */
static void App_MotorCtrl_LogStop(uint8_t idx, const char *why, int32_t prev_rpm,
                                  uint32_t fault, uint8_t cleared)
{
    (void)snprintf(s_motor_ctrl_line, sizeof(s_motor_ctrl_line),
                   "[MOTOR] evt=stop path=%c why=%s prev_target_rpm=%ld fault=%u(%s) latch_cleared=%u\r\n",
                   (idx == APP_MOTOR_CTRL_PATH_B) ? 'B' : 'C',
                   (why == NULL) ? "?" : why, (long)prev_rpm,
                   (unsigned)fault, App_MotorCtrl_FaultText(fault), (unsigned)cleared);
    App_Log_Raw(s_motor_ctrl_line);
}

/**
 * @brief 记录一路刚锁存的故障码。
 *
 * @param[in] idx 路径索引（0=B，1=C）
 * @param[in] fault 故障码（0..6）
 * @note 同时打印占空比与本拍周期，便于区分驱动问题还是反馈问题。
 */
static void App_MotorCtrl_LogFault(uint8_t idx, uint32_t fault)
{
    (void)snprintf(s_motor_ctrl_line, sizeof(s_motor_ctrl_line),
                   "[MOTOR] evt=fault path=%c fault=%u(%s) duty_pct=%d dt_us=%lu; press the path key to clear\r\n",
                   (idx == APP_MOTOR_CTRL_PATH_B) ? 'B' : 'C',
                   (unsigned)fault, App_MotorCtrl_FaultText(fault),
                   (int)((idx == APP_MOTOR_CTRL_PATH_B) ? g_app_motor_ctrl_b_duty
                                                        : g_app_motor_ctrl_c_duty),
                   (unsigned long)g_app_motor_ctrl_dt_us);
    App_Log_Raw(s_motor_ctrl_line);
}

/**
 * @brief 每 100 ms 输出两路各一行运行状态。
 *
 * @param[in] dt_us 本拍实测周期（us），累加到日志周期
 * @note 先采样后打印，不额外读编码器；停摆后不补发，只回落正常节拍。
 */
static void App_MotorCtrl_LogPeriodic(uint32_t dt_us)
{
    uint8_t idx;
    char    act[12];
    char    err[12];
    char    ip[12];
    uint32_t period_us = (uint32_t)APP_MOTOR_CTRL_LOG_PERIOD_MS * 1000U;

    s_log_acc_us += dt_us;
    if (s_log_acc_us < period_us)
    {
        return;
    }
    s_log_acc_us -= period_us;                  /* 不补发：长时间停摆后只回到正常节拍 */
    if (s_log_acc_us > (period_us * 4U))
    {
        s_log_acc_us = 0U;
    }

    for (idx = 0U; idx < APP_MOTOR_CTRL_PATH_NUM; idx++)
    {
        const App_MotorCtrl_Path_t *p = &s_motor_ctrl_path[idx];

        App_MotorCtrl_FormatTenth(act, (uint32_t)sizeof(act), p->sample_valid, p->measured_x10);
        App_MotorCtrl_FormatTenth(err, (uint32_t)sizeof(err), p->sample_valid, p->error_x10);
        App_MotorCtrl_FormatTenth(ip, (uint32_t)sizeof(ip), 1U,
                                  (idx == APP_MOTOR_CTRL_PATH_B)
                                      ? g_app_motor_ctrl_b_integral_x10
                                      : g_app_motor_ctrl_c_integral_x10);

        (void)snprintf(s_motor_ctrl_line, sizeof(s_motor_ctrl_line),
                       "[MOTOR] ms=%lu path=%c tgt=%ld act=%s err=%s duty=%d i=%s v=%u dt=%lu fault=%u\r\n",
                       (unsigned long)(s_uptime_us / 1000ULL),
                       (idx == APP_MOTOR_CTRL_PATH_B) ? 'B' : 'C',
                       (long)p->target_rpm, act, err,
                       (int)p->duty, ip, (unsigned)p->sample_valid,
                       (unsigned long)g_app_motor_ctrl_dt_us,
                       (unsigned)p->fault);
        App_Log_Raw(s_motor_ctrl_line);
    }
}

#else /* APP_MOTOR_CTRL_LOG_ENABLE == 0：只静默文本，逻辑全部保留 */

#define App_MotorCtrl_LogInit()                            do { } while (0)
#define App_MotorCtrl_LogTarget(idx, tgt)                  do { (void)(idx); (void)(tgt); } while (0)
#define App_MotorCtrl_LogStart(idx, tgt)                   do { (void)(idx); (void)(tgt); } while (0)
#define App_MotorCtrl_LogStop(idx, why, prev, flt, clr)    \
    do { (void)(idx); (void)(why); (void)(prev); (void)(flt); (void)(clr); } while (0)
#define App_MotorCtrl_LogFault(idx, flt)                   do { (void)(idx); (void)(flt); } while (0)
#define App_MotorCtrl_LogPeriodic(dt)                      do { (void)(dt); } while (0)

#endif /* APP_MOTOR_CTRL_LOG_ENABLE */

/* --------------------------------------------------------------------------- */
/* 消抖（与 T015/V1 一致，不改按键语义）                                        */
/* --------------------------------------------------------------------------- */

/**
 * @brief 用实测电平建立按键初始稳定态。
 *
 * @param[in,out] key 消抖状态，四个字段全部覆盖
 * @param[in] raw 逻辑有效电平（1=按下，0=松开）
 * @param[in] now 当前 tick（ms）
 * @note 上电调用一次：按住上电不会立刻产生按下事件。
 */
static void App_MotorCtrl_KeySync(App_MotorCtrl_KeyState_t *key, uint8_t raw, TickType_t now)
{
    key->candidate     = raw;
    key->stable        = raw;
    key->cand_tick     = now;
    key->released_seen = (raw == 0U) ? 1U : 0U;
}

/**
 * @brief 推进按键状态机，识别一次确认松开后的按下沿。
 *
 * @param[in,out] key 消抖状态（候选/稳定电平、时刻、是否见过松开）
 * @param[in] raw 逻辑有效电平（1=按下，0=松开）
 * @param[in] now 当前 tick（ms）
 * @return 1=本拍产生一次按下事件；0=无事件
 * @note 长按不再连发；消抖 20 ms（APP_MOTOR_CTRL_DEBOUNCE_MS）。
 */
static uint8_t App_MotorCtrl_KeyUpdate(App_MotorCtrl_KeyState_t *key, uint8_t raw, TickType_t now)
{
    if (raw != key->candidate)
    {
        key->candidate = raw;
        key->cand_tick = now;
        return 0U;
    }

    if (raw == key->stable)
    {
        return 0U;
    }

    if ((TickType_t)(now - key->cand_tick) < (TickType_t)pdMS_TO_TICKS(APP_MOTOR_CTRL_DEBOUNCE_MS))
    {
        return 0U;
    }

    key->stable = raw;

    if (raw == 0U)
    {
        key->released_seen = 1U;
        return 0U;
    }

    if (key->released_seen == 0U)
    {
        return 0U;
    }

    key->released_seen = 0U;
    return 1U;                                  /* 长按不再连发 */
}

/* --------------------------------------------------------------------------- */
/* 执行机构                                                                     */
/* --------------------------------------------------------------------------- */

/**
 * @brief 首次需要非零输出时显式使能共享 STBY。
 *
 * @return 1=已使能（一次覆盖 B/C 两路）；0=电机未就绪或使能失败
 * @note 成功后 s_enabled 置位，后续调用直接返回 1，不重复使能。
 */
static uint8_t App_MotorCtrl_EnsureEnabled(void)
{
    if (s_enabled != 0U)
    {
        return 1U;
    }

    if (Motor_IsReady() == 0U)
    {
        return 0U;
    }

    if (Motor_Enable() == 0U)
    {
        return 0U;
    }

    if (Motor_IsEnabled() == 0U)
    {
        return 0U;
    }

    s_enabled = 1U;
    g_app_motor_ctrl_motor_on = 1U;
    return 1U;
}

/**
 * @brief 把本次驱动返回值写进对应一路的状态可观察量。
 *
 * @param[in] idx 路径索引（0=B，1=C）
 * @param[in] status Motor_Status_t 驱动返回值
 */
static void App_MotorCtrl_StoreStatus(uint8_t idx, Motor_Status_t status)
{
    if (idx == APP_MOTOR_CTRL_PATH_B)
    {
        g_app_motor_ctrl_b_status = (uint32_t)status;
    }
    else
    {
        g_app_motor_ctrl_c_status = (uint32_t)status;
    }
}

/**
 * @brief 下发一路占空比：0 走显式 Stop，非 0 先使能再 SetDuty。
 *
 * @param[in] idx 路径索引（0=B，1=C）
 * @param[in] pct 目标占空比（%），本模块只给 0..APP_MOTOR_CTRL_PWM_MAX_INT（30）
 * @note 驱动返回非 OK 时走 App_Tasks_FaultStop 关全板；已在停止态则跳过重复下发。
 */
static void App_MotorCtrl_PathApplyDuty(uint8_t idx, int16_t pct)
{
    App_MotorCtrl_Path_t *p = &s_motor_ctrl_path[idx];
    Motor_Status_t        status;

    if (pct <= 0)
    {
        /* 已经是停止态就不重复下发；从非 0 切到 0 时必定走一次显式 Stop */
        if ((p->duty == 0) &&
            (((idx == APP_MOTOR_CTRL_PATH_B) ? g_app_motor_ctrl_b_status
                                             : g_app_motor_ctrl_c_status) == (uint32_t)MOTOR_ST_OK))
        {
            return;
        }

        if (Motor_IsReady() == 0U)
        {
            p->duty = 0;
            if (idx == APP_MOTOR_CTRL_PATH_B)
            {
                g_app_motor_ctrl_b_duty = 0;
            }
            else
            {
                g_app_motor_ctrl_c_duty = 0;
            }
            return;
        }

        pct    = 0;
        status = (idx == APP_MOTOR_CTRL_PATH_B) ? MotorB_Stop() : MotorC_Stop();
    }
    else
    {
        if (App_MotorCtrl_EnsureEnabled() == 0U)
        {
            App_MotorCtrl_StoreStatus(idx, MOTOR_ST_NOT_READY);
            App_Tasks_FaultStop(APP_FAULT_MOTOR_CTRL, __FILE__, __LINE__);
        }
        status = (idx == APP_MOTOR_CTRL_PATH_B) ? MotorB_SetDuty(pct) : MotorC_SetDuty(pct);
    }

    App_MotorCtrl_StoreStatus(idx, status);

    if (status != MOTOR_ST_OK)
    {
        /* 驱动拒绝（未就绪/未使能/越界的反向）：沿用 T015 的全板关断路径 */
        App_Tasks_FaultStop(APP_FAULT_MOTOR_CTRL, __FILE__, __LINE__);
    }

    p->duty = pct;
    if (idx == APP_MOTOR_CTRL_PATH_B)
    {
        g_app_motor_ctrl_b_duty = pct;
    }
    else
    {
        g_app_motor_ctrl_c_duty = pct;
    }
}

/**
 * @brief 停一路：清目标与保护累计、复位 PI，按需解除锁存。
 *
 * @param[in] idx 路径索引（0=B，1=C）
 * @param[in] why 停机原因短 ASCII（"rpm0"/"link0"/"keyclear"，日志用），可为 NULL
 * @param[in] clear_latch 1=同时解除故障锁存；0=保留
 * @note 立即下发 0 占空比，不等下一拍。
 */
static void App_MotorCtrl_PathStop(uint8_t idx, const char *why, uint8_t clear_latch)
{
    App_MotorCtrl_Path_t *p    = &s_motor_ctrl_path[idx];
    int32_t               prev = p->target_rpm;

    p->target_rpm   = 0;
    p->invalid_run_us = 0U;
    p->overrun_run    = 0U;
    p->nofb_run_us    = 0U;
    p->rev_run_us     = 0U;

    PID_Reset(&p->pid);                      /* 清积分，下一次起步从零开始 */
    App_MotorCtrl_PathApplyDuty(idx, 0);     /* 立即停：不等下一拍 */

    if (idx == APP_MOTOR_CTRL_PATH_B)
    {
        g_app_motor_ctrl_b_target_rpm   = 0;
        g_app_motor_ctrl_b_integral_x10 = 0;
    }
    else
    {
        g_app_motor_ctrl_c_target_rpm   = 0;
        g_app_motor_ctrl_c_integral_x10 = 0;
    }

    if (clear_latch != 0U)
    {
        p->fault = MOTOR_CTRL_FAULT_NONE;
        if (idx == APP_MOTOR_CTRL_PATH_B)
        {
            g_app_motor_ctrl_fault = (uint32_t)MOTOR_CTRL_FAULT_NONE;
        }
        else
        {
            g_app_motor_ctrl_c_fault = (uint32_t)MOTOR_CTRL_FAULT_NONE;
        }
    }

    App_MotorCtrl_LogStop(idx, why, prev,
                          (idx == APP_MOTOR_CTRL_PATH_B) ? g_app_motor_ctrl_fault
                                                         : g_app_motor_ctrl_c_fault,
                          clear_latch);
}

/**
 * @brief 锁存一路故障并立即停机。
 *
 * @param[in] idx 路径索引（0=B，1=C）
 * @param[in] fault 故障码（1..6；MOTOR_CTRL_FAULT_NONE 无意义）
 * @note 锁存后该路只接受本路按键解锁，链路目标一律被拒。
 */
static void App_MotorCtrl_PathLatch(uint8_t idx, App_MotorCtrl_Fault_t fault)
{
    App_MotorCtrl_Path_t *p = &s_motor_ctrl_path[idx];

    p->fault      = fault;
    p->target_rpm = 0;

    PID_Reset(&p->pid);
    App_MotorCtrl_PathApplyDuty(idx, 0);     /* 故障即停机，绝不让旧控制量继续输出 */

    if (idx == APP_MOTOR_CTRL_PATH_B)
    {
        g_app_motor_ctrl_fault          = (uint32_t)fault;
        g_app_motor_ctrl_b_target_rpm   = 0;
        g_app_motor_ctrl_b_integral_x10 = 0;
    }
    else
    {
        g_app_motor_ctrl_c_fault        = (uint32_t)fault;
        g_app_motor_ctrl_c_target_rpm   = 0;
        g_app_motor_ctrl_c_integral_x10 = 0;
    }

    App_MotorCtrl_LogFault(idx, (uint32_t)fault);
}

/**
 * @brief 解除一路故障锁存并清保护累计。
 *
 * @param[in] idx 路径索引（0=B，1=C）
 * @note 由该路按键按下触发，本拍不改目标转速；日志以 why="keyclear" 记录。
 */
static void App_MotorCtrl_PathClearFault(uint8_t idx)
{
    App_MotorCtrl_Path_t *p = &s_motor_ctrl_path[idx];

    p->fault = MOTOR_CTRL_FAULT_NONE;
    p->invalid_run_us = 0U;
    p->overrun_run    = 0U;
    p->nofb_run_us    = 0U;
    p->rev_run_us     = 0U;

    if (idx == APP_MOTOR_CTRL_PATH_B)
    {
        g_app_motor_ctrl_fault = (uint32_t)MOTOR_CTRL_FAULT_NONE;
    }
    else
    {
        g_app_motor_ctrl_c_fault = (uint32_t)MOTOR_CTRL_FAULT_NONE;
    }

    App_MotorCtrl_LogStop(idx, "keyclear", 0, (uint32_t)MOTOR_CTRL_FAULT_NONE, 1U);
}

/**
 * @brief 按一次按键步进调整一路目标转速。
 *
 * @param[in] idx 路径索引（0=B，1=C）
 * @param[in] direction +1=上调一档；-1=下调一档
 * @note 步长 10 RPM（APP_MOTOR_CTRL_RPM_STEP），限幅 0..60；锁存中只解锁不改目标。
 */
static void App_MotorCtrl_PathAdjust(uint8_t idx, int8_t direction)
{
    App_MotorCtrl_Path_t *p = &s_motor_ctrl_path[idx];
    int32_t               prev;
    int32_t               next;

    if (p->fault != MOTOR_CTRL_FAULT_NONE)
    {
        /* 锁存中：本次按键只用来解除锁存，不改目标（不让一手抖就重新起转） */
        App_MotorCtrl_PathClearFault(idx);
        return;
    }

    prev = p->target_rpm;
    next = prev + ((int32_t)direction * (int32_t)APP_MOTOR_CTRL_RPM_STEP);

    if (next > (int32_t)APP_MOTOR_CTRL_RPM_MAX)
    {
        next = (int32_t)APP_MOTOR_CTRL_RPM_MAX;
    }
    else if (next < (int32_t)APP_MOTOR_CTRL_RPM_MIN)
    {
        next = (int32_t)APP_MOTOR_CTRL_RPM_MIN;
    }

    if (next == prev)
    {
        return;                        /* 已在边界：保持原值，不回绕，也不重复下发 */
    }

    /* 目标变化意味着工况变化：清掉这一路上一段的保护累计 */
    p->invalid_run_us = 0U;
    p->overrun_run    = 0U;
    p->nofb_run_us    = 0U;
    p->rev_run_us     = 0U;
    g_app_motor_ctrl_event_count++;

    if (next == 0)
    {
        App_MotorCtrl_PathStop(idx, "rpm0", 0U);  /* 目标减到 0：显式停机，但不解除锁存 */
        return;
    }

    p->target_rpm = next;
    if (idx == APP_MOTOR_CTRL_PATH_B)
    {
        g_app_motor_ctrl_b_target_rpm = next;
    }
    else
    {
        g_app_motor_ctrl_c_target_rpm = next;
    }

    if (prev == 0)
    {
        p->start_us = s_uptime_us;     /* 宽限起点：起转阶段不判无反馈/反向 */
        PID_Reset(&p->pid);
        App_MotorCtrl_LogStart(idx, next);
    }
    else
    {
        App_MotorCtrl_LogTarget(idx, next);
    }
}

#if (LINK_ENABLE != 0)
/**
 * @brief 写入一路绝对目标转速（上位机链路入口）。
 *
 * @param[in] idx 路径索引（0=B，1=C）
 * @param[in] rpm 目标转速（RPM），越界限幅到 0..60；锁存中的那一路直接忽略
 * @note 与 App_MotorCtrl_PathAdjust 共用一套不变量：目标变化清保护累计、
 *       0 显式停机（不解锁）、从 0 起转重设宽限起点并清 PID 积分。
 *       两处必须同步修改，这是刻意保留的重复（拆分支比复制更易引入回归）。
 */
static void App_MotorCtrl_PathSetRpm(uint8_t idx, int16_t rpm)
{
    App_MotorCtrl_Path_t *p = &s_motor_ctrl_path[idx];
    int32_t               next = (int32_t)rpm;

    /* 锁存中的那一路不接受链路目标：故障没清掉之前只能由人按键解除 */
    if (p->fault != MOTOR_CTRL_FAULT_NONE)
    {
        return;
    }

    if (next > (int32_t)APP_MOTOR_CTRL_RPM_MAX)
    {
        next = (int32_t)APP_MOTOR_CTRL_RPM_MAX;
    }
    else if (next < (int32_t)APP_MOTOR_CTRL_RPM_MIN)
    {
        next = (int32_t)APP_MOTOR_CTRL_RPM_MIN;
    }

    if (next == (int32_t)p->target_rpm)
    {
        return;                        /* 没变化：不重复下发，不清保护累计 */
    }

    p->invalid_run_us = 0U;
    p->overrun_run    = 0U;
    p->nofb_run_us    = 0U;
    p->rev_run_us     = 0U;
    g_app_motor_ctrl_event_count++;

    if (next == 0)
    {
        App_MotorCtrl_PathStop(idx, "link0", 0U);
        return;
    }

    if (p->target_rpm == 0)
    {
        p->start_us = s_uptime_us;
        PID_Reset(&p->pid);
        p->target_rpm = next;
        App_MotorCtrl_LogStart(idx, next);
    }
    else
    {
        p->target_rpm = next;
        App_MotorCtrl_LogTarget(idx, next);
    }

    if (idx == APP_MOTOR_CTRL_PATH_B)
    {
        g_app_motor_ctrl_b_target_rpm = next;
    }
    else
    {
        g_app_motor_ctrl_c_target_rpm = next;
    }
}

/**
 * @brief 取链路上位机新目标并写入两路闭环。
 *
 * @note 每拍一次，Link_TakeTarget 取值即清变化标记，无新目标直接返回。
 *       B/C 与左右的对应由 LINK_LEFT_IS_B 决定，未标定时按 B=左；
 *       目标为 0 由 App_MotorCtrl_PathSetRpm 内部走停机，此处不另判使能。
 */
static void App_MotorCtrl_LinkApply(void)
{
    int32_t left_rpm;
    int32_t right_rpm;

    if (Link_TakeTarget(&left_rpm, &right_rpm) == 0U)
    {
        return;
    }

    if (LINK_LEFT_IS_B != 0)
    {
        App_MotorCtrl_PathSetRpm(APP_MOTOR_CTRL_PATH_B, (int16_t)left_rpm);
        App_MotorCtrl_PathSetRpm(APP_MOTOR_CTRL_PATH_C, (int16_t)right_rpm);
    }
    else
    {
        App_MotorCtrl_PathSetRpm(APP_MOTOR_CTRL_PATH_B, (int16_t)right_rpm);
        App_MotorCtrl_PathSetRpm(APP_MOTOR_CTRL_PATH_C, (int16_t)left_rpm);
    }
}
#endif /* LINK_ENABLE */

/* --------------------------------------------------------------------------- */
/* PI 实例                                                                      */
/* --------------------------------------------------------------------------- */

/**
 * @brief 用当前生效的 Kp/Ki/Kd 重建两路 PID 实例。
 *
 * @return 1=两路均重建成功；0=参数被 PID_Init 拒绝（调用方按致命错误处理）
 * @note PID_Init 内部清空积分，同时把 g_app_motor_ctrl_*_integral_x10 归零以保持快照一致。
 */
static uint8_t App_MotorCtrl_ApplyPi(void)
{
    PID_Params_t param;
    uint8_t      idx;

    param.kp      = s_motor_ctrl_kp;
    param.ki      = s_motor_ctrl_ki;
    param.kd      = s_motor_ctrl_kd;
    param.out_min = APP_MOTOR_CTRL_PI_OUT_MIN_PCT;
    param.out_max = APP_MOTOR_CTRL_PWM_MAX_PCT;
    param.i_min   = APP_MOTOR_CTRL_INTEGRAL_MIN_PCT;
    param.i_max   = APP_MOTOR_CTRL_INTEGRAL_MAX_PCT;

    for (idx = 0U; idx < APP_MOTOR_CTRL_PATH_NUM; idx++)
    {
        if (PID_Init(&s_motor_ctrl_path[idx].pid, &param) == 0U)
        {
            return 0U;
        }
    }

    g_app_motor_ctrl_kp             = s_motor_ctrl_kp;
    g_app_motor_ctrl_ki             = s_motor_ctrl_ki;
    g_app_motor_ctrl_kd             = s_motor_ctrl_kd;
    g_app_motor_ctrl_b_integral_x10 = 0;     /* 重建后积分必为 0，快照同步 */
    g_app_motor_ctrl_c_integral_x10 = 0;
    return 1U;
}

/* --------------------------------------------------------------------------- */
/* 节拍                                                                         */
/* --------------------------------------------------------------------------- */

/**
 * @brief 阻塞等到下一个 10 ms 控制节拍点。
 *
 * @note 用 DWT 计时而非 vTaskDelayUntil：tick 粒度可能远大于 1 ms，会把节拍
 *       放大到 30~50 ms 并误触发 30 ms 超限保护。这里 vTaskDelay(1) 唤醒后用
 *       DWT 判周期，粒度不足只晚一个 tick；落后超过 4 个周期则对齐当前时刻、
 *       不补算漏掉的拍（g_app_motor_ctrl_resync_count 自增），等待上限 30 ms。
 *       只在控制任务上下文调用，不能从中断调用。
 */
static void App_MotorCtrl_Pace(void)
{
    static uint32_t s_anchor = 0U;
    static uint8_t  s_ready  = 0U;
    const uint32_t  period   = (uint32_t)((uint64_t)SystemCoreClock
                                          / (1000ULL / (uint64_t)APP_MOTOR_CTRL_CTRL_PERIOD_MS));
    uint32_t        guard    = 0U;
    uint32_t        now;

    now = Dwt_GetCycles();

    if (s_ready == 0U)
    {
        s_anchor = now;                 /* 第一拍只建基准，不延时 */
        s_ready  = 1U;
        return;
    }

    s_anchor += period;                 /* 锚点按标称周期推进，不随实际抖动漂移 */

    /* 落后超过 4 个周期（被更高优先级任务长期挤占）：直接对齐到当前时刻，
       不追补已错过的节拍（联调 B2：不追 tick 连算）。 */
    if ((int32_t)(now - s_anchor) > (int32_t)(period * 4U))
    {
        s_anchor = now;
        g_app_motor_ctrl_resync_count++;
        return;
    }

    while ((int32_t)(Dwt_GetCycles() - s_anchor) < 0)
    {
        vTaskDelay(1U);

        guard++;

        if (guard > (uint32_t)(APP_MOTOR_CTRL_DT_MAX_US / 1000U))
        {
            /* 极端情况下不无限等：重新对齐并记录一次重同步 */
            s_anchor = Dwt_GetCycles();
            g_app_motor_ctrl_resync_count++;
            break;
        }
    }
}

/* --------------------------------------------------------------------------- */
/* 一路一拍的闭环                                                               */
/* --------------------------------------------------------------------------- */

/**
 * @brief 一路的单拍闭环：停机判据 → PI → 限幅 → 下发 → 保护判据。
 *
 * @param[in] idx 路径索引（0=B，1=C）
 * @param[in] dt_us 本拍实测周期（us，DWT 测量），直接作为 PI 的 dt
 * @note 判定顺序固定：目标 0 → 已锁存 → 周期超限(>30000us) → 反馈无效 → PI →
 *       限幅 → 下发 → 宽限后无反馈/反向，任一步可提前 return 且不一定下发。
 *       只在 10 ms 控制任务上下文调用。
 */
static void App_MotorCtrl_PathCycle(uint8_t idx, uint32_t dt_us)
{
    App_MotorCtrl_Path_t *p = &s_motor_ctrl_path[idx];
    float                 dt_s;
    float                 measured;
    float                 out = 0.0f;
    PID_Status_t          st;
    int16_t               duty;

    /* ---- 3) 目标为 0：显式停机 + 复位积分，不进入 PI ---- */
    if (p->target_rpm == 0)
    {
        PID_Reset(&p->pid);
        if (idx == APP_MOTOR_CTRL_PATH_B)
        {
            g_app_motor_ctrl_b_integral_x10 = 0;
        }
        else
        {
            g_app_motor_ctrl_c_integral_x10 = 0;
        }
        App_MotorCtrl_PathApplyDuty(idx, 0);
        return;
    }

    /* ---- 4) 故障锁存中：保持停机，等该路按键解除 ---- */
    if (p->fault != MOTOR_CTRL_FAULT_NONE)
    {
        App_MotorCtrl_PathApplyDuty(idx, 0);
        return;
    }

    /* ---- 5) 周期严重超限：本拍不下发、不积分，连续超限才锁存 ---- */
    if (dt_us > (uint32_t)APP_MOTOR_CTRL_DT_MAX_US)
    {
        g_app_motor_ctrl_overrun_count++;
        p->overrun_run++;
        App_MotorCtrl_PathApplyDuty(idx, 0);

        if (p->overrun_run >= (uint32_t)APP_MOTOR_CTRL_OVERRUN_LATCH)
        {
            App_MotorCtrl_PathLatch(idx, MOTOR_CTRL_FAULT_LOOP_OVERRUN);
        }
        return;
    }
    p->overrun_run = 0U;

    /* ---- 6) 反馈无效：不按旧转速积分；连续超时才判故障 ---- */
    if (p->sample_valid == 0U)
    {
        p->invalid_run_us += dt_us;
        App_MotorCtrl_PathApplyDuty(idx, 0);

        if (p->invalid_run_us >= ((uint32_t)APP_MOTOR_CTRL_FB_TIMEOUT_MS * 1000U))
        {
            App_MotorCtrl_PathLatch(idx, MOTOR_CTRL_FAULT_SAMPLE_INVALID);
        }
        return;
    }
    p->invalid_run_us = 0U;

    /* ---- 7) PI：dt 用实测间隔；target/measured 同为 RPM；输出为占空比 % ---- */
    dt_s     = (float)dt_us / 1000000.0f;
    measured = (float)p->measured_x10 / 10.0f;

    st = PID_Calculate(&p->pid, (float)p->target_rpm, measured, dt_s, &out);
    if (st != PID_ST_OK)
    {
        g_app_motor_ctrl_pi_fail++;
        App_MotorCtrl_PathApplyDuty(idx, 0);
        App_MotorCtrl_PathLatch(idx, MOTOR_CTRL_FAULT_PID);
        return;
    }

    /* ---- 8) 限幅 + 正向：PI 参数已限到 [0, 30]，这里再兜一次，禁止反向驱动 ---- */
    if (out < APP_MOTOR_CTRL_PI_OUT_MIN_PCT)
    {
        out = APP_MOTOR_CTRL_PI_OUT_MIN_PCT;
    }
    if (out > APP_MOTOR_CTRL_PWM_MAX_PCT)
    {
        out = APP_MOTOR_CTRL_PWM_MAX_PCT;
    }

    {
        int32_t ip = App_MotorCtrl_Tenths(p->pid.integral);   /* 只读观察，不写回实例 */

        if (idx == APP_MOTOR_CTRL_PATH_B)
        {
            g_app_motor_ctrl_b_integral_x10 = ip;
        }
        else
        {
            g_app_motor_ctrl_c_integral_x10 = ip;
        }
    }

    duty = (int16_t)(out + 0.5f);
    if (duty > (int16_t)APP_MOTOR_CTRL_PWM_MAX_INT)
    {
        duty = (int16_t)APP_MOTOR_CTRL_PWM_MAX_INT;
    }
    if (duty < 0)
    {
        duty = 0;
    }
    App_MotorCtrl_PathApplyDuty(idx, duty);  /* 失败即 App_Tasks_FaultStop，不返回 */

    /* ---- 9) 起动宽限后的「无反馈」与「反向」检测 ---- */
    if ((s_uptime_us - p->start_us) >= ((uint64_t)APP_MOTOR_CTRL_START_GRACE_MS * 1000ULL))
    {
        if (measured <= -APP_MOTOR_CTRL_REVERSE_RPM)
        {
            p->rev_run_us += dt_us;
            if (p->rev_run_us >= ((uint32_t)APP_MOTOR_CTRL_REVERSE_MS * 1000U))
            {
                App_MotorCtrl_PathLatch(idx, MOTOR_CTRL_FAULT_DIRECTION);
                return;
            }
        }
        else
        {
            p->rev_run_us = 0U;
        }

        /* 已经给到足够占空比却仍几乎不转：编码器断线、线松或堵转 */
        if ((duty >= (int16_t)APP_MOTOR_CTRL_NO_FEEDBACK_DUTY_PCT) &&
            (measured <  APP_MOTOR_CTRL_NO_FEEDBACK_RPM) &&
            (measured > -APP_MOTOR_CTRL_NO_FEEDBACK_RPM))
        {
            p->nofb_run_us += dt_us;
            if (p->nofb_run_us >= ((uint32_t)APP_MOTOR_CTRL_NO_FEEDBACK_MS * 1000U))
            {
                App_MotorCtrl_PathLatch(idx, MOTOR_CTRL_FAULT_NO_FEEDBACK);
                return;
            }
        }
        else
        {
            p->nofb_run_us = 0U;
        }
    }
}

/**
 * @brief 读一路编码器并刷新转速与有效性快照。
 *
 * @param[in] idx 路径索引（0=B，1=C）
 * @note 读取失败只清 sample_valid 并保留上次转速，不在此判故障（由闭环累计超时）；
 *       对外的 rpm 经 App_MotorCtrl_Saturate16 限到 int16 范围。
 */
static void App_MotorCtrl_Sample(uint8_t idx)
{
    App_MotorCtrl_Path_t *p = &s_motor_ctrl_path[idx];
    int32_t               rpm_x10 = 0;
    uint8_t               ok;

    if (idx == APP_MOTOR_CTRL_PATH_B)
    {
        EncoderB_Data_t eb;

        ok = EncoderB_ReadSpeed(&eb);
        if (ok != 0U)
        {
            rpm_x10 = eb.rpm_x10;
        }
    }
    else
    {
        EncoderC_Data_t ec;

        ok = EncoderC_ReadSpeed(&ec);
        if (ok != 0U)
        {
            rpm_x10 = ec.rpm_x10;
        }
    }

    p->sample_valid = (ok != 0U) ? 1U : 0U;

    if (ok != 0U)
    {
        p->measured_x10 = rpm_x10;            /* int32_t：闭环输入不做 int16 窄化 */
        p->error_x10    = (p->target_rpm * 10) - p->measured_x10;
    }

    if (idx == APP_MOTOR_CTRL_PATH_B)
    {
        g_app_motor_ctrl_sample_valid  = (uint32_t)p->sample_valid;
        g_app_motor_ctrl_b_error_x10   = p->error_x10;
        if (ok != 0U)
        {
            g_app_motor_ctrl_b_rpm_x10 = App_MotorCtrl_Saturate16(rpm_x10);
        }
    }
    else
    {
        g_app_motor_ctrl_c_sample_valid = (uint32_t)p->sample_valid;
        g_app_motor_ctrl_c_error_x10    = p->error_x10;
        if (ok != 0U)
        {
            g_app_motor_ctrl_c_rpm_x10 = App_MotorCtrl_Saturate16(rpm_x10);
        }
    }
}

/* --------------------------------------------------------------------------- */
/* 一拍控制                                                                     */
/* --------------------------------------------------------------------------- */

/**
 * @brief 把两路闭环结果整块发布为一致快照。
 *
 * @note 控制拍末尾调用。先在任务上下文填好本地副本，再在短临界区里一次性拷进
 *       发布区并自增 seq；临界区内只做结构体赋值，不做浮点运算、不调驱动。
 *       屏幕与遥测只读这份快照（T026-R05）。
 */
static void App_MotorCtrl_PublishSnapshot(void)
{
    App_MotorCtrl_Snapshot_t    snap;
    const App_MotorCtrl_Path_t *pb;
    const App_MotorCtrl_Path_t *pc;

    pb = &s_motor_ctrl_path[APP_MOTOR_CTRL_PATH_B];
    pc = &s_motor_ctrl_path[APP_MOTOR_CTRL_PATH_C];

    snap.b_target_rpm = App_MotorCtrl_Saturate16(pb->target_rpm);
    snap.b_rpm_x10    = App_MotorCtrl_Saturate16(pb->measured_x10);
    snap.b_duty       = pb->duty;
    snap.b_status     = (uint16_t)g_app_motor_ctrl_b_status;
    snap.b_flt        = (uint8_t)pb->fault;
    snap.b_vld        = pb->sample_valid;

    snap.c_target_rpm = App_MotorCtrl_Saturate16(pc->target_rpm);
    snap.c_rpm_x10    = App_MotorCtrl_Saturate16(pc->measured_x10);
    snap.c_duty       = pc->duty;
    snap.c_status     = (uint16_t)g_app_motor_ctrl_c_status;
    snap.c_flt        = (uint8_t)pc->fault;
    snap.c_vld        = pc->sample_valid;

    snap.motor_on = s_enabled;
    snap.reserved = 0U;
    snap.tick     = (uint32_t)xTaskGetTickCount();

    taskENTER_CRITICAL();
    snap.seq = s_motor_ctrl_snap.seq + 1U;
    s_motor_ctrl_snap = snap;
    s_motor_ctrl_snap_ready = 1U;
    taskEXIT_CRITICAL();
}

/**
 * @brief 取电机两路的一致快照。
 *
 * @param[out] out 接收快照；为 NULL 时视为无效调用
 * @return 1=至少发布过一拍；0=从未发布或 out 为 NULL
 * @note 在临界区内整体拷贝，可跨任务调用，不能在中断里调用。
 */
uint8_t App_MotorCtrl_GetSnapshot(App_MotorCtrl_Snapshot_t *out)
{
    uint8_t ready;

    if (out == NULL)
    {
        return 0U;
    }

    taskENTER_CRITICAL();
    *out = s_motor_ctrl_snap;
    ready = s_motor_ctrl_snap_ready;
    taskEXIT_CRITICAL();

    return ready;
}

/**
 * @brief 执行一个完整控制周期：按键→采样→链路→两路闭环→发布。
 *
 * @param[in] dt_us 本拍实测周期（us，5000..30000 视为正常），直接作为 PI 的 dt
 * @note 只由电机控制任务每拍调用一次，本任务是两路编码器的唯一读取者。
 *       同路上下键同拍按下互相抵消；周期抖动由上层按实测 dt 补偿，本函数不等待。
 */
static void App_MotorCtrl_ControlCycle(uint32_t dt_us)
{
    TickType_t now_tick;
    uint8_t    ev_key0;
    uint8_t    ev_keyup;
    uint8_t    ev_key1;
    uint8_t    ev_key2;

    /* ---- 1) 按键：KEY0=B+、KEYUP=B-、KEY1=C+、KEY2=C-，各自独立 ---- */
    now_tick = xTaskGetTickCount();

    ev_key0  = App_MotorCtrl_KeyUpdate(&s_motor_ctrl_key0,  Key0_ReadRaw(),  now_tick);
    ev_keyup = App_MotorCtrl_KeyUpdate(&s_motor_ctrl_keyup, KeyUp_ReadRaw(), now_tick);
    ev_key1  = App_MotorCtrl_KeyUpdate(&s_motor_ctrl_key1,  Key1_ReadRaw(),  now_tick);
    ev_key2  = App_MotorCtrl_KeyUpdate(&s_motor_ctrl_key2,  Key2_ReadRaw(),  now_tick);

    /* 同一路的上/下键同拍按下：互相抵消，避免一次误触改两档 */
    if ((s_motor_ctrl_key0.stable != 0U) && (s_motor_ctrl_keyup.stable != 0U))
    {
        ev_key0  = 0U;
        ev_keyup = 0U;
    }
    if ((s_motor_ctrl_key1.stable != 0U) && (s_motor_ctrl_key2.stable != 0U))
    {
        ev_key1 = 0U;
        ev_key2 = 0U;
    }

    if (ev_key0 != 0U)
    {
        App_MotorCtrl_PathAdjust(APP_MOTOR_CTRL_PATH_B, +1);
    }
    else if (ev_keyup != 0U)
    {
        App_MotorCtrl_PathAdjust(APP_MOTOR_CTRL_PATH_B, -1);
    }
    else
    {
        /* 无事件 */
    }

    if (ev_key1 != 0U)
    {
        App_MotorCtrl_PathAdjust(APP_MOTOR_CTRL_PATH_C, +1);
    }
    else if (ev_key2 != 0U)
    {
        App_MotorCtrl_PathAdjust(APP_MOTOR_CTRL_PATH_C, -1);
    }
    else
    {
        /* 无事件 */
    }

    /* ---- 2) 采样：本任务是两路编码器的唯一读取者 ---- */
    App_MotorCtrl_Sample(APP_MOTOR_CTRL_PATH_B);
    App_MotorCtrl_Sample(APP_MOTOR_CTRL_PATH_C);

#if (LINK_ENABLE != 0)
    /* ---- 2b) 上位机链路：先让链路层走完超时/零速/斜坡，再取它的目标 ----
     * 顺序不能反：Link_OnControlTick() 内部会更新斜坡并置"有变化"标记，
     * 紧接着 LinkApply 取走，本拍闭环用的就是这一拍算出来的目标（零延迟）；
     * 反过来会固定多出一拍 10 ms 滞后。
     * 两者都只在电机任务里调用，不加额外锁；链路层内部临界区极短。 */
    Link_OnControlTick();
    App_MotorCtrl_LinkApply();
#endif

    /* ---- 3~9) 两路各自闭环，互不牵连 ---- */
    App_MotorCtrl_PathCycle(APP_MOTOR_CTRL_PATH_B, dt_us);
    App_MotorCtrl_PathCycle(APP_MOTOR_CTRL_PATH_C, dt_us);

    /* ---- 10) 本拍结果整块发布（屏幕/遥测只读这份，T026-R05） ---- */
    App_MotorCtrl_PublishSnapshot();
}

/* --------------------------------------------------------------------------- */
/* 任务                                                                         */
/* --------------------------------------------------------------------------- */

/**
 * @brief 电机控制任务主体：10 ms 一拍双路闭环，100 ms 日志（默认关闭）。
 *
 * @param[in] pvParameters FreeRTOS 任务参数，未使用
 * @return 无（死循环，不返回）
 * @note 启动时初始化 DWT 与两个编码器、重建 PI、显式下发 0 输出，并把时基起点
 *       放在全部初始化之后；注意 EncoderC_Init 会关 JTAG-DP 只留 SWD。
 */
static void App_MotorCtrlTask(void *pvParameters)
{
    uint32_t       dt_us;
    Motor_Status_t status;
    uint8_t        idx;

    (void)pvParameters;

    /* 时基与两个编码器无条件准备好：转速快照会被遥测读取，
       不能因为关掉日志就不初始化、不采样。Dwt_Init 幂等。
       EncoderC_Init 会把 AFIO_MAPR 的 SWJ_CFG 置 010（关 JTAG-DP、留 SW-DP），
       之后只能用 SWD 下载调试；EncoderB 只碰 PB6/PB7，不影响调试口。 */
    Dwt_Init();
    EncoderB_Init();
    EncoderC_Init();

    /* 两路闭环状态清零（B/C 同参数，但实例、积分、故障各自独立） */
    for (idx = 0U; idx < APP_MOTOR_CTRL_PATH_NUM; idx++)
    {
        App_MotorCtrl_Path_t *p = &s_motor_ctrl_path[idx];

        p->target_rpm     = 0;
        p->measured_x10   = 0;
        p->error_x10      = 0;
        p->duty           = 0;
        p->sample_valid   = 0U;
        p->fault          = MOTOR_CTRL_FAULT_NONE;
        p->start_us       = 0U;
        p->invalid_run_us = 0U;
        p->overrun_run    = 0U;
        p->nofb_run_us    = 0U;
        p->rev_run_us     = 0U;
    }

    /* PI 参数：Kd = 0，输出与积分都限在 [0, PWM_MAX]，保证不会给出反向驱动 */
    if (App_MotorCtrl_ApplyPi() == 0U)
    {
        /* 参数非法等于没有可用的闭环：不带着坏实例运行 */
        App_Tasks_FaultStop(APP_FAULT_MOTOR_CTRL, __FILE__, __LINE__);
    }

    /* 两路起步于零输出：显式下发一次 0，不依赖驱动上电默认值（4.1 A5） */
    if (Motor_IsReady() != 0U)
    {
        status = MotorB_Stop();
        g_app_motor_ctrl_b_status = (uint32_t)status;
        if (status != MOTOR_ST_OK)
        {
            App_Tasks_FaultStop(APP_FAULT_MOTOR_CTRL, __FILE__, __LINE__);
        }

        status = MotorC_Stop();
        g_app_motor_ctrl_c_status = (uint32_t)status;
        if (status != MOTOR_ST_OK)
        {
            App_Tasks_FaultStop(APP_FAULT_MOTOR_CTRL, __FILE__, __LINE__);
        }
    }

    /* 上电第一拍：用实测电平建立初始稳定态（松开上电 -> 第一次按下即可触发；
     * 按住上电 -> 必须先稳定松开，符合 4.1 A 段）。 */
    App_MotorCtrl_KeySync(&s_motor_ctrl_key0,  Key0_ReadRaw(),  xTaskGetTickCount());
    App_MotorCtrl_KeySync(&s_motor_ctrl_keyup, KeyUp_ReadRaw(), xTaskGetTickCount());
    App_MotorCtrl_KeySync(&s_motor_ctrl_key1,  Key1_ReadRaw(),  xTaskGetTickCount());
    App_MotorCtrl_KeySync(&s_motor_ctrl_key2,  Key2_ReadRaw(),  xTaskGetTickCount());

    /* 时基起点放在所有初始化之后：避免把初始化耗时算进第一拍 */
    s_dwt_cycles_last = Dwt_GetCycles();
    s_uptime_us       = 0U;
    s_dt_max_us       = 0U;
#if (APP_MOTOR_CTRL_LOG_ENABLE != 0)
    s_log_acc_us      = 0U;
#endif

    App_MotorCtrl_LogInit();            /* 参数只在上电打一次，启停/故障按变化打 */

    for (;;)
    {
        App_MotorCtrl_Pace();           /* DWT 定节拍：目标 10 ms，粒度不足也不放大 */
        App_Wdg_CheckIn(APP_WDG_ID_MOTOR_CTRL);

        dt_us = App_MotorCtrl_Tick();

        if (dt_us < (uint32_t)APP_MOTOR_CTRL_DT_MIN_US)
        {
            /* 早于半个周期就醒（相邻两拍挤在一起）：不连算、不下发，
               节拍锚点由 Pace 自己推进，这里只记一次重同步（联调 B2：不追补）。 */
            g_app_motor_ctrl_resync_count++;
            App_MotorCtrl_LogPeriodic(dt_us);
            continue;
        }

        if (dt_us > (uint32_t)APP_MOTOR_CTRL_DT_MAX_US)
        {
            /* 本拍已经严重超限：Pace 在自己的入口重新对齐，这里只补记重同步 */
            g_app_motor_ctrl_resync_count++;
        }

        if (dt_us > s_dt_max_us)
        {
            s_dt_max_us                  = dt_us;
            g_app_motor_ctrl_dt_max_us   = dt_us;
        }
        g_app_motor_ctrl_dt_us = dt_us;
        g_app_motor_ctrl_scan_count++;

        App_MotorCtrl_ControlCycle(dt_us);
        App_MotorCtrl_LogPeriodic(dt_us);
    }
}

/* --------------------------------------------------------------------------- */
/* 公开接口                                                                     */
/* --------------------------------------------------------------------------- */

/**
 * @brief 创建电机控制任务。
 *
 * @return pdPASS=创建成功；其它=失败（返回码另存于 g_app_motor_ctrl_create_ret）
 * @note 在调度器启动前由 App_Tasks 统一调用一次。
 */
BaseType_t App_MotorCtrl_Create(void)
{
    BaseType_t ret;

    ret = xTaskCreate(App_MotorCtrlTask,
                      APP_MOTOR_CTRL_TASK_NAME,
                      (configSTACK_DEPTH_TYPE)APP_MOTOR_CTRL_STACK_WORDS,
                      NULL,
                      (UBaseType_t)APP_MOTOR_CTRL_PRIORITY,
                      &g_app_motor_ctrl_task);
    g_app_motor_ctrl_create_ret = (int32_t)ret;

    return ret;
}

/************************ (C) COPYRIGHT *****END OF FILE****/

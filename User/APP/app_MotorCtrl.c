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
static uint8_t                  s_motor_ctrl_snap_ready = 0U;

/* 共用增益（两路同参数，保留变量是为了 PID_Init 与快照统一取值） */
static float s_motor_ctrl_kp = APP_MOTOR_CTRL_B_KP;
static float s_motor_ctrl_ki = APP_MOTOR_CTRL_B_KI;
static float s_motor_ctrl_kd = APP_MOTOR_CTRL_B_KD;

/* 共享 STBY 是否已使能 */
static uint8_t s_enabled = 0U;

/* 时基（DWT 周期数 -> us） */
static uint32_t s_dwt_cycles_last = 0U;
static uint64_t s_uptime_us       = 0U;
static uint32_t s_dt_us           = 0U;
static uint32_t s_dt_max_us       = 0U;
#if (APP_MOTOR_CTRL_LOG_ENABLE != 0)
static uint32_t s_log_acc_us      = 0U;   /* 只在日志开启时存在：关闭时它是无人读的死变量 */
#endif

/* --------------------------------------------------------------------------- */
/* 对外可观察量（定义）                                                         */
/* --------------------------------------------------------------------------- */

TaskHandle_t      g_app_motor_ctrl_task          = NULL;
volatile int32_t  g_app_motor_ctrl_create_ret    = 0;

volatile int16_t  g_app_motor_ctrl_b_duty        = 0;
volatile int16_t  g_app_motor_ctrl_c_duty        = 0;
volatile uint32_t g_app_motor_ctrl_b_status      = (uint32_t)MOTOR_ST_NOT_READY;
volatile uint32_t g_app_motor_ctrl_c_status      = (uint32_t)MOTOR_ST_NOT_READY;
volatile uint32_t g_app_motor_ctrl_scan_count    = 0;
volatile uint32_t g_app_motor_ctrl_event_count   = 0;
volatile uint32_t g_app_motor_ctrl_motor_on      = 0;

volatile int16_t  g_app_motor_ctrl_b_rpm_x10     = 0;
volatile int16_t  g_app_motor_ctrl_c_rpm_x10     = 0;
volatile int32_t  g_app_motor_ctrl_b_target_rpm  = 0;
volatile int32_t  g_app_motor_ctrl_c_target_rpm  = 0;
volatile int32_t  g_app_motor_ctrl_b_error_x10   = 0;
volatile int32_t  g_app_motor_ctrl_c_error_x10   = 0;
volatile int32_t  g_app_motor_ctrl_b_integral_x10 = 0;
volatile int32_t  g_app_motor_ctrl_c_integral_x10 = 0;
volatile uint32_t g_app_motor_ctrl_sample_valid  = 0;
volatile uint32_t g_app_motor_ctrl_c_sample_valid = 0;

volatile uint32_t g_app_motor_ctrl_dt_us          = 0;
volatile uint32_t g_app_motor_ctrl_dt_max_us      = 0;
volatile uint32_t g_app_motor_ctrl_overrun_count  = 0;
volatile uint32_t g_app_motor_ctrl_resync_count   = 0;
volatile uint32_t g_app_motor_ctrl_pi_fail        = 0;

volatile uint32_t g_app_motor_ctrl_fault          = (uint32_t)MOTOR_CTRL_FAULT_NONE;
volatile uint32_t g_app_motor_ctrl_c_fault        = (uint32_t)MOTOR_CTRL_FAULT_NONE;

volatile float    g_app_motor_ctrl_kp             = APP_MOTOR_CTRL_B_KP;
volatile float    g_app_motor_ctrl_ki             = APP_MOTOR_CTRL_B_KI;
volatile float    g_app_motor_ctrl_kd             = APP_MOTOR_CTRL_B_KD;

/* --------------------------------------------------------------------------- */
/* 时基与换算                                                                   */
/* --------------------------------------------------------------------------- */

/**
  * @brief  把周期数换算成 us（64 位中间量，长间隔不溢出）。
  * @param  cycles  周期数
  * @retval 对应的 us（超过 uint32 上限时饱和）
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
  * @brief  推进 DWT 时基，返回本拍到上一拍的真实间隔并累加 uptime。
  * @param  无
  * @retval 本拍实测间隔（us）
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
  * @brief  32 位转速值饱和到 int16（只用于遥测/显示快照，闭环不用窄化值）。
  * @param  v  转速 ×10
  * @retval int16 范围内的值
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
  * @brief  浮点数转 0.1 单位整数（四舍五入，不用浮点 printf）。
  * @param  v  待换算值
  * @retval v × 10 的整数表示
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

static char s_motor_ctrl_line[APP_MOTOR_CTRL_LOG_LINE_MAX];

/**
  * @brief  把 0.1 单位的整型值格式化成 "符号 + 整数.一位小数"。
  * @param  dst  输出缓冲
  * @param  cap  容量
  * @param  ok   1 = 值可信；0 = 显示 "--"
  * @param  x10  值 ×10
  * @retval 无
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
  * @brief  故障码转文本（日志用）。
  * @param  fault  App_MotorCtrl_Fault_t 取值
  * @retval 短名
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

/** @brief 上电参数行（只在上电打印一次）。 */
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
 * @brief  记录目标转速变更
 *
 * @param[in]     idx  电机索引
 * @param[in]     target_rpm  目标转速
 *
 * @retval 无
 */
static void App_MotorCtrl_LogTarget(uint8_t idx, int32_t target_rpm)
{
    (void)snprintf(s_motor_ctrl_line, sizeof(s_motor_ctrl_line),
                   "[MOTOR] evt=target path=%c target_rpm=%ld\r\n",
                   (idx == APP_MOTOR_CTRL_PATH_B) ? 'B' : 'C', (long)target_rpm);
    App_Log_Raw(s_motor_ctrl_line);
}

/**
 * @brief  记录电机启动事件
 *
 * @param[in]     idx  电机索引
 * @param[in]     target_rpm  目标转速
 *
 * @retval 无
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
 * @brief  记录电机停止事件及原因
 *
 * @param[in]     idx  电机索引
 * @param[in]     why  停止原因文本
 * @param[in]     prev_rpm  停止前转速
 * @param[in]     fault  故障位图
 * @param[in]     cleared  是否已清故障
 *
 * @retval 无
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
 * @brief  记录锁存的故障位
 *
 * @param[in]     idx  电机索引
 * @param[in]     fault  故障位图
 *
 * @retval 无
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
  * @brief  每 LOG_PERIOD_MS 输出两路各一行（先采样后打印，不额外读编码器）。
  * @param  dt_us  本拍实测周期（us）
  * @retval 无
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
  * @brief  用实测电平建立初始稳定态（上电按住不产生启动事件）。
  * @param  key  按键状态
  * @param  raw  逻辑有效值
  * @param  now  当前 tick
  * @retval 无
  */
static void App_MotorCtrl_KeySync(App_MotorCtrl_KeyState_t *key, uint8_t raw, TickType_t now)
{
    key->candidate     = raw;
    key->stable        = raw;
    key->cand_tick     = now;
    key->released_seen = (raw == 0U) ? 1U : 0U;
}

/**
  * @brief  推进按键状态机，识别「已确认松开 -> 稳定按下」这一个沿。
  * @param  key  按键状态
  * @param  raw  逻辑有效值
  * @param  now  当前 tick
  * @retval 1 = 本拍有一次按下事件；0 = 无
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
  * @brief  首次需要非零输出时显式使能共享 STBY（一次使能覆盖两路）。
  * @param  无
  * @retval 1 = 已使能；0 = 电机未就绪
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
  * @brief  把本次驱动返回值写进对应一路的可观察量。
  * @param  idx     路径索引
  * @param  status  驱动返回值
  * @retval 无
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
  * @brief  下发某一路占空比：0 走显式 Stop，非 0 先使能再 SetDuty。
  * @param  idx  路径索引
  * @param  pct  目标占空比（%），本模块只给 [0, PWM_MAX]
  * @retval 无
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
  * @brief  停止某一路、清零目标、复位 PI，并按需解除故障锁存。
  * @param  idx          路径索引
  * @param  why          停机原因（日志用，短 ASCII）
  * @param  clear_latch  1 = 同时解除故障锁存
  * @retval 无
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
  * @brief  记录并锁存某一路的故障：立即停机，该路按键只用于解除锁存。
  * @param  idx    路径索引
  * @param  fault  故障码
  * @retval 无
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
  * @brief  解除某一路的故障锁存（对应按键按下时调用，本拍不改目标）。
  * @param  idx  路径索引
  * @retval 无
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
  * @brief  按键调整某一路的目标转速（一次一步，限幅，不连发）。
  * @param  idx        路径索引
  * @param  direction  +1 = 增加，-1 = 减小
  * @retval 无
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
  * @brief  写入某一路的绝对目标转速（上位机链路专用，非按键步进）。
  * @param  idx  路径索引
  * @param  rpm  目标转速，RPM_MIN..RPM_MAX 之外会被限幅
  * @retval 无
  * @note   与 App_MotorCtrl_PathAdjust 保持同一套不变量：目标变化就清保护
  *         累计、目标到 0 显式停机（但不解除锁存）、从 0 起转时重设宽限起点
  *         并清 PID 积分。两处若有一处改了，另一处必须同步——这是刻意保留的
  *         重复，因为 PathAdjust 是"按键步进 + 锁存解除"的一体语义，把它的
  *         分支拆开比复制这 20 行更容易引入回归（PI 逻辑与参数不在本次改动内）。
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
  * @brief  取走上位机链路的新目标并写进两路闭环（每拍一次，取值即清标记）。
  * @param  无
  * @retval 无
  * @note   链路层在 STOP/超时/急停时会把目标清零并置"有变化"，所以这里
  *         不需要另判使能：目标为 0 就走 PathStop。B/C 与左右的对应由
  *         LINK_LEFT_IS_B 决定，未标定时按 B=左。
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
  * @brief  用当前生效的 Kp/Ki/Kd 重建两路 PID 实例（PID_Init 内部会清空积分）。
  * @param  无
  * @retval 1 = 重建成功；0 = 参数被 PID_Init 拒绝（调用方按致命错误处理）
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
  * @brief  等到下一个 10 ms 节拍点（用 DWT 计时，不用 vTaskDelayUntil）。
  *
  * @note   为什么不用 vTaskDelayUntil：pdMS_TO_TICKS(10) 的精度取决于 tick，
  *         实测 1 tick 可能远大于 1 ms（日志里 ms 与 tick_ms 的比值可看出），
  *         于是「10 ms 一拍」变成 30~50 ms 一拍，直接把 30 ms 超限保护打爆，
  *         连续三拍就锁存成 fault=2，电机永远起不来。
  *         vTaskDelay(1) 每 tick 醒一次、用 DWT 判是否够一个周期，
  *         粒度不够时也只是晚一个 tick，不会把周期放大成 tick 的整数倍。
  *         DWT 与 PI 的 dt 用的是同一个时基，两者天然一致。
  *
  * @param  无
  * @retval 无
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
  * @brief  某一路的单拍闭环：停机判据 -> PI -> 限幅 -> 下发 -> 保护判据。
  * @param  idx    路径索引
  * @param  dt_us  本拍实测周期（us），DWT 测量，直接作为 PI 的 dt
  * @retval 无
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
  * @brief  读取某一路编码器并刷新转速/有效性快照。
  * @param  idx  路径索引
  * @retval 无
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
  * @brief  一个控制周期：按键 -> 两路采样 -> 两路各自的 PI 与保护。
  * @param  dt_us  本拍实测周期（us），DWT 测量，直接作为 PI 的 dt
  * @retval 无
  */
/**
  * @brief  发布两路一致快照（控制拍末尾调用）。
  * @param  无
  * @retval 无
  * @note   先在任务上下文把整块填好，再在临界区里一次性拷进发布区，
  *         临界区里只做结构体赋值，不做浮点运算、不调驱动。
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
  * @brief  取电机两路的一致快照。
  * @param  out  输出；NULL 时为空操作
  * @retval 1 = 至少发布过一拍；0 = 尚未发布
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
 * @brief  执行一个控制周期：采样、PI 运算、输出与限幅
 *
 * @param[in]     dt_us  本周期实际时长（微秒）
 *
 * @retval 无
 * @note   周期抖动由上层按实际 dt 补偿，不在本函数内等待。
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
  * @brief  电机控制任务：10 ms 一拍双路闭环，100 ms 日志（默认关闭）。
  * @param  pvParameters  FreeRTOS 任务参数，未使用
  * @retval 无（不返回）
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
  * @brief  创建电机控制任务。
  * @param  无
  * @retval pdPASS = 创建成功；其它 = 失败（返回码另存于 g_app_motor_ctrl_create_ret）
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

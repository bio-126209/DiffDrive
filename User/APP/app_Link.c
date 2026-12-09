/**
  ******************************************************************************
  * @file    app_Link.c
  * @brief   上位机链路协议层（BM V1）：帧解析、指令分发、ACK、FEEDBACK
  * @author  DSH
  * @date    2026-12-08
  *
  * @note    协议正文见 联调.md 第 6781-6899 行。实现要点与硬约束对应关系：
  *
  *          【硬约束 1】帧边界由 LEN 计算，不用 0D 0A 判定。
  *          收到候选帧头后先等 6 字节读 LEN，再由 total = 22 + LEN 决定
  *          收齐到哪里；0D 0A 只在 20+LEN / 21+LEN 这两个偏移上校验。
  *          LEN > 64 视为坏候选，从候选头后一字节重新找头（允许重叠帧头）。
  *
  *          【硬约束 2】CRC16/CCITT-FALSE，poly=0x1021、init=0xFFFF、
  *          refin=false、refout=false、xorout=0。
  *          自测向量："123456789" -> 0x29B1（Link_Init 里跑一次，
  *          结果见 Link_SelfTestOk()；不通过则拒绝 ARM）。
  *
  *          【硬约束 3】500 ms 从字节实际到达时刻算。
  *          Usart2 在中断里给每个字节记 DWT->CYCCNT，本层用帧末字节的
  *          时间戳作为"最新合法 SET_VEL 的接收时刻"，与任务调度延迟无关。
  *
  *          【硬约束 5】逐字段编解码。所有多字节字段经 RdU16/RdU32/RdU64
  *          与 Wr* 拷贝，绝不对 buf 做强转（u64 非对齐访问会 HardFault）。
  *
  *          【硬约束 6】旧 SESSION 的 SET_VEL 回 BAD_SESSION；STOP/SOFT_ESTOP
  *          不受 SESSION/SEQ 约束。
  *          说明：BM.4 写"SET_VEL 不逐条 ACK"，而硬约束 6 要求旧令牌的
  *          SET_VEL 必须回 BAD_SESSION。这里取交集：只对"令牌不匹配"这一种
  *          拒绝回 ACK，且限速 1 次/100 ms（防回复风暴）；其余拒绝只计数，
  *          由 last_cmd_seq 与目标回显体现。理由写在 Link_ReplyBadSession。
  *
  *          【硬约束 7】零速判据用"编码器计数连续无变化"，不用速度阈值。
  *
  *          明确不做：里程计位姿积分（x/y/θ）。V1 反馈里没有这些字段，
  *          由上位机自己积分。
  ******************************************************************************
  */

#include "app_Link.h"

#include "stm32f4xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "Usart2.h"
#include "Dwt.h"
#include "app_Log.h"
#include "app_MotorCtrl.h"

#include <stddef.h>
#include <string.h>

/* ==========================================================================
 * 文件内私有状态
 * ========================================================================== */

/* 状态机主体：全部字段都只在这两个上下文里改
 *  - Link_Task（优先级 5）：解析、分发、发 ACK/反馈
 *  - Link_OnControlTick（电机任务，优先级 4）：超时、零速、斜坡
 * 共享字段一律在 LINK_LOCK() 里改，临界区都很短。 */
typedef struct
{
    uint8_t  state;             /* LINK_ST_* */
    uint8_t  owner;             /* LINK_OWNER_* */
    uint8_t  drive_en;          /* 1 = 允许电机输出（首条合法 SET_VEL 后置位） */
    uint8_t  deadline_on;       /* 1 = 500 ms 窗口在跑 */
    uint8_t  set_vel_seen;      /* 1 = 本会话已接受过 SET_VEL */

    uint32_t fault_bits;        /* LINK_FAULT_* */

    uint64_t session;           /* 当前令牌，永不为 0 */

    uint32_t last_cmd_seq;      /* 最近接受的新序号 */
    uint32_t deadline_cyc;      /* 窗口起算点：该帧末字节到达的 CYCCNT */

    int32_t  v_cmd;             /* 指令值 mm/s（回显用） */
    int32_t  w_cmd;             /* 指令值 mrad/s */
    int32_t  left_cmd;          /* 指令折算的轮速 mm/s */
    int32_t  right_cmd;
    int32_t  left_ramp;         /* 斜坡后的轮速 mm/s（真正下发的） */
    int32_t  right_ramp;
    int32_t  out_left_rpm;      /* 已发布给电机的目标（RPM） */
    int32_t  out_right_rpm;
} Link_Core_t;

static Link_Core_t s_core;                      /**< 链路核心状态（目标/指令/斜坡后的下发值），仅在临界区内改 */

static uint8_t  s_ready;        /**< 1 = Link_Init 完成 */
static uint8_t  s_selftest;     /**< CRC 自测结果：1 = 通过，0 = 失败 */

/* 帧装配缓冲：字节 + 各自到达时刻，一一对应 */
static uint8_t  s_rx_buf[LINK_FRAME_MAX];       /**< 待装配帧的原始字节 */
static uint32_t s_rx_cyc[LINK_FRAME_MAX];       /**< 与 s_rx_buf 一一对应的到达时刻（DWT 周期） */
static uint16_t s_rx_len;                       /**< 已装配字节数（0~LINK_FRAME_MAX） */

/* 编码器原始计数（只读 TIM4/TIM3->CNT，不干扰电机任务的采样器） */
static uint16_t s_enc_b_last;                   /**< B 路上次原始计数（16 位回绕） */
static uint16_t s_enc_c_last;                   /**< C 路上次原始计数（16 位回绕） */
static uint8_t  s_enc_inited;                   /**< 1 = 已取过首拍基准，可算差值 */
static uint8_t  s_zero_run;     /**< 连续"计数无变化"的拍数 */
static uint8_t  s_zero_speed;   /**< 1 = 已确认零速 */

static int64_t  s_count_b;      /**< 累计计数（B 路） */
static int64_t  s_count_c;      /**< 累计计数（C 路） */

static uint32_t s_target_dirty; /**< 1 = 目标有变化，等 Link_TakeTarget 取走 */

/* 时间基准 */
static uint32_t s_cyc_per_ms;   /**< 每毫秒的 DWT 周期数（= SystemCoreClock / 1000） */

/* 令牌生成器（不用于安全，只用于让旧会话失效，BM.5） */
static uint32_t s_rng_state;    /**< xorshift 状态，非密码学用途 */

/* 反馈序号与状态变化标记 */
static uint32_t s_fb_seq;       /**< 反馈帧序号，每发一帧自增 */
static uint32_t s_fb_pending;   /**< 1 = 有反馈待发（状态变化置位） */
static uint32_t s_fb_ms;        /**< 上次发反馈的时刻（ms） */

/* 首帧日志：只打一次，用来区分"收不到字节"和"字节被解析层丢掉" */
static uint8_t  s_first_frame_logged;     /**< 1 = 已打过首帧日志 */
static uint8_t  s_first_crc_logged;       /**< 1 = 已打过首条 CRC 不符日志 */

/* BAD_SESSION 回复限速 */
static uint32_t s_badsession_cyc;         /**< 上次回 BAD_SESSION 的 DWT 周期，限速用 */
static uint8_t  s_badsession_valid = 0U;  /**< 1 = s_badsession_cyc 已有基准 */

static TaskHandle_t s_task;               /**< 链路任务句柄，NULL = 未创建 */

/* 统计 */
Link_Stats_t g_app_link_stats;            /**< 链路收发与异常累计计数，供 Watch/遥测只读 */

/* ==========================================================================
 * 临界区
 * ========================================================================== */

/* 短临界区：只用来挡住"任务切换"这一种并发。
 * 链路任务（优先级 5）不会被电机任务（4）抢占；反过来电机任务在自己的临界区
 * 里改动 s_core，链路任务拿到 CPU 时看到的必然是一整套改完的状态。
 * 用 PRIMASK 而不是 taskENTER_CRITICAL：这几处都在任务上下文，改的是 64 位
 * 计数与多字段快照，需要"整段不可被 tick 打断"，不需要处理嵌套计数。 */
#define LINK_LOCK()      do { uint32_t link_pm_ = __get_PRIMASK(); __disable_irq()
#define LINK_UNLOCK()    __set_PRIMASK(link_pm_); } while (0)

/* ==========================================================================
 * 小端逐字段读写（硬约束 5：绝不强转结构体）
 * ========================================================================== */

/**
  * @brief  读小端 u16。
  * @param[in] p  指向 2 字节
  * @retval 值
  */
static uint16_t Link_RdU16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/**
  * @brief  读小端 u32。
  * @param[in] p  指向 4 字节
  * @retval 值
  */
static uint32_t Link_RdU32(const uint8_t *p)
{
    return ((uint32_t)p[0]) |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

/**
  * @brief  读小端 u64（逐字节拼，绝不做 8 字节强转）。
  * @param[in] p  指向 8 字节
  * @retval 值
  */
static uint64_t Link_RdU64(const uint8_t *p)
{
    uint64_t v = 0U;
    uint8_t  i;

    for (i = 0U; i < 8U; i++)
    {
        v |= ((uint64_t)p[i]) << (8U * i);
    }

    return v;
}

/**
  * @brief  读小端 i32（补码）。
  * @param[in] p  指向 4 字节
  * @retval 值
  */
static int32_t Link_RdI32(const uint8_t *p)
{
    uint32_t u = Link_RdU32(p);

    if (u >= 0x80000000UL)
    {
        return -(int32_t)(~u) - 1;
    }

    return (int32_t)u;
}

/**
  * @brief  写小端 u16。
  * @param[out] p  目标
  * @param[in] v  值
  */
static void Link_WrU16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

/**
  * @brief  写小端 u32。
  * @param[out] p  目标
  * @param[in] v  值
  */
static void Link_WrU32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

/**
  * @brief  写小端 u64（逐字节，不碰对齐）。
  * @param[out] p  目标
  * @param[in] v  值
  */
static void Link_WrU64(uint8_t *p, uint64_t v)
{
    uint8_t i;

    for (i = 0U; i < 8U; i++)
    {
        p[i] = (uint8_t)((v >> (8U * i)) & 0xFFU);
    }
}

/**
  * @brief  写小端 i64 的高 4 字节与低 4 字节（链表只用到 i64 计数）。
  * @param[out] p  目标
  * @param[in] v  值
  */
static void Link_WrI64(uint8_t *p, int64_t v)
{
    uint64_t u = (uint64_t)v;

    Link_WrU32(&p[0], (uint32_t)(u & 0xFFFFFFFFULL));
    Link_WrU32(&p[4], (uint32_t)((u >> 32) & 0xFFFFFFFFULL));
}

/* ==========================================================================
 * CRC16/CCITT-FALSE
 * ========================================================================== */

/**
  * @brief  CRC16/CCITT-FALSE：poly=0x1021、init=0xFFFF、refin=false、
  *         refout=false、xorout=0，逐位实现（不占表，1 B 约 8 次循环）。
  * @param[in] data  数据首地址
  * @param[in] len   长度
  * @retval CRC 值
  *
  * @note   自测向量（必须通过）：
  *           Link_Crc16("123456789", 9) == 0x29B1
  *         其他定点：
  *           Link_Crc16("", 0)          == 0xFFFF
  *           Link_Crc16("\x00", 1)      == 0xE1F0
  *         线上传输时低字节先发（与帧内其它字段一致）。
  */
uint16_t Link_Crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;
    uint8_t  bit;

    if (data == NULL)
    {
        return crc;
    }

    for (i = 0U; i < len; i++)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);

        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x8000U) != 0U)
            {
                crc = (uint16_t)((uint16_t)(crc << 1) ^ 0x1021U);
            }
            else
            {
                crc = (uint16_t)(crc << 1);
            }
        }
    }

    return crc;
}

/**
  * @brief  跑一次 CRC 自测向量。
  * @retval 1 = "123456789" -> 0x29B1 通过；0 = 不通过
  */
static uint8_t Link_CrcSelfTest(void)
{
    static const uint8_t  vector[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    static const uint8_t  zero[1]   = {0x00U};
    uint16_t              crc;

    crc = Link_Crc16(vector, 9U);
    if (crc != 0x29B1U)
    {
        return 0U;
    }

    /* 补两个边界点，防止"恰好对着一个值"的假通过 */
    if (Link_Crc16(zero, 0U) != 0xFFFFU)
    {
        return 0U;
    }
    if (Link_Crc16(zero, 1U) != 0xE1F0U)
    {
        return 0U;
    }

    return 1U;
}

/* ==========================================================================
 * 时间与会话令牌
 * ========================================================================== */

/**
  * @brief  读当前 CYCCNT。
  * @retval 32 位周期计数
  */
static uint32_t Link_NowCyc(void)
{
    return DWT->CYCCNT;
}

/**
  * @brief  CYCCNT 差值换算成毫秒（饱和到 u16 上限）。
  * @param[in] now     当前 CYCCNT
  * @param[in] arrive  到达时刻 CYCCNT
  * @retval 毫秒数，最大 65535
  * @note   32 位 CYCCNT 在 168 MHz 下 25.6 s 回绕。这里用无符号差值，
  *         只要真实间隔小于 25.6 s 就正确；超过 12.8 s（差值最高位为 1）
  *         说明计时域已经乱了，直接饱和成 65535，不猜。
  */
static uint16_t Link_AgeMs(uint32_t now, uint32_t arrive)
{
    uint32_t d = now - arrive;

    if ((d & 0x80000000UL) != 0U)
    {
        return 0xFFFFU;
    }

    if (s_cyc_per_ms == 0U)
    {
        return 0xFFFFU;
    }

    d = d / s_cyc_per_ms;
    if (d > 0xFFFFUL)
    {
        return 0xFFFFU;
    }

    return (uint16_t)d;
}

/**
  * @brief  生成一个新会话令牌（xorshift32，非 0、且不等于旧值）。
  * @param[in] old  旧令牌
  * @retval 新令牌
  * @note   不是认证密钥，只用于让旧 SESSION 失效（BM.5 原文）。
  */
static uint64_t Link_NewSession(uint64_t old)
{
    uint64_t v = 0U;
    uint8_t  i;
    uint32_t x = s_rng_state;

    for (i = 0U; i < 3U; i++)
    {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        v = (v << 21) | (uint64_t)(x & 0x1FFFFFUL);
    }

    s_rng_state = x;

    if (v == 0U)
    {
        v = 0x5A5A5A5A5A5A5A5AULL;
    }
    if (v == old)
    {
        v ^= 0xA5A5A5A5A5A5A5A5ULL;
        if (v == 0U)
        {
            v = 0x123456789ABCDEFULL;
        }
    }

    return v;
}

/* ==========================================================================
 * 单位换算
 * ========================================================================== */

/**
  * @brief  mm/s -> 电机 RPM（四舍五入）。
  * @param[in] mm_s  轮速 mm/s
  * @retval 目标转速 RPM
  */
static int32_t Link_MmSToRpm(int32_t mm_s)
{
    int64_t num  = (int64_t)mm_s * 600;
    int64_t den  = (int64_t)LINK_WHEEL_CIRC_MM_X10;
    int64_t half = den / 2;

    if (num >= 0)
    {
        return (int32_t)((num + half) / den);
    }

    return (int32_t)((num - half) / den);
}

/**
  * @brief  rpm×10 -> mm/s。
  * @param[in] rpm_x10  转速 ×10
  * @retval 轮速 mm/s
  */
static int32_t Link_RpmX10ToMmS(int32_t rpm_x10)
{
    return (int32_t)(((int64_t)rpm_x10 * (int64_t)LINK_WHEEL_CIRC_MM_X10) / 6000);
}

/* ==========================================================================
 * 目标发布（交给电机任务）
 * ========================================================================== */

/**
  * @brief  把当前斜坡目标换算成 RPM 并标记"有变化"。
  */
static void Link_PublishTarget(void)
{
    int32_t l;
    int32_t r;

    l = Link_MmSToRpm(s_core.left_ramp);
    r = Link_MmSToRpm(s_core.right_ramp);

    if (LINK_LEFT_IS_B != 0)
    {
        /* left = B，right = C */
    }
    else
    {
        int32_t t = l;

        l = r;
        r = t;
    }

    if ((l != s_core.out_left_rpm) || (r != s_core.out_right_rpm))
    {
        s_core.out_left_rpm  = l;
        s_core.out_right_rpm = r;
        s_target_dirty       = 1U;
    }
}

/**
  * @brief  取当前应下发给电机的目标转速（RPM）。
  * @param[out] left_rpm   输出：左轮；可为 NULL
  * @param[out] right_rpm  输出：右轮；可为 NULL
  * @retval 1 = 自上次调用后有变化；0 = 无变化
  * @note   B/C 与左右的对应关系由 LINK_LEFT_IS_B 决定；未标定时按 B=左。
  */
uint8_t Link_TakeTarget(int32_t *left_rpm, int32_t *right_rpm)
{
    uint8_t dirty;

    LINK_LOCK();
    if (left_rpm != NULL)
    {
        *left_rpm = s_core.out_left_rpm;
    }
    if (right_rpm != NULL)
    {
        *right_rpm = s_core.out_right_rpm;
    }
    dirty = (uint8_t)(s_target_dirty != 0U);
    s_target_dirty = 0U;
    LINK_UNLOCK();

    return dirty;
}

/* ==========================================================================
 * 状态迁移
 * ========================================================================== */

/**
  * @brief  立即撤权并回到安全状态（内部调用，调用方已持锁）。
  * @param[in] state  目标状态（LINK_ST_LINK_LOST / LINK_ST_FAULT）
  * @param[in] fault  要置位的故障位；0 表示不动 fault_bits
  * @note   清目标、清斜坡、关驱动许可、清窗口、更新令牌。
  */
static void Link_RevokeLocked(uint8_t state, uint32_t fault)
{
    s_core.state       = state;
    s_core.owner       = LINK_OWNER_NONE;
    s_core.drive_en    = 0U;
    s_core.deadline_on = 0U;
    s_core.set_vel_seen = 0U;

    s_core.v_cmd = 0;
    s_core.w_cmd = 0;
    s_core.left_cmd  = 0;
    s_core.right_cmd = 0;
    s_core.left_ramp  = 0;
    s_core.right_ramp = 0;

    if (fault != 0U)
    {
        s_core.fault_bits |= fault;
    }

    {
        uint64_t old = s_core.session;

        s_core.session = Link_NewSession(old);
        g_app_link_stats.session_roll++;
    }

    Link_PublishTarget();
    s_fb_pending = 1U;
}

/* ==========================================================================
 * 发送：ACK 与 FEEDBACK
 * ========================================================================== */

/**
  * @brief  组一帧（头、字段、CRC、0D 0A）。
  * @param[in] type     帧类型
  * @param[in] seq      序号
  * @param[in] session  令牌
  * @param[in] value    VALUE 首地址（len 为 0 时可为 NULL）
  * @param[in] len      VALUE 长度
  * @param[out] out      输出缓冲，至少 22+len 字节
  * @retval 整帧长度
  */
static uint16_t Link_BuildFrame(uint8_t type, uint32_t seq, uint64_t session,
                                const uint8_t *value, uint16_t len, uint8_t *out)
{
    uint16_t crc;

    out[0] = LINK_HEAD0;
    out[1] = LINK_HEAD1;
    out[2] = (uint8_t)LINK_VER;
    out[3] = type;
    Link_WrU16(&out[4], len);
    Link_WrU32(&out[6], seq);
    Link_WrU64(&out[10], session);

    if ((value != NULL) && (len > 0U))
    {
        memcpy(&out[18], value, (size_t)len);
    }

    /* CRC 覆盖 VER..VALUE 末字节，即从偏移 2 开始共 16+len 字节 */
    crc = Link_Crc16(&out[2], (uint16_t)(16U + len));
    Link_WrU16(&out[18U + len], crc);

    out[20U + len] = LINK_TAIL0;
    out[21U + len] = LINK_TAIL1;

    return (uint16_t)(22U + len);
}

/**
  * @brief  组并投递一条 ACK（30 B），高优先级抢在反馈前面。
  * @param[in] req_type  被回的请求类型
  * @param[in] result    LINK_RES_*
  * @param[in] seq       回显请求里的 SEQ
  */
static void Link_SendAck(uint8_t req_type, uint8_t result, uint32_t seq)
{
    uint8_t  value[LINK_ACK_VALUE_LEN];
    uint8_t  frame[LINK_FRAME_MAX];
    uint16_t len;

    value[0] = req_type;
    value[1] = result;
    value[2] = s_core.state;
    value[3] = s_core.owner;
    Link_WrU32(&value[4], s_core.fault_bits);

    len = Link_BuildFrame(LINK_TYPE_ACK, seq, s_core.session, value,
                          (uint16_t)LINK_ACK_VALUE_LEN, frame);

    if (Usart2_SendAsyncEx(frame, len, USART2_TX_PRIO_HIGH) != 0U)
    {
        g_app_link_stats.ack_sent++;
    }
    else
    {
        g_app_link_stats.tx_drop++;
    }

    /* 状态类 ACK 之后尽快补一条反馈（BM.7：状态变化尽快） */
    s_fb_pending = 1U;
}

/**
  * @brief  对"令牌不匹配"的 SET_VEL 回一条 BAD_SESSION（限速 1 次/100 ms）。
  * @param[in] seq  请求序号
  * @note   硬约束 6 与 BM.4"SET_VEL 不逐条 ACK"的取舍：
  *         只有"令牌不匹配"这一种拒绝回 ACK，其余拒绝（重号、越界、状态不符）
  *         仍按 BM.4 静默计数；并用 100 ms 限速防止上位机每 10 ms 发一条旧令牌
  *         就把下行塞满（82 B 反馈 + 30 B ACK 在 115200 下已占 60% 带宽）。
  */
static void Link_ReplyBadSession(uint32_t seq)
{
    uint32_t now = Link_NowCyc();

    if ((s_badsession_valid != 0U) &&
        ((uint32_t)(now - s_badsession_cyc) < (s_cyc_per_ms * 100U)))
    {
        return;
    }

    s_badsession_cyc   = now;
    s_badsession_valid = 1U;

    Link_SendAck(LINK_TYPE_SET_VEL, LINK_RES_BAD_SESSION, seq);
}

/**
  * @brief  组并投递一条 FEEDBACK（80 B），低优先级。
  */
static void Link_SendFeedback(void)
{
    App_MotorCtrl_Snapshot_t snap;
    uint8_t  value[LINK_FEEDBACK_VALUE_LEN];
    uint8_t  frame[LINK_FRAME_MAX];
    uint16_t len;
    uint32_t now_cyc;
    uint32_t now_ms;
    uint8_t  valid = 0U;
    int32_t  b_mm_s;
    int32_t  c_mm_s;
    int32_t  left_mm_s;
    int32_t  right_mm_s;
    int32_t  v_mm_s;
    int32_t  w_mrad;
    uint8_t  b_vld;
    uint8_t  c_vld;
    uint32_t age_ms;
    uint8_t  core_state;
    uint8_t  core_owner;
    uint8_t  core_dl_on;
    uint8_t  core_seen;
    uint32_t core_faults;
    uint32_t core_seq;
    uint32_t core_dl_cyc;
    uint32_t core_ramp_l;
    uint32_t core_ramp_r;
    uint64_t core_session;
    int64_t  cnt_b;
    int64_t  cnt_c;

    /* 核心状态在锁内整块拷一份再组帧：本任务是 s_core 的唯一写者，但电机
     * 任务每 10 ms 会改写 s_count_b/c（编码器累加）与 s_core.left_ramp。
     * 这里既要读 64 位计数、又要读 64 位令牌，不整块拷贝就可能组出"半新半旧"
     * 的帧；令牌撕裂最要命——上位机可能把一帧错令牌当成"自己被踢了"，
     * 直接走重新 ARM 流程。拷贝只有几十字节赋值，临界区 < 2 µs。 */
    LINK_LOCK();
    core_state   = s_core.state;
    core_owner   = s_core.owner;
    core_faults  = s_core.fault_bits;
    core_session = s_core.session;
    core_seq     = s_core.last_cmd_seq;
    core_dl_on   = s_core.deadline_on;
    core_seen    = s_core.set_vel_seen;
    core_dl_cyc  = s_core.deadline_cyc;
    core_ramp_l  = (uint32_t)s_core.left_ramp;
    core_ramp_r  = (uint32_t)s_core.right_ramp;
    cnt_b        = s_count_b;
    cnt_c        = s_count_c;
    LINK_UNLOCK();

    (void)App_MotorCtrl_GetSnapshot(&snap);

    b_vld = (uint8_t)((snap.b_vld != 0U) ? 1U : 0U);
    c_vld = (uint8_t)((snap.c_vld != 0U) ? 1U : 0U);

    b_mm_s = Link_RpmX10ToMmS((int32_t)snap.b_rpm_x10);
    c_mm_s = Link_RpmX10ToMmS((int32_t)snap.c_rpm_x10);

    if (LINK_LEFT_IS_B != 0)
    {
        left_mm_s  = b_mm_s;
        right_mm_s = c_mm_s;
    }
    else
    {
        left_mm_s  = c_mm_s;
        right_mm_s = b_mm_s;
    }

    if ((b_vld == 0U) || (c_vld == 0U))
    {
        /* 任一路无效就不给车体速度：宁可报"无效"，也不拿半条数据凑 */
        v_mm_s = 0;
        w_mrad = 0;
    }
    else
    {
        v_mm_s = (left_mm_s + right_mm_s) / 2;
        /* w = (v_r - v_l) / b [rad/s]，换成 mrad/s 再 ×1000：
         *   w_mrad = (v_r - v_l) * 1000 / b
         * 与 Link_SolveWheels 里的 left = v - w*b/2000 互为逆运算
         * （v_r - v_l = 2 * w*b/2000 = w*b/1000），两边必须同时改。 */
        w_mrad = (int32_t)(((int64_t)(right_mm_s - left_mm_s) * 1000) /
                           (int64_t)LINK_TRACK_B_MM);
    }

    if (b_vld != 0U)
    {
        valid |= (uint8_t)(1U << (LINK_LEFT_IS_B != 0 ? 0 : 1));  /* bit0 左速度 */
    }
    if (c_vld != 0U)
    {
        valid |= (uint8_t)(1U << (LINK_LEFT_IS_B != 0 ? 1 : 0));  /* bit1 右速度 */
    }
    valid |= 0x0CU;                       /* bit2/bit3：计数由本层自己累加，恒有效 */
    if ((b_vld != 0U) && (c_vld != 0U))
    {
        valid |= 0x10U;                   /* bit4：车体速度 */
    }

    now_cyc = Link_NowCyc();
    now_ms  = (uint32_t)xTaskGetTickCount();   /* 1 tick = 1 ms */

    if ((core_dl_on != 0U) && (core_seen != 0U))
    {
        age_ms = (uint32_t)Link_AgeMs(now_cyc, core_dl_cyc);
    }
    else
    {
        age_ms = 0xFFFFUL;
    }

    /* 逐字段写，顺序严格按 BM.7 偏移 */
    Link_WrU32(&value[0], now_ms);                       /* 0  sample_ms */
    Link_WrU32(&value[4], core_seq);                     /* 4  last_cmd_seq */
    Link_WrU16(&value[8], (uint16_t)((age_ms > 0xFFFFUL) ? 0xFFFFU : age_ms));
    value[10] = core_state;                              /* 10 state */
    value[11] = core_owner;                              /* 11 owner */
    Link_WrU32(&value[12], core_faults);                 /* 12 fault_bits */
    value[16] = valid;                                   /* 16 valid_bits */
    value[17] = (uint8_t)((snap.motor_on != 0U) ? 1U : 0U);  /* 17 drive_en */
    Link_WrU32(&value[18], (uint32_t)v_mm_s);            /* 18 v_actual */
    Link_WrU32(&value[22], (uint32_t)w_mrad);            /* 22 w_actual */
    Link_WrU32(&value[26], (uint32_t)left_mm_s);         /* 26 left_actual */
    Link_WrU32(&value[30], (uint32_t)right_mm_s);        /* 30 right_actual */
    Link_WrI64(&value[34], cnt_b);                       /* 34 left_count */
    Link_WrI64(&value[42], cnt_c);                       /* 42 right_count */
    Link_WrU32(&value[50], core_ramp_l);                 /* 50 left_target */
    Link_WrU32(&value[54], core_ramp_r);                 /* 54 right_target */

    len = Link_BuildFrame(LINK_TYPE_FEEDBACK, s_fb_seq, core_session, value,
                          (uint16_t)LINK_FEEDBACK_VALUE_LEN, frame);
    s_fb_seq++;

    if (Usart2_SendAsyncEx(frame, len, USART2_TX_PRIO_LOW) != 0U)
    {
        g_app_link_stats.feedback_sent++;
    }
    else
    {
        g_app_link_stats.tx_drop++;
    }

    s_fb_ms      = now_ms;
    s_fb_pending = 0U;
}

/* ==========================================================================
 * 指令处理
 * ========================================================================== */

/**
  * @brief  判断当前是否具备 ARM 条件（标定、CRC 自测、电机就绪）。
  * @retval 1 = 可以 ARM；0 = 不可以
  */
static uint8_t Link_IsReady(void)
{
    App_MotorCtrl_Snapshot_t snap;

    if (s_selftest == 0U)
    {
        return 0U;
    }
    if (LINK_CAL_VALID == 0)
    {
        return 0U;
    }

    /* 电机还没发布过快照：说明控制任务没跑起来，这时不能交控制权 */
    if (App_MotorCtrl_GetSnapshot(&snap) == 0U)
    {
        return 0U;
    }

    return 1U;
}

/**
  * @brief  把 v/w 折算成左右轮速，并做整条限幅检查。
  * @param[in] v_mm_s    车体线速度
  * @param[in] w_mrad    车体角速度
  * @param[out] left_out  输出：左轮 mm/s
  * @param[out] right_out 输出：右轮 mm/s
  * @retval 1 = 合法；0 = 越界（整条拒绝，且不续命）
  */
static uint8_t Link_SolveWheels(int32_t v_mm_s, int32_t w_mrad,
                                int32_t *left_out, int32_t *right_out)
{
    int64_t half_track;
    int64_t l;
    int64_t r;

    if ((v_mm_s > LINK_V_MAX_MM_S) || (v_mm_s < -LINK_V_MAX_MM_S))
    {
        return 0U;
    }
    if ((w_mrad > LINK_W_MAX_MRAD_S) || (w_mrad < -LINK_W_MAX_MRAD_S))
    {
        return 0U;
    }

    /* left = v - w*b/2000, right = v + w*b/2000（b 为 mm，w 为 mrad/s） */
    half_track = ((int64_t)w_mrad * (int64_t)LINK_TRACK_B_MM) / 2000;
    l = (int64_t)v_mm_s - half_track;
    r = (int64_t)v_mm_s + half_track;

    if ((l > LINK_WHEEL_MAX_MM_S) || (l < -LINK_WHEEL_MAX_MM_S) ||
        (r > LINK_WHEEL_MAX_MM_S) || (r < -LINK_WHEEL_MAX_MM_S))
    {
        return 0U;
    }

    if (LINK_ALLOW_REVERSE == 0)
    {
        if ((l < 0) || (r < 0))
        {
            return 0U;      /* 当前电机层不支持反转，负值整条拒绝 */
        }
    }

    *left_out  = (int32_t)l;
    *right_out = (int32_t)r;

    return 1U;
}

/**
  * @brief  处理 ARM。
  * @param[in] seq        请求序号
  * @param[in] session    请求令牌
  * @param[in] len        VALUE 长度
  * @param[in] arrive_cyc 该帧末字节到达时刻
  */
static void Link_CmdArm(uint32_t seq, uint64_t session, uint16_t len, uint32_t arrive_cyc)
{
    uint8_t result;

    if (len != 0U)
    {
        g_app_link_stats.rej_value++;
        Link_SendAck(LINK_TYPE_ARM, LINK_RES_BAD_VALUE, seq);
        return;
    }

    if (session != s_core.session)
    {
        g_app_link_stats.rej_session++;
        Link_SendAck(LINK_TYPE_ARM, LINK_RES_BAD_SESSION, seq);
        return;
    }

    if ((s_core.state != LINK_ST_DISABLED) && (s_core.state != LINK_ST_LINK_LOST))
    {
        /* REMOTE 中仅"尚无 SET_VEL、且原 ARM 完全相同"可幂等回 OK：
         * 不重置序号、不刷新窗口（BM.5） */
        if ((s_core.state == LINK_ST_REMOTE) &&
            (seq == 1U) &&
            (s_core.last_cmd_seq == 1U) &&
            (s_core.set_vel_seen == 0U))
        {
            Link_SendAck(LINK_TYPE_ARM, LINK_RES_OK, seq);
            return;
        }

        g_app_link_stats.rej_state++;
        Link_SendAck(LINK_TYPE_ARM, LINK_RES_BAD_STATE, seq);
        return;
    }

    if (seq != 1U)
    {
        g_app_link_stats.rej_seq++;
        Link_SendAck(LINK_TYPE_ARM, LINK_RES_STALE_SEQ, seq);
        return;
    }

    if (Link_IsReady() == 0U)
    {
        Link_SendAck(LINK_TYPE_ARM, LINK_RES_NOT_READY, seq);
        return;
    }

    /* 接受：进 REMOTE，目标清零，窗口从本帧末字节到达时刻起算 */
    s_core.state        = LINK_ST_REMOTE;
    s_core.owner        = LINK_OWNER_REMOTE;
    s_core.drive_en     = 0U;
    s_core.deadline_on  = 1U;
    s_core.set_vel_seen = 0U;
    s_core.last_cmd_seq = 1U;
    s_core.deadline_cyc = arrive_cyc;
    s_core.fault_bits  &= ~LINK_FAULT_CMD_TIMEOUT;

    s_core.v_cmd = 0;
    s_core.w_cmd = 0;
    s_core.left_cmd  = 0;
    s_core.right_cmd = 0;
    s_core.left_ramp  = 0;
    s_core.right_ramp = 0;
    Link_PublishTarget();

    Link_SendAck(LINK_TYPE_ARM, LINK_RES_OK, seq);
}

/**
  * @brief  处理 SET_VEL（不逐条 ACK，token 不符除外）。
  * @param[in] seq        请求序号
  * @param[in] session    请求令牌
  * @param[in] value      VALUE 首地址
  * @param[in] len        VALUE 长度
  * @param[in] arrive_cyc 该帧末字节到达时刻（续命基准）
  */
static void Link_CmdSetVel(uint32_t seq, uint64_t session, const uint8_t *value,
                           uint16_t len, uint32_t arrive_cyc)
{
    int32_t v_mm_s;
    int32_t w_mrad;
    int32_t l;
    int32_t r;

    if (len != 8U)
    {
        g_app_link_stats.rej_value++;
        return;
    }

    /* 硬约束 6：旧 SESSION 必须回 BAD_SESSION（限速） */
    if (session != s_core.session)
    {
        g_app_link_stats.rej_session++;
        Link_ReplyBadSession(seq);
        return;
    }

    if (s_core.state != LINK_ST_REMOTE)
    {
        g_app_link_stats.rej_state++;
        return;             /* 无控制权：静默丢弃，保持链路可用 */
    }

    if (seq <= s_core.last_cmd_seq)
    {
        g_app_link_stats.rej_seq++;
        return;             /* 重复/倒退：不改目标、不续命 */
    }

    v_mm_s = Link_RdI32(&value[0]);
    w_mrad = Link_RdI32(&value[4]);

    if (Link_SolveWheels(v_mm_s, w_mrad, &l, &r) == 0U)
    {
        g_app_link_stats.rej_value++;
        return;             /* 越界：整条拒绝，不续命 */
    }

    s_core.last_cmd_seq = seq;
    s_core.deadline_cyc = arrive_cyc;
    s_core.deadline_on  = 1U;
    s_core.set_vel_seen = 1U;
    s_core.v_cmd        = v_mm_s;
    s_core.w_cmd        = w_mrad;
    s_core.left_cmd     = l;
    s_core.right_cmd    = r;

    /* 首条合法 SET_VEL 才允许驱动（ARM 本身不拉高 STBY，BM.6） */
    if ((l != 0) || (r != 0))
    {
        s_core.drive_en = 1U;
    }

    g_app_link_stats.cmd_set_vel++;
}

/**
  * @brief  处理 STOP / SOFT_ESTOP（不受 SESSION、SEQ 约束）。
  * @param[in] seq    请求序号
  * @param[in] len    VALUE 长度
  * @param[in] soft   1 = SOFT_ESTOP，0 = DISARM_STOP
  */
static void Link_CmdStop(uint32_t seq, uint16_t len, uint8_t soft)
{
    uint8_t result = LINK_RES_OK;

    if (len != 0U)
    {
        result = LINK_RES_BAD_VALUE;
        g_app_link_stats.rej_value++;
        Link_SendAck(soft != 0U ? LINK_TYPE_SOFT_ESTOP : LINK_TYPE_DISARM_STOP,
                     result, seq);
        return;
    }

    if (soft != 0U)
    {
        g_app_link_stats.cmd_estop++;
        Link_RevokeLocked(LINK_ST_FAULT, LINK_FAULT_SOFT_ESTOP);
    }
    else
    {
        g_app_link_stats.cmd_stop++;

        /* FAULT 中 STOP 仍保持 FAULT（BM.4）：不清故障位、不改状态 */
        if (s_core.state == LINK_ST_FAULT)
        {
            s_core.owner       = LINK_OWNER_NONE;
            s_core.drive_en    = 0U;
            s_core.deadline_on = 0U;
            s_core.set_vel_seen = 0U;
            s_core.v_cmd = 0;
            s_core.w_cmd = 0;
            s_core.left_cmd  = 0;
            s_core.right_cmd = 0;
            s_core.left_ramp  = 0;
            s_core.right_ramp = 0;
            Link_PublishTarget();
            s_fb_pending = 1U;
        }
        else
        {
            /* 无活动会话时重复 STOP 幂等：不反复换令牌（BM.4） */
            if ((s_core.deadline_on != 0U) || (s_core.set_vel_seen != 0U) ||
                (s_core.state == LINK_ST_REMOTE))
            {
                Link_RevokeLocked(LINK_ST_DISABLED, 0U);
            }
            else
            {
                s_core.state = LINK_ST_DISABLED;
                s_core.owner = LINK_OWNER_NONE;
                s_core.drive_en = 0U;
                s_core.left_ramp  = 0;
                s_core.right_ramp = 0;
                Link_PublishTarget();
                s_fb_pending = 1U;
            }
        }
    }

    Link_SendAck(soft != 0U ? LINK_TYPE_SOFT_ESTOP : LINK_TYPE_DISARM_STOP,
                 LINK_RES_OK, seq);
}

/**
  * @brief  处理 CLEAR_FAULT：只在 FAULT 中、故障源已消失且已确认停止时清。
  * @param[in] seq      请求序号（必须为 1）
  * @param[in] session  请求令牌
  * @param[in] len      VALUE 长度
  */
static void Link_CmdClearFault(uint32_t seq, uint64_t session, uint16_t len)
{
    if (len != 0U)
    {
        g_app_link_stats.rej_value++;
        Link_SendAck(LINK_TYPE_CLEAR_FAULT, LINK_RES_BAD_VALUE, seq);
        return;
    }

    if (session != s_core.session)
    {
        g_app_link_stats.rej_session++;
        Link_SendAck(LINK_TYPE_CLEAR_FAULT, LINK_RES_BAD_SESSION, seq);
        return;
    }

    if (s_core.state != LINK_ST_FAULT)
    {
        g_app_link_stats.rej_state++;
        Link_SendAck(LINK_TYPE_CLEAR_FAULT, LINK_RES_BAD_STATE, seq);
        return;
    }

    if (seq != 1U)
    {
        g_app_link_stats.rej_seq++;
        Link_SendAck(LINK_TYPE_CLEAR_FAULT, LINK_RES_STALE_SEQ, seq);
        return;
    }

    /* 可清除的是"监督类"故障：软件急停/本地停止（本层自己置的），
     * 以及命令失联（链路断了就会发生，属瞬时监督结果，不是硬件故障）。
     * 其它活动故障（反馈无效、堵转、驱动拒绝、周期超限）必须等硬件恢复，
     * 否则清故障会掩盖真实问题。
     * 并且必须已确认零速（编码器计数连续无变化）。
     * 注：命令失联必须放进来，否则「急停时恰好也超时」会让 0x81 这类组合
     *     故障既清不掉（本函数拒）又 ARM 不了（FAULT 不允许 ARM），永久锁死。 */
    if (((s_core.fault_bits & ~(LINK_FAULT_SOFT_ESTOP | LINK_FAULT_CMD_TIMEOUT)) != 0U) ||
        (s_zero_speed == 0U))
    {
        Link_SendAck(LINK_TYPE_CLEAR_FAULT, LINK_RES_NOT_READY, seq);
        return;
    }

    g_app_link_stats.cmd_clear++;

    s_core.fault_bits   = 0U;
    s_core.state        = LINK_ST_DISABLED;
    s_core.owner        = LINK_OWNER_NONE;
    s_core.drive_en     = 0U;
    s_core.deadline_on  = 0U;
    s_core.set_vel_seen = 0U;
    s_core.last_cmd_seq = 0U;

    {
        uint64_t old = s_core.session;

        s_core.session = Link_NewSession(old);
        g_app_link_stats.session_roll++;
    }

    /* 清除故障绝不等于恢复运动：停在 DISABLED，等上位机重新 ARM */
    Link_SendAck(LINK_TYPE_CLEAR_FAULT, LINK_RES_OK, seq);
}

/**
  * @brief  帧分发入口。
  * @param[in] type       帧类型
  * @param[in] seq        序号
  * @param[in] session    令牌
  * @param[in] value      VALUE 首地址
  * @param[in] len        VALUE 长度
  * @param[in] arrive_cyc 该帧末字节到达时刻
  */
static void Link_Dispatch(uint8_t type, uint32_t seq, uint64_t session,
                          const uint8_t *value, uint16_t len, uint32_t arrive_cyc)
{
    /* 首帧：只打一次日志。收到它说明 USART2 的字节确实进了解析层，
     * 之后若还收不到反馈，问题就在发送侧（DMA/接线），不在接收。 */
    if (s_first_frame_logged == 0U)
    {
        s_first_frame_logged = 1U;
        App_Log_Printf("link: 首帧 TYPE=0x%02X SEQ=%u LEN=%u\r\n",
                       (unsigned)type, (unsigned)seq, (unsigned)len);
    }

    switch (type)
    {
        case LINK_TYPE_ARM:
            g_app_link_stats.cmd_arm++;
            Link_CmdArm(seq, session, len, arrive_cyc);
            break;

        case LINK_TYPE_SET_VEL:
            Link_CmdSetVel(seq, session, value, len, arrive_cyc);
            break;

        case LINK_TYPE_DISARM_STOP:
            Link_CmdStop(seq, len, 0U);
            break;

        case LINK_TYPE_SOFT_ESTOP:
            Link_CmdStop(seq, len, 1U);
            break;

        case LINK_TYPE_CLEAR_FAULT:
            Link_CmdClearFault(seq, session, len);
            break;

        case LINK_TYPE_QUERY:
            /* QUERY：仅供取新令牌与看状态，不改控制权、不续命 */
            g_app_link_stats.cmd_query++;
            Link_SendFeedback();
            break;

        default:
            /* 上行帧类型（0x81/0x82）或未知类型：忽略，不回复 */
            g_app_link_stats.rx_unknown_type++;
            break;
    }
}

/* ==========================================================================
 * 帧解析（硬约束 1：帧边界由 LEN 计算）
 * ========================================================================== */

/**
  * @brief  从装配缓冲头部丢掉 n 字节。
  * @param[in] n  字节数
  */
static void Link_DropBytes(uint16_t n)
{
    if (n >= s_rx_len)
    {
        s_rx_len = 0U;
        return;
    }

    memmove(&s_rx_buf[0], &s_rx_buf[n], (size_t)(s_rx_len - n));
    memmove(&s_rx_cyc[0], &s_rx_cyc[n], (size_t)(s_rx_len - n) * sizeof(uint32_t));
    s_rx_len = (uint16_t)(s_rx_len - n);
}

/**
  * @brief  在装配缓冲里推进解析：找头 -> 读 LEN -> 收齐 -> 校验 -> 分发。
  * @note   帧头候选失败时只丢 1 字节再找，这样重叠帧头（噪声里恰好出现
  *         AA 55）也能重新锁定；"灌 200 字节随机数仍能锁定第一帧"靠这条。
  */
static void Link_ParseStep(void)
{
    uint16_t len;
    uint16_t total;
    uint16_t crc_calc;
    uint16_t crc_wire;
    uint32_t arrive;
    uint8_t  type;
    uint64_t session;
    uint32_t seq;

    for (;;)
    {
        /* ---- 1) 半帧超时：从候选帧首字节到达时刻算，超过 100 ms 丢弃 ---- */
        if (s_rx_len > 0U)
        {
            uint32_t d = Link_NowCyc() - s_rx_cyc[0];

            if (((d & 0x80000000UL) == 0U) &&
                (s_cyc_per_ms != 0U) &&
                (d > (s_cyc_per_ms * LINK_FRAME_GAP_MS)))
            {
                g_app_link_stats.rx_gap_timeout++;
                s_rx_len = 0U;
                return;
            }
        }

        /* ---- 2) 对齐帧头 ---- */
        while ((s_rx_len >= 2U) &&
               !((s_rx_buf[0] == LINK_HEAD0) && (s_rx_buf[1] == LINK_HEAD1)))
        {
            Link_DropBytes(1U);
            g_app_link_stats.rx_resync++;
        }

        if (s_rx_len < 2U)
        {
            /* 只剩一个字节：若不是 0xAA 立刻丢掉，避免半帧状态卡住 */
            if ((s_rx_len == 1U) && (s_rx_buf[0] != LINK_HEAD0))
            {
                s_rx_len = 0U;
            }
            return;
        }

        /* ---- 3) 读 LEN（偏移 4，2 字节）---- */
        if (s_rx_len < 6U)
        {
            return;
        }

        len = Link_RdU16(&s_rx_buf[4]);
        if (len > LINK_VALUE_MAX)
        {
            g_app_link_stats.rx_drop_len++;
            Link_DropBytes(1U);     /* 从候选头后一字节重新找头 */
            g_app_link_stats.rx_resync++;
            continue;
        }

        total = (uint16_t)(22U + len);
        if (s_rx_len < total)
        {
            return;                 /* 半帧：等后续字节 */
        }

        /* ---- 4) 校验：VER、CRC、0D 0A（尾只在 LEN 算出的偏移上校验）---- */
        if (s_rx_buf[2] != (uint8_t)LINK_VER)
        {
            g_app_link_stats.rx_drop_ver++;
            Link_DropBytes(1U);
            g_app_link_stats.rx_resync++;
            continue;
        }

        crc_calc = Link_Crc16(&s_rx_buf[2], (uint16_t)(16U + len));
        crc_wire = Link_RdU16(&s_rx_buf[18U + len]);
        if (crc_calc != crc_wire)
        {
            g_app_link_stats.rx_drop_crc++;

            /* 首条 CRC 不符：多半是波特率/线序不对，打一次日志便于定位 */
            if (s_first_crc_logged == 0U)
            {
                s_first_crc_logged = 1U;
                App_Log_Printf("link: 首帧 CRC 不符 LEN=%u calc=0x%04X wire=0x%04X\r\n",
                               (unsigned)len, (unsigned)crc_calc, (unsigned)crc_wire);
            }

            Link_DropBytes(1U);
            g_app_link_stats.rx_resync++;
            continue;
        }

        if ((s_rx_buf[20U + len] != LINK_TAIL0) || (s_rx_buf[21U + len] != LINK_TAIL1))
        {
            g_app_link_stats.rx_drop_tail++;
            Link_DropBytes(1U);
            g_app_link_stats.rx_resync++;
            continue;
        }

        /* ---- 5) 分发：整帧校验通过才动状态 ---- */
        type    = s_rx_buf[3];
        seq     = Link_RdU32(&s_rx_buf[6]);
        session = Link_RdU64(&s_rx_buf[10]);
        arrive  = s_rx_cyc[total - 1U];   /* 末字节到达时刻 = 本帧"接收时刻" */

        g_app_link_stats.rx_frames++;

        Link_Dispatch(type, seq, session, &s_rx_buf[18], len, arrive);

        Link_DropBytes(total);
    }
}

/**
  * @brief  把一个字节压进装配缓冲并推进解析。
  * @param[in] b    字节
  * @param[in] cyc  到达时刻（CYCCNT）
  */
static void Link_PushByte(uint8_t b, uint32_t cyc)
{
    if (s_rx_len >= (uint16_t)LINK_FRAME_MAX)
    {
        /* 理论上不会走到：解析每压一个字节就会推进一次。
         * 保险起见丢掉最旧一字节，绝不让缓冲溢出。 */
        Link_DropBytes(1U);
        g_app_link_stats.rx_resync++;
    }

    s_rx_buf[s_rx_len] = b;
    s_rx_cyc[s_rx_len] = cyc;
    s_rx_len++;

    Link_ParseStep();
}

/* ==========================================================================
 * 控制拍：超时、零速、斜坡
 * ========================================================================== */

/**
  * @brief  采样两路编码器原始计数，更新累计值与零速判据（BM.6）。
  * @note   只读 TIM4->CNT / TIM3->CNT，不调用 EncoderB_ReadSpeed()：
  *         那是"调用即推进基准"的有状态采样器，电机任务是它唯一的读取者，
  *         链路层再调一次会打乱电机的 elapsed_us 与 delta_count。
  *         零速判据用"计数连续 N 拍完全不变"（硬约束 7），不用速度阈值：
  *         CPR=1364、轮径 68 mm 时 5 mm/s 只有 0.33 count/拍，速度阈值会抖。
  */
static void Link_UpdateZeroSpeed(void)
{
    uint16_t b = (uint16_t)(TIM4->CNT & 0xFFFFU);
    uint16_t c = (uint16_t)(TIM3->CNT & 0xFFFFU);

    if (s_enc_inited == 0U)
    {
        s_enc_b_last = b;
        s_enc_c_last = c;
        s_enc_inited = 1U;
        s_zero_run   = 0U;
        return;
    }

    if ((b == s_enc_b_last) && (c == s_enc_c_last))
    {
        if (s_zero_run < 0xFFU)
        {
            s_zero_run++;
        }
    }
    else
    {
        /* 任一路动过就重置：判据要求"连续无变化" */
        s_zero_run = 0U;
    }

    /* 有符号 16 位增量累加，自动处理 16 位定时器回绕。
     * i64 是两次 32 位写，链路任务会读它组反馈，所以这里用极短的
     * PRIMASK 临界区挡住任务切换（不是挡中断本身：本任务已是最低优先级
     * 之外的普通任务，任务切换只由 tick/PendSV 触发）。 */
    {
        uint32_t pm = __get_PRIMASK();

        __disable_irq();
        s_count_b += (int64_t)(int16_t)(uint16_t)(b - s_enc_b_last) * (int64_t)LINK_ENC_B_SIGN;
        s_count_c += (int64_t)(int16_t)(uint16_t)(c - s_enc_c_last) * (int64_t)LINK_ENC_C_SIGN;
        s_enc_b_last = b;
        s_enc_c_last = c;
        __set_PRIMASK(pm);
    }

    s_zero_speed = (s_zero_run >= (uint8_t)LINK_ZERO_SPEED_TICKS) ? 1U : 0U;
}

/**
  * @brief  目标斜坡：按加速度上限逼近指令轮速，换向必须先到零。
  * @param[in] cur   当前值
  * @param[in] tgt   目标值
  * @param[in] step  本拍最大步长
  * @retval 新的当前值
  * @note   BM.6 要求"反转先减到零、确认零速再换向"。V1 默认禁止反转
  *         （LINK_ALLOW_REVERSE=0），这里仍按通用写法处理换向，
  *         等电机层支持反转时不用改本函数。
  */
static int32_t Link_RampStep(int32_t cur, int32_t tgt, int32_t step)
{
    if (cur == tgt)
    {
        return cur;
    }

    if (((cur > 0) && (tgt < 0)) || ((cur < 0) && (tgt > 0)))
    {
        /* 换向：先回到 0，再等下一拍（零速确认后）才继续往反方向走 */
        if (cur > 0)
        {
            cur -= step;
            return (cur < 0) ? 0 : cur;
        }

        cur += step;
        return (cur > 0) ? 0 : cur;
    }

    if (tgt > cur)
    {
        cur += step;
        return (cur > tgt) ? tgt : cur;
    }

    cur -= step;
    return (cur < tgt) ? tgt : cur;
}

/**
  * @brief  控制拍钩子：由电机任务每 10 ms 调用。
  * @note   本函数必须短：电机任务是 10 ms 闭环，这里只做
  *         采样、比较、赋值，不做串口 IO、不做浮点、不打印。
  */
void Link_OnControlTick(void)
{
    uint32_t now_cyc;
    uint32_t age_cyc;
    uint32_t pm;
    int32_t  step;
    int32_t  l;
    int32_t  r;

    if (s_ready == 0U)
    {
        return;
    }

    /* ---- 1) 编码器计数与零速判据（不加锁：只在电机任务里写）---- */
    Link_UpdateZeroSpeed();

    now_cyc = Link_NowCyc();

    pm = __get_PRIMASK();
    __disable_irq();

    /* ---- 2) 500 ms 到期判定（硬约束 3：从字节到达时刻算）---- */
    if ((s_core.state == LINK_ST_REMOTE) && (s_core.deadline_on != 0U))
    {
        age_cyc = now_cyc - s_core.deadline_cyc;

        /* 兜底：差值大得离谱（远超 500 ms，甚至越过了 CYCCNT 回绕）时
         * 一律判过期，不做"精确补偿"——超时方向的误判必须是关断。 */
        if (((age_cyc & 0x80000000UL) != 0U) ||
            (age_cyc > LINK_AGE_GUARD_CYCLES) ||
            (age_cyc > (s_cyc_per_ms * LINK_CMD_TIMEOUT_MS)))
        {
            g_app_link_stats.timeout_trip++;
            Link_RevokeLocked(LINK_ST_LINK_LOST, LINK_FAULT_CMD_TIMEOUT);
        }
    }

    /* ---- 3) 电机侧活动故障 -> FAULT（BM.4：其余活动控制故障进 FAULT）---- */
    if (s_core.state == LINK_ST_REMOTE)
    {
        App_MotorCtrl_Snapshot_t snap;

        if (App_MotorCtrl_GetSnapshot(&snap) != 0U)
        {
            uint32_t bits = 0U;

            if (snap.b_flt != 0U)
            {
                bits |= (LINK_LEFT_IS_B != 0) ? LINK_FAULT_LEFT_FB : LINK_FAULT_RIGHT_FB;
                bits |= (LINK_LEFT_IS_B != 0) ? LINK_FAULT_LEFT_STALL : LINK_FAULT_RIGHT_STALL;
            }
            if (snap.c_flt != 0U)
            {
                bits |= (LINK_LEFT_IS_B != 0) ? LINK_FAULT_RIGHT_FB : LINK_FAULT_LEFT_FB;
                bits |= (LINK_LEFT_IS_B != 0) ? LINK_FAULT_RIGHT_STALL : LINK_FAULT_LEFT_STALL;
            }

            if (bits != 0U)
            {
                Link_RevokeLocked(LINK_ST_FAULT, bits);
            }
        }
    }

    /* ---- 4) 目标斜坡；只有 REMOTE 且已放行才往指令值走 ---- */
    if ((s_core.state == LINK_ST_REMOTE) && (s_core.drive_en != 0U))
    {
        l = s_core.left_cmd;
        r = s_core.right_cmd;
    }
    else
    {
        l = 0;
        r = 0;
    }

    step = (int32_t)(((uint32_t)LINK_ACCEL_MM_S2 * LINK_TASK_PERIOD_MS) / 1000U);
    if (step < 1)
    {
        step = 1;
    }

    s_core.left_ramp  = Link_RampStep(s_core.left_ramp, l, step);
    s_core.right_ramp = Link_RampStep(s_core.right_ramp, r, step);

    Link_PublishTarget();

    __set_PRIMASK(pm);
}

/* ==========================================================================
 * 任务
 * ========================================================================== */

/**
  * @brief  链路任务：搬 FIFO -> 解析 -> 分发；按 20 ms 发反馈。
  * @param[in] arg  FreeRTOS 任务参数，未使用
  * @retval 无（不返回）
  */
void Link_Task(void *arg)
{
    static uint8_t  byte;
    static uint32_t cyc;
    TickType_t      last_wake;
    uint32_t        drain;
    uint32_t        now_ms;
    Usart2_Stats_t  st;
    static uint32_t drop_last;

    (void)arg;

    last_wake = xTaskGetTickCount();
    drop_last = 0U;

    for (;;)
    {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(LINK_TASK_PERIOD_MS));

        /* ---- 1) 搬空 FIFO：每字节自带到达时刻 ---- */
        drain = 0U;
        while (drain < LINK_RX_DRAIN_MAX)
        {
            if (Usart2_ReadByte(&byte, &cyc) == 0U)
            {
                break;
            }

            Link_PushByte(byte, cyc);
            drain++;
        }

        /* ---- 2) 接收溢出：把"丢字节"明确报成 fault bit9（BM.7）---- */
        Usart2_GetStats(&st);
        if (st.rx_drop_full != drop_last)
        {
            drop_last = st.rx_drop_full;

            LINK_LOCK();
            s_core.fault_bits |= LINK_FAULT_RX_BACKLOG;
            s_fb_pending = 1U;
            LINK_UNLOCK();
        }

        /* ---- 3) 反馈：20 ms 一条，状态有变化立刻补 ---- */
        now_ms = (uint32_t)xTaskGetTickCount();
        if ((s_fb_pending != 0U) ||
            ((uint32_t)(now_ms - s_fb_ms) >= (uint32_t)LINK_FEEDBACK_PERIOD_MS))
        {
            Link_SendFeedback();
        }
    }
}

/* ==========================================================================
 * 初始化与查询
 * ========================================================================== */

/**
  * @brief  启动自检日志：把"链路到底有没有起来"写进 USART1 日志。
  *
  * @note   USART2 只跑二进制协议，不混 ASCII；诊断信息一律走 USART1。
  *         本函数在调度器启动前调用也安全：App_Log 在单线程下直接阻塞发送。
  *         字段含义：ready=USART2 外设是否已配置、crc=CRC 自测、task=链路任务、
  *         cal=标定确认（LINK_CAL_VALID）、state/fault 为启动时刻的链路状态。
  */
static void Link_LogStartup(void)
{
    App_Log_Printf("link: USART2 %u 8N1 ready=%u, crc=%s, task=%s, cal=%s, state=%u, fault=0x%08X\r\n",
                   (unsigned)LINK_UART_BAUD,
                   (unsigned)Usart2_IsReady(),
                   (s_selftest != 0U) ? "ok" : "FAIL",
                   (s_task != NULL) ? "ok" : "FAIL",
                   (LINK_CAL_VALID != 0) ? "ok" : "uncal",
                   (unsigned)s_core.state,
                   (unsigned)s_core.fault_bits);
}

/**
  * @brief  初始化链路：CRC 自测、USART2、状态机、任务。
  */
void Link_Init(void)
{
    BaseType_t ret;

    if (s_ready != 0U)
    {
        return;
    }

    /* 1) 时基：CYCCNT 必须在任何中断打时间戳之前就绪（幂等） */
    Dwt_Init();
    s_cyc_per_ms = SystemCoreClock / 1000U;
    if (s_cyc_per_ms == 0U)
    {
        s_cyc_per_ms = 168000U;     /* 兜底：本板 168 MHz */
    }

    /* 2) CRC 自测（硬约束 2）：不通过就不允许 ARM */
    s_selftest = Link_CrcSelfTest();

    /* 3) 令牌种子：CYCCNT + tick，够用即可（不是安全密钥） */
    s_rng_state = (uint32_t)DWT->CYCCNT ^ ((uint32_t)xTaskGetTickCount() << 7);
    if (s_rng_state == 0U)
    {
        s_rng_state = 0x9E3779B9U;
    }

    /* 4) 状态机初值：DISABLED，无持有者，给一个可用令牌 */
    memset(&s_core, 0, sizeof(s_core));
    memset(&g_app_link_stats, 0, sizeof(g_app_link_stats));
    s_core.state   = LINK_ST_DISABLED;
    s_core.owner   = LINK_OWNER_NONE;
    s_core.session = Link_NewSession(0U);

    if ((LINK_CAL_VALID == 0) || (s_selftest == 0U))
    {
        s_core.fault_bits |= LINK_FAULT_NOT_READY;
    }

    s_rx_len     = 0U;
    s_enc_inited = 0U;
    s_zero_run   = 0U;
    s_zero_speed = 0U;
    s_fb_seq     = 0U;
    s_fb_pending = 1U;
    s_fb_ms      = (uint32_t)xTaskGetTickCount();

    /* 5) 串口（Dwt_Init 之后才能进接收中断） */
    Usart2_Init(LINK_UART_BAUD);

    /* 6) 任务：优先级 5，高于 MTR(4)；只做解析/组帧，不做运动控制 */
    ret = xTaskCreate(Link_Task, LINK_TASK_NAME, LINK_TASK_STACK_WORDS, NULL,
                      LINK_TASK_PRIORITY, &s_task);
    if (ret != pdPASS)
    {
        s_core.fault_bits |= LINK_FAULT_NOT_READY;
        s_task = NULL;
        Link_LogStartup();
        return;
    }

    s_ready = 1U;

    /* 7) 自检日志：烧完看 USART1 一眼就知道链路有没有起来 */
    Link_LogStartup();
}

/**
  * @brief  取当前链路状态。
  * @retval LINK_ST_*
  */
uint8_t Link_GetState(void)
{
    uint8_t v;

    LINK_LOCK();
    v = s_core.state;
    LINK_UNLOCK();

    return v;
}

/**
  * @brief  取当前故障位。
  * @retval LINK_FAULT_* 组合
  */
uint32_t Link_GetFaultBits(void)
{
    uint32_t v;

    LINK_LOCK();
    v = s_core.fault_bits;
    LINK_UNLOCK();

    return v;
}

/**
  * @brief  取当前会话令牌。
  * @retval 令牌
  */
uint64_t Link_GetSession(void)
{
    uint64_t v;

    LINK_LOCK();
    v = s_core.session;
    LINK_UNLOCK();

    return v;
}

/**
  * @brief  取 CRC 自测结果。
  * @retval 1 = 通过；0 = 不通过
  */
uint8_t Link_SelfTestOk(void)
{
    return s_selftest;
}

/************************ (C) COPYRIGHT *****END OF FILE****/

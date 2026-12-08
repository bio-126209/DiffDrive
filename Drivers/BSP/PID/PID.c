/**
  ******************************************************************************
  * @file    PID.c
  * @brief   位置式 PID 公共算法实现（纯软件：无硬件、无 OS、无全局实例）
  * @author  DSH
  * @date    2026-12-08
  *
  * 与 PID.h 的分工：头文件写清契约（公式、单位、参数校验、失败语义、并发），
  * 本文件只负责按契约算，不引入任何"默认整定值"，也不关心谁调用、多久调用一次。
  *
  * 计算顺序（每拍）
  *   1. 入参与实例可用性检查 → 失败直接返回，不改状态、*out 置 0
  *   2. e = target - measured；P = Kp·e；D = -Kd·(measured - prev)/dt（首拍 0）
  *   3. 积分增量 i_step = Ki·e·dt，试探值 i_try = clamp(I + i_step, i_min, i_max)
  *   4. u_raw = P + i_try + D，输出限幅得 u
  *   5. 抗饱和：若 u_raw 已越上限且 i_step > 0（或越下限且 i_step < 0），
  *      撤销本次积分增量后用原积分重算输出；误差反号时增量照常生效，
  *      所以反向误差可以把饱和期间攒下的积分卸掉
  *   6. 提交状态（积分、历史测量、首拍标志、最近输出）并写出 u
  *
  * 数值处理
  *   - 全程单精度，中间量不做定点化：STM32F407 有 FPU，但本文件不假设调用者
  *     处于浮点上下文以外的情形，只做纯函数式算术，不读写任何系统寄存器。
  *   - NaN/Inf 由本地判定（v == v 且 |v| <= FLT_MAX），不依赖 math.h 的
  *     isfinite，避免把库依赖带进纯算法模块。
  *   - 溢出（中间量变 Inf）视为失败并回滚，不把 Inf/NaN 交给上层。
  ******************************************************************************
  */

#include "PID.h"

#include <stddef.h>

/* ---------------------------------------------------------------------------
 * 本地常量与私有工具（不进头文件，调用方看不到）
 * ------------------------------------------------------------------------- */
#define PID_FLOAT_MAX      (3.402823466e+38F)   /* FLT_MAX，用于有限性判定 */

/* 有限性判定：NaN 自比较为假，Inf 越界 */
/**
  * @brief  判断浮点数是否为有限值（排除 NaN 与无穷大）。
  *  
  * @param[in] v  待判断的浮点数
  *   
  * @retval 1 = 有限值；0 = NaN 或无穷大
  */
static uint8_t PID_IsFinite(float v)
{
    if (v != v)
    {
        return 0U;                              /* NaN */
    }
    if ((v > PID_FLOAT_MAX) || (v < -PID_FLOAT_MAX))
    {
        return 0U;                              /* Inf */
    }
    return 1U;
}

/* 限幅：lo <= hi 由调用方保证（参数校验与常量保证） */
/**
  * @brief  把数值限幅到 [lo, hi] 区间。
  *  
  * @param[in] v  输入值
  * @param[in] lo  下限
  * @param[in] hi  上限
  *   
  * @retval 限幅后的值
  */
static float PID_Clamp(float v, float lo, float hi)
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

/* 参数合法性：可复用于初始化与外部自检 */
/**
  * @brief  检查参数结构是否可用（非空、各系数有限、周期合法）。
  *  
  * @param[in] p  待检查的参数结构
  *   
  * @retval 1 = 参数可用；0 = 参数非法
  */
static uint8_t PID_ParamsValid(const PID_Params_t *p)
{
    if (p == NULL)
    {
        return 0U;
    }
    if ((PID_IsFinite(p->kp) == 0U) || (PID_IsFinite(p->ki) == 0U) ||
        (PID_IsFinite(p->kd) == 0U))
    {
        return 0U;
    }
    if ((PID_IsFinite(p->out_min) == 0U) || (PID_IsFinite(p->out_max) == 0U) ||
        (PID_IsFinite(p->i_min) == 0U) || (PID_IsFinite(p->i_max) == 0U))
    {
        return 0U;
    }
    if (p->out_min >= p->out_max)
    {
        return 0U;                              /* 输出区间必须非空 */
    }
    if (p->i_min > p->i_max)
    {
        return 0U;                              /* 积分区间必须非空 */
    }
    if ((p->out_min > 0.0f) || (p->out_max < 0.0f))
    {
        return 0U;                              /* 有效输出范围必须包含 0 */
    }
    return 1U;
}

/* ---------------------------------------------------------------------------
 * 初始化 / 重配
 * ------------------------------------------------------------------------- */
/**
  * @brief  保存参数并复位控制器内部状态。
  *  
  * @param[in,out] pid  控制器对象
  * @param[in] param  参数结构，内部按值保存
  *   
  * @retval 1 = 初始化成功；0 = 参数为空或非法
  */
uint8_t PID_Init(PID_t *pid, const PID_Params_t *param)
{
    if (pid == NULL)
    {
        return 0U;
    }

    /* 先置不可用：任何失败都让实例停在"未就绪"，不会被误当作已配置实例 */
    pid->ready = 0U;

    if (PID_ParamsValid(param) == 0U)
    {
        return 0U;
    }

    /* 整体覆盖参数 + 清空状态，等价于"重配 + Reset" */
    pid->param   = *param;
    pid->ready   = 1U;
    PID_Reset(pid);
    return 1U;
}

/* ---------------------------------------------------------------------------
 * 复位运行状态（不动参数、不动可用标志）
 * ------------------------------------------------------------------------- */
/**
  * @brief  清零积分、上次误差与输出，保留参数。
  *  
  * @param[in,out] pid  控制器对象
  *   
  */
void PID_Reset(PID_t *pid)
{
    if (pid == NULL)
    {
        return;
    }

    pid->integral      = 0.0f;                   /* 积分项清零 */
    pid->prev_measured = 0.0f;                   /* 历史测量清零 */
    pid->out           = 0.0f;                   /* 最近输出清零 */
    pid->has_prev      = 0U;                     /* 下一拍 D 项为 0 */
}

/* ---------------------------------------------------------------------------
 * 计算一拍
 * ------------------------------------------------------------------------- */
/**
  * @brief  执行一次位置式 PID 运算，输出限幅结果。
  *  
  * @param[in,out] pid  控制器对象
  * @param[in] target  目标值
  * @param[in] measured  测量值
  * @param[in] dt_s  本次与上次计算的间隔，单位秒
  * @param[out] out  输出参数，回填本次控制量
  *   
  * @retval PID_OK 表示输出有效；其它值表示未初始化、参数非法或输入异常
  */
PID_Status_t PID_Calculate(PID_t *pid, float target, float measured,
                           float dt_s, float *out)
{
    float e;        /* 当前误差 target - measured */
    float p_term;   /* 比例项 */
    float d_term;   /* 微分项（首拍为 0） */
    float i_step;   /* 本次积分增量 */
    float i_try;    /* 试探积分值（已限幅） */
    float u_raw;    /* 未限幅输出 */
    float u;        /* 限幅输出 */

    if ((pid == NULL) || (out == NULL))
    {
        return PID_ST_ERR_PARAM;
    }

    *out = 0.0f;                                /* 失败也保证不向外传播脏值 */

    if (pid->ready == 0U)
    {
        return PID_ST_NOT_READY;
    }

    if ((PID_IsFinite(target) == 0U) || (PID_IsFinite(measured) == 0U))
    {
        return PID_ST_ERR_INPUT;
    }

    if ((PID_IsFinite(dt_s) == 0U) || (dt_s <= 0.0f))
    {
        return PID_ST_ERR_DT;
    }

    /* 1) 误差与比例项 */
    e = target - measured;
    if (PID_IsFinite(e) == 0U)
    {
        return PID_ST_ERR_OVERFLOW;
    }
    p_term = pid->param.kp * e;

    /* 2) 微分项：作用于测量值（避免目标阶跃时冲击），首拍置 0 */
    if (pid->has_prev != 0U)
    {
        d_term = -(pid->param.kd * (measured - pid->prev_measured)) / dt_s;
    }
    else
    {
        d_term = 0.0f;
    }

    /* 3) 积分项试探 */
    i_step = pid->param.ki * e * dt_s;
    i_try  = pid->integral + i_step;

    if ((PID_IsFinite(i_step) == 0U) || (PID_IsFinite(i_try) == 0U))
    {
        return PID_ST_ERR_OVERFLOW;
    }

    i_try = PID_Clamp(i_try, pid->param.i_min, pid->param.i_max);

    /* 4) 未限幅输出 */
    u_raw = p_term + i_try + d_term;
    if (PID_IsFinite(u_raw) == 0U)
    {
        return PID_ST_ERR_OVERFLOW;
    }

    /* 5) 抗饱和：饱和且增量继续推向饱和方向时，撤销本次积分增量 */
    if (((u_raw > pid->param.out_max) && (i_step > 0.0f)) ||
        ((u_raw < pid->param.out_min) && (i_step < 0.0f)))
    {
        i_try = pid->integral;                  /* 保持上一次的积分值 */
        u_raw = p_term + i_try + d_term;
        if (PID_IsFinite(u_raw) == 0U)
        {
            return PID_ST_ERR_OVERFLOW;
        }
    }

    u = PID_Clamp(u_raw, pid->param.out_min, pid->param.out_max);

    /* 6) 提交状态 */
    pid->integral      = i_try;
    pid->prev_measured = measured;
    pid->has_prev      = 1U;
    pid->out           = u;
    *out               = u;
    return PID_ST_OK;
}

/* ---------------------------------------------------------------------------
 * 可选自检：仅在 PID_SELFTEST_ENABLE 非 0 时编入
 *   只用函数内局部实例，不建全局实例、不驱动硬件、不打印；
 *   返回 0 = 通过，非 0 = 失败项位掩码（位定义见 PID.h）。
 *   用途是手工核对算法行为，不参与任何产品路径。
 * ------------------------------------------------------------------------- */
#if (PID_SELFTEST_ENABLE != 0)

#define PID_ST_P_BASE       0x00000001UL     /* 1   P */
#define PID_ST_I_BASE       0x00000002UL     /* 2   I */
#define PID_ST_D_BASE       0x00000004UL     /* 4   D */
#define PID_ST_OUT_CLAMP    0x00000008UL     /* 8   输出限幅 */
#define PID_ST_I_CLAMP      0x00000010UL     /* 16  积分限幅 */
#define PID_ST_SAT_RECOVER  0x00000020UL     /* 32  饱和恢复 */
#define PID_ST_RESET_FIRST  0x00000040UL     /* 64  Reset 首拍 D=0 */
#define PID_ST_BAD_DT       0x00000080UL     /* 128 非法 dt */
#define PID_ST_INDEPENDENT  0x00000100UL     /* 256 实例独立 */
#define PID_ST_BAD_PARAM    0x00000200UL     /* 512 参数校验 */

#define PID_ST_NEAR(a, b)   ((((a) - (b)) < 1.0e-3f) && (((b) - (a)) < 1.0e-3f))

/**
  * @brief  离线自检：用固定参数跑阶跃、限幅、饱和恢复、Reset 首拍与非法 dt 等用例。
  *  
  *   
  * @retval 失败位掩码（0 = 全部通过），各位定义见 PID_ST_xxx
  */
uint32_t PID_SelfTest(void)
{
    uint32_t      fail = 0U;
    PID_t         pid;
    PID_t         other;
    PID_Params_t  prm;
    float         u;
    float         first;

    /* --- 基础参数：Kp=1, Ki=0.5, Kd=0，输出 ±100，积分 ±50 --- */
    prm.kp      = 1.0f;
    prm.ki      = 0.5f;
    prm.kd      = 0.0f;
    prm.out_min = -100.0f;
    prm.out_max = 100.0f;
    prm.i_min   = -50.0f;
    prm.i_max   = 50.0f;

    if (PID_Init(&pid, &prm) != 1U)
    {
        return PID_ST_BAD_PARAM;                /* 基础参数被拒，后续用例无意义 */
    }

    /* P：Kp=2, Ki=Kd=0，误差 10 → 20 */
    prm.kp = 2.0f;
    prm.ki = 0.0f;
    prm.kd = 0.0f;
    (void)PID_Init(&pid, &prm);
    if ((PID_Calculate(&pid, 10.0f, 0.0f, 0.01f, &u) != PID_ST_OK) ||
        (PID_ST_NEAR(u, 20.0f) == 0))
    {
        fail |= PID_ST_P_BASE;
    }

    /* I：Ki=1, 误差 10, dt=1 → 积分 10，输出 10 */
    prm.kp = 0.0f;
    prm.ki = 1.0f;
    prm.kd = 0.0f;
    (void)PID_Init(&pid, &prm);
    if ((PID_Calculate(&pid, 10.0f, 0.0f, 1.0f, &u) != PID_ST_OK) ||
        (PID_ST_NEAR(u, 10.0f) == 0))
    {
        fail |= PID_ST_I_BASE;
    }

    /* D：Kd=1，第二拍测量 0→5，dt=1 → -5 */
    prm.kp = 0.0f;
    prm.ki = 0.0f;
    prm.kd = 1.0f;
    (void)PID_Init(&pid, &prm);
    (void)PID_Calculate(&pid, 0.0f, 0.0f, 1.0f, &first);
    if ((PID_Calculate(&pid, 0.0f, 5.0f, 1.0f, &u) != PID_ST_OK) ||
        (PID_ST_NEAR(u, -5.0f) == 0))
    {
        fail |= PID_ST_D_BASE;
    }

    /* 输出限幅：Kp=10，误差 100 → 1000 被限到 100 */
    prm.kp = 10.0f;
    prm.ki = 0.0f;
    prm.kd = 0.0f;
    (void)PID_Init(&pid, &prm);
    if ((PID_Calculate(&pid, 100.0f, 0.0f, 0.01f, &u) != PID_ST_OK) ||
        (PID_ST_NEAR(u, 100.0f) == 0))
    {
        fail |= PID_ST_OUT_CLAMP;
    }

    /* 积分限幅：Ki=100, 误差 10, dt=1 → 增量 1000 被限到 i_max=50，输出 50 */
    prm.kp = 0.0f;
    prm.ki = 100.0f;
    prm.kd = 0.0f;
    (void)PID_Init(&pid, &prm);
    if ((PID_Calculate(&pid, 10.0f, 0.0f, 1.0f, &u) != PID_ST_OK) ||
        (PID_ST_NEAR(u, 50.0f) == 0))
    {
        fail |= PID_ST_I_CLAMP;
    }

    /* 饱和恢复：Ki=1、积分限 ±1000、输出 ±100
     *   第 1 拍误差 100 → 积分 100，输出 100（正好在上限，不算越限）
     *   第 2 拍误差 200 → 增量被撤销，积分仍 100
     *   第 3 拍误差 -50 → 积分 50，输出 50（反号误差能卸掉积分） */
    prm.kp      = 0.0f;
    prm.ki      = 1.0f;
    prm.kd      = 0.0f;
    prm.out_min = -100.0f;
    prm.out_max = 100.0f;
    prm.i_min   = -1000.0f;
    prm.i_max   = 1000.0f;
    (void)PID_Init(&pid, &prm);
    (void)PID_Calculate(&pid, 100.0f, 0.0f, 1.0f, &u);
    (void)PID_Calculate(&pid, 200.0f, 0.0f, 1.0f, &u);
    if (PID_ST_NEAR(pid.integral, 100.0f) == 0)
    {
        fail |= PID_ST_SAT_RECOVER;
    }
    if (PID_Calculate(&pid, -50.0f, 0.0f, 1.0f, &u) != PID_ST_OK)
    {
        fail |= PID_ST_SAT_RECOVER;
    }
    else if ((PID_ST_NEAR(u, 50.0f) == 0) || (PID_ST_NEAR(pid.integral, 50.0f) == 0))
    {
        fail |= PID_ST_SAT_RECOVER;
    }

    /* Reset 首拍：复位后 D 项为 0，只有 P */
    prm.kp = 1.0f;
    prm.ki = 0.0f;
    prm.kd = 1.0f;
    prm.out_min = -100.0f;
    prm.out_max = 100.0f;
    prm.i_min   = -50.0f;
    prm.i_max   = 50.0f;
    (void)PID_Init(&pid, &prm);
    (void)PID_Calculate(&pid, 0.0f, 10.0f, 1.0f, &u);   /* 建立历史测量 10 */
    PID_Reset(&pid);
    if (PID_Calculate(&pid, 10.0f, 0.0f, 1.0f, &u) != PID_ST_OK)
    {
        fail |= PID_ST_RESET_FIRST;
    }
    else if (PID_ST_NEAR(u, 10.0f) == 0)        /* 只有 P=10，没有 D 冲击 */
    {
        fail |= PID_ST_RESET_FIRST;
    }

    /* 非法 dt：dt=0 返回 PID_ST_ERR_DT，*out 置 0，状态不推进 */
    (void)PID_Init(&pid, &prm);
    u = 123.0f;
    if (PID_Calculate(&pid, 10.0f, 0.0f, 0.0f, &u) != PID_ST_ERR_DT)
    {
        fail |= PID_ST_BAD_DT;
    }
    else if ((u > 0.0f) || (u < 0.0f) || (pid.has_prev != 0U))
    {
        fail |= PID_ST_BAD_DT;
    }
    if (PID_Calculate(&pid, 10.0f, 0.0f, -0.01f, &u) != PID_ST_ERR_DT)
    {
        fail |= PID_ST_BAD_DT;
    }

    /* 实例独立：同一套参数跑两个实例，一个计算过、一个没计算过，结果不同 */
    prm.kp = 1.0f;
    prm.ki = 1.0f;
    prm.kd = 0.0f;
    (void)PID_Init(&pid, &prm);
    (void)PID_Init(&other, &prm);
    (void)PID_Calculate(&pid, 10.0f, 0.0f, 1.0f, &u);
    if ((PID_Calculate(&other, 10.0f, 0.0f, 1.0f, &u) != PID_ST_OK) ||
        (PID_ST_NEAR(u, 20.0f) == 0))           /* P=10 + I=10 */
    {
        fail |= PID_ST_INDEPENDENT;
    }

    /* 参数校验：空指针、区间反向、区间不含 0 都必须被拒 */
    if (PID_Init(NULL, &prm) != 0U)
    {
        fail |= PID_ST_BAD_PARAM;
    }
    if (PID_Init(&pid, NULL) != 0U)
    {
        fail |= PID_ST_BAD_PARAM;
    }
    prm.out_min = 10.0f;
    prm.out_max = 20.0f;                        /* 不含 0 */
    if (PID_Init(&pid, &prm) != 0U)
    {
        fail |= PID_ST_BAD_PARAM;
    }
    prm.out_min = 20.0f;
    prm.out_max = 10.0f;                        /* 反向 */
    if (PID_Init(&pid, &prm) != 0U)
    {
        fail |= PID_ST_BAD_PARAM;
    }
    prm.out_min = -100.0f;
    prm.out_max = 100.0f;
    prm.i_min   = 50.0f;
    prm.i_max   = -50.0f;                       /* 反向 */
    if (PID_Init(&pid, &prm) != 0U)
    {
        fail |= PID_ST_BAD_PARAM;
    }

    return fail;
}

#endif /* PID_SELFTEST_ENABLE */

/************************ (C) COPYRIGHT *****END OF FILE****/

/**
  ******************************************************************************
  * @file    MotorC.c
  * @brief   D24A Motor-C 单路开环电机对象（TIM10_CH1 10 kHz PWM + CIN1/CIN2 + STBY）
  *
  * 硬件依据：Agent/PROJECT.md D.5.5 与决策 D-033（Motor-C 控制线直连试测）。
  *     PF6  / P8.16 -> PWMC / J6.4   TIM10_CH1，AF3，10 kHz 硬件 PWM
  *     PC10 / P9.23 -> CIN1 / J6.8   方向 1
  *     PC11 / P9.22 -> CIN2 / J6.6   方向 2
  *     PD7  / P9.13 -> STBY / J4.2   驱动使能，低 = 待机
  *   端口/脚号/GPIO 时钟/复用编号在 SYSTEM/BoardPins.c，本文件不再出现 GPIOF/GPIOC/GPIOD。
  *
  * 对象化（T011/V1）：具体类型 MotorC_t 以 Motor_t 为首成员，
  * static const MotorC_Ops 提供 init/set_duty；唯一实例 g_motor_c；
  * 旧接口 MotorC_Init / MotorC_SetDuty 保留为薄包装。
  *
  * 时基：SYSCLK=168 MHz，APB2 预分频 /2，APB2 定时器时钟 = 168 MHz。
  *     PSC = 167 -> 1 MHz；ARR = 99 -> 计数 100 个时钟 = 10 kHz。
  *     PWM1 + 高有效：CCR1=0 -> 0%，CCR1=100(>ARR) -> 持续高 = 100%，
  *     因此 CCR1 直接等于占空比百分数，0 与 100 都是硬件边界值。
  *
  * 安全顺序：
  *     停止(T005-R01)：拉低 STBY -> 写 CCR1=0 -> 手动 Update 提交 -> 清两路方向 -> 返回，
  *     STBY 维持低电平（待机高阻，允许惯性滑行）。
  *     启动/换向(T005-R01)：STBY 保持低时设方向 -> 写新 CCR1 -> 手动 Update 提交 -> 最后拉高 STBY，
  *     方向与占空比在使能前都已进入活动寄存器，不会输出旧占空比的脉冲。
  *     CCR1 与 ARR 都开了预装载，每次改 CCR1 都要配一次 Update 事件才真正生效；
  ******************************************************************************
  */

#include "MotorC.h"
#include "Motor.h"
#include "BoardPins.h"

#define MOTORC_TIM              TIM10
#define MOTORC_TIM_CLK          RCC_APB2Periph_TIM10
#define MOTORC_PSC              (168U - 1U)     /* 168 MHz / 168 = 1 MHz */
#define MOTORC_ARR              (100U - 1U)     /* 1 MHz / 100 = 10 kHz */

#define MOTORC_DUTY_MAX         100             /* CCR1 上限，同时也是 100% 的边界值 */

/* ---------------------------------------------------------------------------
 * 具体类型与唯一实例
 * ------------------------------------------------------------------------- */

typedef struct
{
    Motor_t base;               /* 基类必须是首成员 */
    int16_t last_duty;          /* 最近一次生效的占空比（%)，供诊断 */
} MotorC_t;

static void MotorC_GpioInit(Motor_t *self);
static void MotorC_GpioSetDuty(Motor_t *self, int16_t duty_percent);

static const Motor_Ops_t MotorC_Ops =
{
    MotorC_GpioInit,
    MotorC_GpioSetDuty
};

static MotorC_t s_motor_c =
{
    { &MotorC_Ops },
    0
};

Motor_t *const g_motor_c = &s_motor_c.base; /**< 电机 C（左轮）对外句柄，供统一接口按 Motor_t* 调用 */

/**
 * @brief 按方向写 CIN1/CIN2 两路电平。
 *
 * @param[in] forward 方向，0 反转（CIN2 高）；非 0 正转（CIN1 高）
 * @note 正转/反转的实际转向由接线决定，首次上板需实测确认；
 *       调用前应已将 STBY 拉低，避免换向瞬间输出脉冲。
 */
static void MotorC_ApplyDirection(uint8_t forward)
{
    if (forward != 0U)
    {
        Gpio_WriteLevel(&BoardPin_MotorCin1, 1U);
        Gpio_WriteLevel(&BoardPin_MotorCin2, 0U);
    }
    else
    {
        Gpio_WriteLevel(&BoardPin_MotorCin1, 0U);
        Gpio_WriteLevel(&BoardPin_MotorCin2, 1U);
    }
}

/**
 * @brief 把 CIN1/CIN2 两路方向都拉低，进入停止态。
 *
 * @note 只清方向，不动 STBY 与 CCR1；完整停止流程由 MotorC_GpioSetDuty 编排。
 */
static void MotorC_ClearDirection(void)
{
    Gpio_WriteLevel(&BoardPin_MotorCin1, 0U);
    Gpio_WriteLevel(&BoardPin_MotorCin2, 0U);
}

/**
 * @brief 使能或置为待机。
 *
 * @param[in] enable 0 待机（STBY 低，输出高阻，电机惯性滑行）；非 0 使能
 * @note 由低变高使能之前，方向与 CCR1 必须已提交，否则首个周期输出旧波形。
 */
static void MotorC_SetStandby(uint8_t enable)
{
    Gpio_WriteLevel(&BoardPin_MotorStby, (enable != 0U) ? 1U : 0U);
}

/* ---------------------------------------------------------------------------
 * 操作表实现
 * ------------------------------------------------------------------------- */

/**
 * @brief 初始化 Motor-C 的 GPIO 与 TIM10_CH1 PWM。
 *
 * @param[in,out] self 电机对象指针，可为 NULL
 * @note 顺序为 STBY 先拉低 → 方向清零 → PF6 复用 → 时基 10 kHz → CCR1=0
 *       → 预装载并手动产生 Update → 启动计数；返回时电机仍待机不转。
 *       时基取自 APB2 定时器时钟 168 MHz，PSC=167、ARR=99。
 */
static void MotorC_GpioInit(Motor_t *self)
{
    TIM_TimeBaseInitTypeDef tb;
    TIM_OCInitTypeDef oc;

    RCC_APB2PeriphClockCmd(MOTORC_TIM_CLK, ENABLE);

    /* 1) 先让 STBY 输出低（待机），避免配置过程中驱动被使能 */
    (void)Gpio_InitOutput(&BoardPin_MotorStby, 0U);

    /* 2) 两路方向先清零再配成输出 */
    (void)Gpio_InitOutput(&BoardPin_MotorCin1, 0U);
    (void)Gpio_InitOutput(&BoardPin_MotorCin2, 0U);

    /* 3) PF6 复用为 TIM10_CH1（复用编号取自 BoardPins） */
    (void)Gpio_InitAlternate(&BoardPin_MotorPwm);

    /* 4) TIM10 时基：10 kHz，占空比由 CCR1 直接给百分数 */
    TIM_TimeBaseStructInit(&tb);
    tb.TIM_Prescaler         = MOTORC_PSC;
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_Period            = MOTORC_ARR;
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(MOTORC_TIM, &tb);

    /* 5) CH1：PWM1、高有效、初始 0% */
    TIM_OCStructInit(&oc);
    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse       = 0;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OC1Init(MOTORC_TIM, &oc);

    /* 6) 预装载 + 手动 Update：把 CCR1=0 与 ARR 真正提交，避免首个周期用旧值 */
    TIM_OC1PreloadConfig(MOTORC_TIM, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(MOTORC_TIM, ENABLE);
    TIM_GenerateEvent(MOTORC_TIM, TIM_EventSource_Update);

    /* 7) 计数器运行，但 STBY 仍为低、CCR1=0：引脚输出恒低，电机不转 */
    TIM_Cmd(MOTORC_TIM, ENABLE);

    if (self != 0)
    {
        ((MotorC_t *)self)->last_duty = 0;
    }
}

/**
 * @brief 设置占空比，符号表示方向，0 表示停止。
 *
 * @param[in,out] self         电机对象指针，可为 NULL
 * @param[in]     duty_percent 占空比，-100~100（%），负值反转，0 停止
 * @note 先夹限再取绝对值，避免 INT16_MIN 取反溢出；改 CCR1 后必须手动产生
 *       Update 事件才生效，停止时 STBY 维持低电平（待机高阻，惯性滑行）。
 */
static void MotorC_GpioSetDuty(Motor_t *self, int16_t duty_percent)
{
    int16_t duty = duty_percent;

    /* 先夹限再取绝对值：避免 INT16_MIN 取反溢出 */
    if (duty > (int16_t)MOTORC_DUTY_MAX)
    {
        duty = (int16_t)MOTORC_DUTY_MAX;
    }
    else if (duty < (int16_t)(-MOTORC_DUTY_MAX))
    {
        duty = (int16_t)(-MOTORC_DUTY_MAX);
    }

    if (self != 0)
    {
        ((MotorC_t *)self)->last_duty = duty;
    }

    if (duty == 0)
    {
        /* 停止（T005-R01）：先关使能 -> 写 CCR1=0 -> 手动 Update 让它真正生效
         * -> 清方向 -> 返回，STBY 维持低电平（待机高阻，惯性滑行）。
         * 少了 Update 这一步，CCR1=0 只进了预装载寄存器，活动寄存器仍保留旧占空比，
         * 下一次使能的首个周期就会输出旧宽度脉冲。 */
        MotorC_SetStandby(0U);
        TIM_SetCompare1(MOTORC_TIM, 0U);
        TIM_GenerateEvent(MOTORC_TIM, TIM_EventSource_Update);
        MotorC_ClearDirection();
        return;
    }

    /* 非零（T005-R01）：STBY 低时设方向 -> 写新 CCR1 -> 手动 Update 立即生效
     * -> 最后拉高 STBY。方向改变后不会沿用上一次的活动 CCR 值。 */
    MotorC_SetStandby(0U);

    MotorC_ApplyDirection((uint8_t)(duty > 0));

    TIM_SetCompare1(MOTORC_TIM,
                    (uint16_t)((duty > 0) ? duty : (int16_t)(-duty)));
    TIM_GenerateEvent(MOTORC_TIM, TIM_EventSource_Update);

    MotorC_SetStandby(1U);
}

/* ---------------------------------------------------------------------------
 * 兼容旧调用点（薄包装）
 * ------------------------------------------------------------------------- */

/**
 * @brief 初始化 Motor-C（旧接口，转调对象方法）。
 *
 * @note 等价于 Motor_Init(g_motor_c)；上电初始化阶段调用一次，返回时电机不转。
 */
void MotorC_Init(void)
{
    Motor_Init(g_motor_c);
}

/**
 * @brief 设置 Motor-C 占空比（旧接口，转调对象方法）。
 *
 * @param[in] duty_percent 占空比，-100~100（%），负值反转，0 停止
 * @note 等价于 Motor_SetDuty(g_motor_c, duty_percent)；可在任务上下文调用。
 */
void MotorC_SetDuty(int16_t duty_percent)
{
    Motor_SetDuty(g_motor_c, duty_percent);
}

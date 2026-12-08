/**
  ******************************************************************************
  * @file    DHT11.c
  * @brief   DHT11 单总线温湿度驱动（PG9，TIM6 硬件定时 + EXTI9 边沿捕获）
  * @author  DSH
  * @date    2026-12-08
  *
  * 事务流程（全程不关中断、不挂起调度）：
  *   1) 任务上下文：DQ 拉低，同时启动 TIM6 一次性计时（20 ms）；
  *   2) TIM6 中断：记录起始低电平实测时长 → 释放 DQ → 转入接收态并挂
  *      12 ms 应答看门狗（等模块把 DQ 拉低）；
  *   3) EXTI9 中断（双边沿）：每次跳变只记 DWT 时间戳，并按 600 µs 静默
  *      看门狗判断这一帧结束（帧内不会出现这么长的间隔）；
  *   4) 任务上下文：按状态轮询（通过 SetWaitFn 让出 CPU），结束后解析
  *      5 字节、校验、换算成 ×10 定点值。
  *
  * 为什么这样做（对应审查 T026-R01/R02/R03）：
  *   - 20 ms 起始脉冲不再依赖任何软件延时，tick 抖动、任务抢占都影响不到
  *     物理脉宽，因此也不会再出现“起始低电平被拉长到 30 ms 以上、模块
  *     不应答”的现象；
  *   - 40 bit 接收期间中断照常响应，UART5（9600 8N1，约 1.04 ms/字节）
  *     不会因为关中断 3~5 ms 而硬件溢出；
  *   - 没有任何 `vTaskSuspendAll()`，电机控制任务的 10 ms 节拍不受影响。
  *
  * 口径说明（2026-12-06 复审后统一）：
  *   - 起始脉宽由 TIM6 的中断终点决定，任务抢占改变不了它；但“释放总线”这个动作
  *     本身发生在中断里，所以 W（start_low_us）测的是“拉低 -> ISR 里真正放开 DQ”，
  *     含中断响应与写口延迟，不是定时器比较输出直驱 GPIO 的物理脉宽；
  *   - 60 ms 是本次事务的判定截止，不是函数返回时间的硬保证；判超期只看
  *     “采集完成时刻”（s_done_ts）与触发时刻之差，任务晚来取已完成的结果仍照常解析。
  *
  * 依赖：
  *   - TIM6 与 EXTI9_5 在本工程中无其他使用者（已核对全工程无冲突）；
  *   - DWT 只用于打时间戳（1/168 MHz 分辨率），由调用方先 `Dwt_Init()`。
  ******************************************************************************
  */

/* 包含 ---------------------------------------------------------------------*/
#include <stddef.h>

#include "DHT11.h"

#include "stm32f4xx.h"

#include "Dwt.h"

/* 私有宏 -------------------------------------------------------------------*/

/* 引脚：PG9，与 Lcd/Led/其它外设无复用冲突（见 readme 十四、引脚占用表） */
#define DHT11_PORT                  GPIOG
#define DHT11_PIN                   GPIO_Pin_9
#define DHT11_GPIO_CLK              RCC_AHB1Periph_GPIOG

/* 外部中断 */
#define DHT11_EXTI_PORT_SRC         EXTI_PortSourceGPIOG
#define DHT11_EXTI_PIN_SRC          EXTI_PinSource9
#define DHT11_EXTI_LINE             EXTI_Line9
#define DHT11_EXTI_IRQn             EXTI9_5_IRQn

/* 时序门限（单位：ms / us） */
#define DHT11_START_LOW_MS          20U      /* 起始低电平，协议要求 >= 18 ms */
#define DHT11_ACK_WAIT_US           12000U   /* 释放后等应答下降沿的上限 */
#define DHT11_EDGE_GAP_US           600U     /* 帧内静默超过该值即认为本帧结束 */
#define DHT11_BIT_ONE_MIN_US        50U      /* 位高电平 > 50 us 判 1，否则判 0 */
#define DHT11_ACK_MIN_US            30U      /* 应答低电平合法下限 */
#define DHT11_ACK_MAX_US            200U     /* 应答低电平合法上限 */
#define DHT11_TOTAL_TIMEOUT_US      60000U   /* 一次事务的总上限（含起始段） */
#define DHT11_FRAME_BYTES           5U
#define DHT11_BITS_PER_BYTE         8U
#define DHT11_BIT_TOTAL             40U
#define DHT11_EDGE_MAX              48U      /* 40 bit 最多 41 个下降沿 + 余量 */
#define DHT11_FALL_MIN              41U      /* 末位为 1 时只有 41 个下降沿 */
#define DHT11_FALL_DONE             42U      /* 末位为 0 时第 42 个下降沿即收尾 */

/* 中断优先级：与电机/串口同级以下，不抢占 DWT 时基 */
#define DHT11_IRQ_PREEMPT_PRIO      3U
#define DHT11_IRQ_SUB_PRIO          0U

/* 私有类型 -----------------------------------------------------------------*/

typedef enum
{
    D11_ST_IDLE = 0,            /* 空闲，可以发起新事务 */
    D11_ST_TRIGGER,             /* 起始低电平进行中，等 TIM6 到点释放 */
    D11_ST_CAPTURE,             /* 等应答 / 收 40 bit */
    D11_ST_DONE,                /* 边沿收齐（或静默收尾），等待解析 */
    D11_ST_TIMEOUT              /* 超时放弃 */
} D11_State_t;

/* 私有变量 -----------------------------------------------------------------*/

static DHT11_Stats_t        s_dht11_stats;      /**< 事务统计累加器：仅任务上下文读写 */
static Dht11_WaitMsFn_t     s_wait_fn = NULL;   /**< 起始低电平延时钩子；NULL 时用 DWT 忙等 */

static volatile D11_State_t s_state = D11_ST_IDLE; /**< 状态机当前态；任务与中断共同读写 */
static volatile uint32_t    s_fall[DHT11_EDGE_MAX]; /**< 每个下降沿的 DWT 周期，EXTI 中断写 */
static volatile uint32_t    s_rise[DHT11_EDGE_MAX]; /**< 每个上升沿的 DWT 周期，EXTI 中断写 */
static volatile uint8_t     s_nfall;            /**< 已记录下降沿个数，0~DHT11_EDGE_MAX */
static volatile uint8_t     s_nrise;            /**< 已记录上升沿个数，0~DHT11_EDGE_MAX */

static uint32_t             s_trig_ts;           /**< 拉低瞬间的 DWT 周期 */
static uint32_t             s_release_ts;        /**< 释放瞬间的 DWT 周期 */
static uint32_t             s_last_edge_ts;      /**< 最近一次边沿的 DWT 周期 */
static volatile uint32_t    s_done_ts;           /**< 捕获完成时刻：判超期只认它，不认任务返回时刻 */
static volatile uint32_t    s_isr_start_low_us;  /**< TIM6 中断写：起始段实际长度（us） */
static volatile uint32_t    s_isr_ack_delay_us;  /**< EXTI 中断写：首个应答下降沿延迟（us） */
static DHT11_Stats_t        s_dht11_pub;         /**< 已发布副本：只由任务在事务收尾后写 */
static uint32_t             s_tim_per_us = 1U;   /**< 分频后每 us 的 TIM6 计数（84MHz->1MHz 时为 1） */

/* 私有函数声明 -------------------------------------------------------------*/

static uint32_t D11_CyclesPerUs(void);
static void     D11_WriteLevel(uint8_t level);
static void     D11_ReleaseBus(void);
static void     D11_DriveLow(void);
static uint8_t  D11_PinLevel(void);
static void     D11_ExtiSet(uint8_t enable);
static void     D11_TimerArmUs(uint32_t us);
static void     D11_StopCapture(void);
static void     D11_Publish(void);
static DHT11_Status_t D11_Parse(DHT11_Data_t *out);

/* 私有函数 ----------------------------------------------------------------*/

/**
 * @brief 取 1 us 对应的 DWT 周期数。
 *
 * @return 1 us 的周期数（168 MHz 时为 168），最小为 1
 * @note 每次现算 SystemCoreClock，不缓存，运行中改频后仍然正确。
 */
static uint32_t D11_CyclesPerUs(void)
{
    uint32_t per_us;

    per_us = SystemCoreClock / 1000000U;
    if (per_us == 0U)
    {
        per_us = 1U;
    }

    return per_us;
}

/**
 * @brief 设置 DQ 输出电平（开漏：1 释放，0 主动拉低）。
 *
 * @param[in] level 0 拉低总线；非 0 释放总线交还上拉
 */
static void D11_WriteLevel(uint8_t level)
{
    if (level != 0U)
    {
        GPIO_SetBits(DHT11_PORT, DHT11_PIN);
    }
    else
    {
        GPIO_ResetBits(DHT11_PORT, DHT11_PIN);
    }
}

/**
 * @brief 释放总线，由上拉电阻把 DQ 拉高。
 */
static void D11_ReleaseBus(void)
{
    D11_WriteLevel(1U);
}

/**
 * @brief 主动拉低总线，用于发出起始信号。
 */
static void D11_DriveLow(void)
{
    D11_WriteLevel(0U);
}

/**
 * @brief 读当前线路电平。
 *
 * @return 0 低电平；1 高电平
 */
static uint8_t D11_PinLevel(void)
{
    return (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) != Bit_RESET) ? 1U : 0U;
}

/**
 * @brief 打开或关闭 DQ 的 EXTI 边沿中断。
 *
 * @param[in] enable 0 关闭；非 0 打开（上升沿与下降沿都触发）
 * @note 只在事务期间打开，空闲时保持关闭，避免总线毛刺误进中断。
 */
static void D11_ExtiSet(uint8_t enable)
{
    EXTI_InitTypeDef exti;

    exti.EXTI_Line = DHT11_EXTI_LINE;
    exti.EXTI_Mode = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
    exti.EXTI_LineCmd = (enable != 0U) ? ENABLE : DISABLE;

    EXTI_Init(&exti);
}

/**
 * @brief 让 TIM6 在指定微秒后产生一次更新中断（单次计时）。
 *
 * @param[in] us 延时值（us），内部夹限到 1..65535 个计数
 * @note 先判溢出再相乘，避免乘法结果悄悄落进 16 位范围；写 ARR 之前先停表并清挂起。
 */
static void D11_TimerArmUs(uint32_t us)
{
    uint32_t ticks;

    /* 先判再乘，避免乘法溢出后仍然悄悄落进 16 位范围 */
    if (s_tim_per_us > 1U)
    {
        ticks = (us > (0xFFFFU / s_tim_per_us)) ? 0xFFFFU : (us * s_tim_per_us);
    }
    else
    {
        ticks = (us > 0xFFFFU) ? 0xFFFFU : us;
    }
    if (ticks == 0U)
    {
        ticks = 1U;
    }

    TIM_Cmd(TIM6, DISABLE);
    TIM_SetCounter(TIM6, 0U);
    TIM_SetAutoreload(TIM6, (uint16_t)(ticks - 1U));
    TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
    TIM_Cmd(TIM6, ENABLE);
}

/**
 * @brief 结束接收：关边沿中断、停定时器、清挂起并交还总线。
 *
 * @note 任何收尾路径都必须经由本函数把总线交还上拉，否则模块认为主机仍占用
 *       总线，下一次事务必然失败（T026-R03）。
 */
static void D11_StopCapture(void)
{
    D11_ExtiSet(0U);
    TIM_Cmd(TIM6, DISABLE);
    TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
    EXTI_ClearITPendingBit(DHT11_EXTI_LINE);

    /* 任何收尾路径都必须把总线交还给上拉：超时后若继续由 MCU 拉低，
       模块会一直看到主机占用总线，下一次事务也不可能成功（T026-R03）。 */
    D11_ReleaseBus();
}

/**
 * @brief 发布一份已完成的事务诊断，供屏幕等只读读者使用。
 *
 * @note 结构体拷贝在 PRIMASK 极短临界区内完成（约几十字节），不解析、不格式化、
 *       不等待；中断侧只写 s_isr_* 工作区，不写这里（T026-R05）。
 */
static void D11_Publish(void)
{
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    s_dht11_pub = s_dht11_stats;
    __set_PRIMASK(primask);
}

/**
 * @brief 按捕获到的边沿时间戳解析 40 bit 帧。
 *
 * @param[out] out 解析成功时写入测量值：humidity_x10 单位 0.1 %RH、
 *                 temperature_x10 单位 0.1 ℃（负温由帧内 bit7 还原）
 * @return 解析状态：DHT11_STATUS_OK 成功；PROBE 无边沿；BITFLOW 边沿数不足或应答
 *         电平超范围；CHECKSUM 校验和不符
 * @note 顺带填写 s_dht11_stats（阶段号、边沿计数、原始帧、各段脉宽），仅任务上下文调用。
 */
static DHT11_Status_t D11_Parse(DHT11_Data_t *out)
{
    uint32_t cpus;
    uint32_t width;
    uint32_t sum;
    uint8_t  i;
    uint8_t  idx;
    uint8_t  bit;
    uint8_t  nf;
    uint8_t  nr;
    uint8_t  frame[DHT11_FRAME_BYTES];

    cpus = D11_CyclesPerUs();
    nf = s_nfall;
    nr = s_nrise;

    s_dht11_stats.fall_count = nf;
    s_dht11_stats.rise_count = nr;
    s_dht11_stats.start_low_us = s_isr_start_low_us;
    s_dht11_stats.ack_delay_us = s_isr_ack_delay_us;
    s_dht11_stats.bit_index = 0U;

    if (s_last_edge_ts != 0U)
    {
        width = (uint32_t)(s_last_edge_ts - s_trig_ts) / cpus;
        s_dht11_stats.frame_us = (uint16_t)((width > 0xFFFFU) ? 0xFFFFU : width);
    }

    /* 一个边沿都没有：模块没接、没供电或已损坏 */
    if (nf == 0U)
    {
        s_dht11_stats.stage = 1U;
        return DHT11_STATUS_PROBE;
    }

    /* 边沿数量不足，或应答高低电平不在合法范围 */
    if ((nf < DHT11_FALL_MIN) || (nr < DHT11_FALL_MIN))
    {
        s_dht11_stats.stage = 2U;
        return DHT11_STATUS_BITFLOW;
    }

    width = (uint32_t)(s_rise[0] - s_fall[0]) / cpus;
    s_dht11_stats.ack_low_us = (uint16_t)((width > 0xFFFFU) ? 0xFFFFU : width);
    width = (uint32_t)(s_fall[1] - s_rise[0]) / cpus;
    s_dht11_stats.ack_high_us = (uint16_t)((width > 0xFFFFU) ? 0xFFFFU : width);

    if ((s_dht11_stats.ack_low_us < DHT11_ACK_MIN_US) ||
        (s_dht11_stats.ack_low_us > DHT11_ACK_MAX_US))
    {
        s_dht11_stats.stage = 2U;
        return DHT11_STATUS_BITFLOW;
    }

    /* 还原 40bit：每位的“低”是 fall[i+1]..rise[i+1]，“高”是 rise[i+1]..fall[i+2] */
    for (i = 0U; i < DHT11_FRAME_BYTES; i++)
    {
        frame[i] = 0U;
    }

    for (i = 0U; i < DHT11_BIT_TOTAL; i++)
    {
        idx = (uint8_t)(i + 1U);
        if ((uint8_t)(i + 2U) < nf)
        {
            width = (uint32_t)(s_fall[(uint8_t)(i + 2U)] - s_rise[idx]) / cpus;
            bit = (width > DHT11_BIT_ONE_MIN_US) ? 1U : 0U;
        }
        else
        {
            /* 末位没有收尾沿：后面没有下降沿说明高电平一直拖到静默超时，判 1 */
            bit = 1U;
        }

        if (bit != 0U)
        {
            frame[(uint8_t)(i / DHT11_BITS_PER_BYTE)] |=
                (uint8_t)(0x80U >> (i % DHT11_BITS_PER_BYTE));
        }

        s_dht11_stats.bit_index = (uint8_t)(i + 1U);
    }

    for (i = 0U; i < DHT11_FRAME_BYTES; i++)
    {
        s_dht11_stats.raw[i] = frame[i];
    }
    s_dht11_stats.raw_len = DHT11_FRAME_BYTES;

    sum = (uint32_t)(frame[0] + frame[1] + frame[2] + frame[3]);
    if ((uint8_t)(sum & 0xFFU) != frame[4])
    {
        s_dht11_stats.stage = 3U;
        return DHT11_STATUS_CHECKSUM;
    }

    /* 湿度：整数 + 小数（DHT11 小数位通常为 0）；温度：bit7 为负号 */
    out->humidity_x10 = (uint16_t)(((uint16_t)frame[0] * 10U) + (uint16_t)(frame[1] & 0x0FU));

    if ((frame[3] & 0x80U) != 0U)
    {
        out->temperature_x10 = (int16_t)(0 - (((int16_t)frame[2] * 10) + (int16_t)(frame[3] & 0x7FU)));
    }
    else
    {
        out->temperature_x10 = (int16_t)(((int16_t)frame[2] * 10) + (int16_t)(frame[3] & 0x7FU));
    }

    s_dht11_stats.last = *out;
    s_dht11_stats.stage = 0U;

    return DHT11_STATUS_OK;
}

/* 公开函数 ----------------------------------------------------------------*/

/**
 * @brief 配置 PG9、EXTI9 与 TIM6，可重复调用。
 *
 * @note PG9 设为开漏输出并开内部上拉；EXTI9 双边沿先关着，事务开始时才开；
 *       TIM6 按实际 APB1 定时器时钟分频到 1 MHz 并算出 s_tim_per_us。
 *       只做配置，不采样、不打印；上电初始化阶段调用一次。
 */
void DHT11_Init(void)
{
    GPIO_InitTypeDef        gpio;
    EXTI_InitTypeDef        exti;
    TIM_TimeBaseInitTypeDef tb;
    NVIC_InitTypeDef        nvic;
    RCC_ClocksTypeDef       clk;
    uint32_t                tim_clk;
    uint32_t                presc;

    RCC_AHB1PeriphClockCmd(DHT11_GPIO_CLK, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM6, ENABLE);

    /* PG9：开漏输出 + 内部上拉；开漏下 ODR 写 1 就是“释放”，IDR 仍读真实线路 */
    gpio.GPIO_Pin = DHT11_PIN;
    gpio.GPIO_Mode = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_OD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(DHT11_PORT, &gpio);
    D11_ReleaseBus();

    s_state = D11_ST_IDLE;
    s_nfall = 0U;
    s_nrise = 0U;

    /* EXTI9 双边沿，先关着，事务开始时才打开 */
    SYSCFG_EXTILineConfig(DHT11_EXTI_PORT_SRC, DHT11_EXTI_PIN_SRC);

    exti.EXTI_Line = DHT11_EXTI_LINE;
    exti.EXTI_Mode = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
    exti.EXTI_LineCmd = DISABLE;
    EXTI_Init(&exti);
    EXTI_ClearITPendingBit(DHT11_EXTI_LINE);

    nvic.NVIC_IRQChannel = DHT11_EXTI_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = DHT11_IRQ_PREEMPT_PRIO;
    nvic.NVIC_IRQChannelSubPriority = DHT11_IRQ_SUB_PRIO;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    /* TIM6：分频到 1 MHz，单次计时，由 D11_TimerArmUs 装初值后启动 */
    RCC_GetClocksFreq(&clk);
    tim_clk = clk.PCLK1_Frequency;
    if ((RCC->CFGR & RCC_CFGR_PPRE1) != 0U)
    {
        /* APB1 预分频 != 1 时，定时器时钟是 PCLK1 的 2 倍 */
        tim_clk *= 2U;
    }

    presc = tim_clk / 1000000U;
    if (presc == 0U)
    {
        presc = 1U;
    }
    if (presc > 0x10000U)
    {
        presc = 0x10000U;
    }

    tb.TIM_Prescaler = (uint16_t)(presc - 1U);
    tb.TIM_CounterMode = TIM_CounterMode_Up;
    tb.TIM_Period = 0xFFFFU;
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    tb.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(TIM6, &tb);

    /* 分频后的计数频率 = tim_clk / presc（Hz），再除以 1e6 才是“每 us 的计数”。
       84 MHz / 84 = 1 MHz -> 每 us 1 个计数。这里少除一次 1e6 就会让 ticks 放大 1000000 倍，
       20 ms 又被截断成 65535 ticks = 65.5 ms（2026-12-06 上板实测 W=65 ms 的第二个成因）。 */
    s_tim_per_us = (tim_clk / presc) / 1000000U;
    if (s_tim_per_us == 0U)
    {
        s_tim_per_us = 1U;
    }

    TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
    TIM_ITConfig(TIM6, TIM_IT_Update, ENABLE);
    TIM_Cmd(TIM6, DISABLE);

    nvic.NVIC_IRQChannel = TIM6_DAC_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = DHT11_IRQ_PREEMPT_PRIO;
    nvic.NVIC_IRQChannelSubPriority = DHT11_IRQ_SUB_PRIO;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    s_dht11_stats.stage = 0U;
    s_dht11_stats.raw_len = 0U;
    s_dht11_stats.bit_index = 0U;
    s_dht11_stats.tim_per_us = (uint16_t)((s_tim_per_us > 0xFFFFU) ? 0xFFFFU : s_tim_per_us);
}

/**
 * @brief 注册事务轮询期间的让出函数。
 *
 * @param[in] fn 等待函数；NULL 表示回到内部 DWT 忙等（仅裸机调试用）
 * @note RTOS 下应注册 vTaskDelay 包装，否则 20 ms 起始段会独占 CPU；只写一个函数指针。
 */
void DHT11_SetWaitFn(Dht11_WaitMsFn_t fn)
{
    s_wait_fn = fn;
}

/**
 * @brief 总线电气自检，只回读电平，不发起协议交互。
 *
 * @param[out] low_level  主动拉低期间回读的电平，可为 NULL
 * @param[out] high_level 释放期间回读的电平，可为 NULL
 * @return 1 电气正常（释放为高、拉低为低）；0 异常（断路、短路或上下拉缺失）
 * @note 每步各忙等 50 us，整函数约 150 us，可在初始化阶段调用。
 */
uint8_t DHT11_BusSelfTest(uint8_t *low_level, uint8_t *high_level)
{
    uint8_t hi;
    uint8_t lo;

    D11_ReleaseBus();
    Dwt_DelayUs(50U);
    hi = D11_PinLevel();

    D11_DriveLow();
    Dwt_DelayUs(50U);
    lo = D11_PinLevel();

    D11_ReleaseBus();
    Dwt_DelayUs(50U);

    if (low_level != NULL)
    {
        *low_level = lo;
    }
    if (high_level != NULL)
    {
        *high_level = hi;
    }

    return ((hi != 0U) && (lo == 0U)) ? 1U : 0U;
}

/**
 * @brief 读一帧温湿度，全程有界约 60 ms，失败不改写 *out。
 *
 * @param[out] out 成功时写入测量值（humidity_x10 单位 0.1 %RH，temperature_x10 单位 0.1 ℃）
 * @return 读取状态：DHT11_STATUS_OK 成功；INVALID_ARG 指针为空；NOT_READY DWT 未就绪
 *         或上一次事务未收尾；TIMEOUT 超期；PROBE/BITFLOW/CHECKSUM 由解析给出
 * @note 非可重入的单实例事务：拉低 20 ms 后由 TIM6 中断释放，任务侧按 s_wait_fn
 *       让出 CPU 轮询状态机；截止时刻按触发瞬间计算，超期帧不解析（T026-R03）。
 */
DHT11_Status_t DHT11_Read(DHT11_Data_t *out)
{
    DHT11_Status_t status;
    uint32_t       start_ts;
    uint32_t       limit;

    if (out == NULL)
    {
        s_dht11_stats.error_count++;
        s_dht11_stats.last_status = DHT11_STATUS_INVALID_ARG;
        return DHT11_STATUS_INVALID_ARG;
    }

    if (Dwt_IsReady() == 0U)
    {
        s_dht11_stats.error_count++;
        s_dht11_stats.last_status = DHT11_STATUS_NOT_READY;
        return DHT11_STATUS_NOT_READY;
    }

    /* 单实例：上一次事务还没收尾就不重入 */
    if (s_state != D11_ST_IDLE)
    {
        s_dht11_stats.error_count++;
        s_dht11_stats.last_status = DHT11_STATUS_NOT_READY;
        return DHT11_STATUS_NOT_READY;
    }

    /* 清本轮证据 */
    s_nfall = 0U;
    s_nrise = 0U;
    s_last_edge_ts = 0U;
    s_done_ts = 0U;
    s_dht11_stats.raw_len = 0U;
    s_dht11_stats.bit_index = 0U;
    s_dht11_stats.stage = 0U;
    s_dht11_stats.ack_low_us = 0U;
    s_dht11_stats.ack_high_us = 0U;
    s_dht11_stats.frame_us = 0U;
    s_dht11_stats.fall_count = 0U;
    s_dht11_stats.rise_count = 0U;

    /* 发起事务：拉低 + 硬件定时 20 ms 后自动释放 */
    s_state = D11_ST_TRIGGER;
    D11_DriveLow();
    s_trig_ts = Dwt_GetCycles();
    s_dht11_stats.ack_delay_us = DHT11_ACK_WAIT_US;
    s_isr_start_low_us = 0U;                 /* 中断工作区也清零，避免超时读到上轮值 */
    s_isr_ack_delay_us = DHT11_ACK_WAIT_US;
    D11_TimerArmUs(DHT11_START_LOW_MS * 1000U);
    D11_ExtiSet(1U);

    /* 让出 CPU 轮询，中断里推进状态机。
       截止时刻按“触发那一刻”算，不按任务开始轮询的时刻：任务被抢占晚来几毫秒
       不该作废一帧合法数据，反过来也不能因为晚来就放过已经超期的捕获（T026-R03）。 */
    start_ts = s_trig_ts;
    limit = DHT11_TOTAL_TIMEOUT_US * D11_CyclesPerUs();

    while ((s_state == D11_ST_TRIGGER) || (s_state == D11_ST_CAPTURE))
    {
        if ((uint32_t)(Dwt_GetCycles() - start_ts) > limit)
        {
            s_state = D11_ST_TIMEOUT;
            D11_StopCapture();
            break;
        }

        if (s_wait_fn != NULL)
        {
            s_wait_fn(1U);
        }
        else
        {
            Dwt_DelayMs(1U);
        }
    }

    /* 捕获已完成，但“完成时刻”本身已越过截止：这属于采集超期，不是任务晚到。
       旧写法只在轮询循环里查截止，中断把状态直接置 DONE 后任务恢复会绕过检查，
       于是 70 ms 才收完的帧仍可能被解析成功（T026-R03 剩余项）。
       两个时间戳都来自同一个 DWT 计数器，无符号相减即处理了 32 位回绕
       （回绕周期约 25.5 s，本窗口只有几十毫秒）。 */
    if ((s_state == D11_ST_DONE) &&
        ((uint32_t)(s_done_ts - s_trig_ts) > limit))
    {
        s_state = D11_ST_TIMEOUT;
        D11_StopCapture();
    }

    if (s_state == D11_ST_TIMEOUT)
    {
        /* 总超时 / 帧内静默超时 / 完成时刻超期：捕获已冻结、DQ 已释放，
           不允许继续解析，也不改写 *out、不增加 ok_count（T026-R03）。 */
        s_dht11_stats.fall_count = s_nfall;
        s_dht11_stats.rise_count = s_nrise;
        s_dht11_stats.start_low_us = s_isr_start_low_us;
        s_dht11_stats.ack_delay_us = s_isr_ack_delay_us;
        s_dht11_stats.stage = 4U;
        s_dht11_stats.bit_index = 0U;
        status = DHT11_STATUS_TIMEOUT;
        s_dht11_stats.error_count++;
    }
    else
    {
        status = D11_Parse(out);

        if (status == DHT11_STATUS_OK)
        {
            s_dht11_stats.ok_count++;
        }
        else
        {
            s_dht11_stats.error_count++;
        }
    }

    s_dht11_stats.last_status = status;
    s_state = D11_ST_IDLE;

    D11_Publish();

    return status;
}

/**
 * @brief 读取诊断快照。
 *
 * @param[out] stats 输出诊断副本；NULL 时为空操作
 * @note 拷贝在 PRIMASK 极短临界区内完成，可被任务与看门狗路径安全调用。
 */
void DHT11_GetStats(DHT11_Stats_t *stats)
{
    uint32_t primask;

    if (stats == NULL)
    {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    *stats = s_dht11_pub;
    __set_PRIMASK(primask);
}

/**
 * @brief TIM6 更新中断：起始段到点释放总线，或接收静默超时收尾。
 *
 * @note 中断上下文，耗时仅有几次寄存器读写；只推进 s_state 与 s_isr_* 工作区，
 *       不解析帧、不打印、不调用可能阻塞的接口。
 */
void DHT11_TimIrqHandler(void)
{
    uint32_t now;

    if (TIM_GetITStatus(TIM6, TIM_IT_Update) == RESET)
    {
        return;
    }

    TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
    TIM_Cmd(TIM6, DISABLE);

    if (s_state == D11_ST_TRIGGER)
    {
        /* 先真正把 DQ 放开，再取时间戳：W 测的是“拉低 -> 实际释放”，
           不是释放之前的那一刻（T026-R03）。ISR 与 GPIO 写完之间仍有几个周期的
           中断/写口延迟，这里如实包含在内，不宣称硬件比较输出。 */
        D11_ReleaseBus();
        now = Dwt_GetCycles();
        s_release_ts = now;
        s_isr_start_low_us = (uint32_t)((now - s_trig_ts) / D11_CyclesPerUs());

        s_state = D11_ST_CAPTURE;

        /* 释放总线这一下本身就是上升沿，会立刻把 EXTI 挂起。这里把它清掉，
           否则它会被当成“应答上升沿”写进 s_rise[0]，ack_low 变成负数回绕。 */
        EXTI_ClearITPendingBit(DHT11_EXTI_LINE);

        D11_TimerArmUs(DHT11_ACK_WAIT_US);
    }
    else if (s_state == D11_ST_CAPTURE)
    {
        /* 静默超时：够 41 个下降沿就算收完（末位为 1 时没有收尾沿） */
        if (s_nfall >= DHT11_FALL_MIN)
        {
            s_done_ts = Dwt_GetCycles();   /* 冻结“采集完成时刻” */
            s_state = D11_ST_DONE;
        }
        else
        {
            s_state = D11_ST_TIMEOUT;
        }
        D11_StopCapture();
    }
    else
    {
        /* 其它状态下的残留更新中断，忽略 */
    }
}

/**
 * @brief EXTI9 双边沿中断：只记时间戳，并按静默看门狗判帧尾。
 *
 * @note 中断上下文，单次进入只写一个数组元素与计数；到达 DHT11_EDGE_MAX 或静默
 *       超过 DHT11_EDGE_GAP_US 即停捕获并置 DONE，帧的解析留给任务。
 */
void DHT11_ExtiIrqHandler(void)
{
    uint32_t ts;

    if (EXTI_GetITStatus(DHT11_EXTI_LINE) == RESET)
    {
        return;
    }

    EXTI_ClearITPendingBit(DHT11_EXTI_LINE);

    if (s_state != D11_ST_CAPTURE)
    {
        return;
    }

    ts = Dwt_GetCycles();
    s_last_edge_ts = ts;

    if (D11_PinLevel() == 0U)
    {
        if (s_nfall < DHT11_EDGE_MAX)
        {
            s_fall[s_nfall] = ts;
            s_nfall++;
        }
    }
    else if ((s_nfall == 0U) && (s_nrise == 0U))
    {
        /* 还没见到任何下降沿就先来了上升沿：只可能是自己释放总线那一下
           （EXTI 在 TIM6 ISR 清挂起之后才补进来的情况），丢弃并重挂看门狗 */
        D11_TimerArmUs(DHT11_ACK_WAIT_US);
        return;
    }
    else
    {
        if (s_nrise < DHT11_EDGE_MAX)
        {
            s_rise[s_nrise] = ts;
            s_nrise++;
        }
    }

    /* 只在“应答的那个下降沿”记录一次：此时还没有任何上升沿。
       旧写法只判 nfall==1，紧随其后的应答上升沿（nrise=1、nfall 仍为 1）会再覆盖一次，
       于是 A 变成“应答低电平结束时刻”，比真实延迟多出约 83 us（T026-R08）。 */
    if ((s_nfall == 1U) && (s_nrise == 0U))
    {
        s_isr_ack_delay_us = (uint32_t)((ts - s_release_ts) / D11_CyclesPerUs());
    }

    if (s_nfall >= DHT11_FALL_DONE)
    {
        s_done_ts = ts;                    /* 本沿就是采集完成时刻 */
        s_state = D11_ST_DONE;
        D11_StopCapture();
    }
    else
    {
        /* 帧内不会出现 600 us 的静默，静默到点即本帧结束 */
        D11_TimerArmUs(DHT11_EDGE_GAP_US);
    }
}

/************************ (C) COPYRIGHT *****END OF FILE****/

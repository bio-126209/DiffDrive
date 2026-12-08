/**
  ******************************************************************************
  * @file    EncoderB.c
  * @brief   B 路增量编码器驱动（TIM4 编码器模式 TI12 四倍频 + DWT 计时）
  * @author  DSH
  * @date    2026-12-08
  *
  * 硬件依据：Agent/PROJECT.md D.5.12（T014/V1，目标接线，未上板验证）。
  *     B2A(E2A) / J4.9  -> PB6 / P9.4  TIM4_CH1，AF2
  *     B2B(E2B) / J4.11 -> PB7 / P9.3  TIM4_CH2，AF2
  *   端口/脚号/复用编号与寄存器配置全部在本文件内，基准回到文件级 static。
  *
  * 计数：TIM4 编码器模式 TI12、四倍频，PSC=0、ARR=65535，计数器自由运行，
  *     采样之间不清 CNT；16 位差用模 65536 还原成有符号增量，支持反向回绕。
  * 换算：rpm_x10 = delta × 600 × SystemCoreClock / (CPR × elapsed_cycles)
  *     = (delta / CPR) 圈 × 60 s/min × 10，按【实际窗口周期数】归一，
  *     不使用名义采样周期；中间量用 64 位，除零返回无效。
  *
  * 采样窗口：调用间隔即窗口，最小 1 ms（ENCODERB_MIN_WINDOW_US），因此
  *     10 ms / 20 ms 周期调用都可直接使用；窗口未到返回 0 且不刷新基准，
  *     下个周期自然按更长的实际 dt 归一。
  *
  * 无效判据（都返回 0 并把基准重建到当前时刻/计数）：
  *     断档（elapsed_us > 1 s）、16 位半量程（方向歧义）。这类情况不冒充零速。
  *
  * CPR：1364 沿用旧电机 2026-11-07 手转实测值，只作【暂定参考】；
  *     B 路尚未标定，复核时手转输出轴一圈应约 1364 计数。
  ******************************************************************************
  */

#include "EncoderB.h"

#include "stm32f4xx.h"
#include "Dwt.h"

/* ---------------------------------------------------------------------------
 * 引脚与定时器（唯一出现端口/脚号的地方）
 * ------------------------------------------------------------------------- */
#define ENC_A_PORT              GPIOB
#define ENC_A_PIN               GPIO_Pin_6
#define ENC_A_PINSRC            GPIO_PinSource6
#define ENC_B_PORT              GPIOB
#define ENC_B_PIN               GPIO_Pin_7
#define ENC_B_PINSRC            GPIO_PinSource7
#define ENC_ENC_AF              GPIO_AF_TIM4
#define ENC_GPIO_CLK            RCC_AHB1Periph_GPIOB

#define ENC_TIM                 TIM4
#define ENC_TIM_CLK             RCC_APB1Periph_TIM4
#define ENC_PSC                 0U
#define ENC_ARR                 65535U
#define ENC_INPUT_FILTER        6U      /* 具名数字滤波：约 0.14 us 以内毛刺不计数 */

/* 标定参数：唯一来源在 EncoderB.h，此处只做类型化与单位换算。 */
#define ENC_COUNTS_PER_REV      ((int32_t)ENCODERB_CPR)          /* 每输出轴一圈的计数 */
#define ENC_SIGN                ((int32_t)ENCODERB_SIGN)         /* +1 / -1 */
#define ENC_MIN_WINDOW_US       (ENCODERB_MIN_WINDOW_US)         /* 最小有效窗口 us */
#define ENC_RESYNC_US           1000000U/* 间隔超过 1 s 视为断档，重建基准 */
#define ENC_HALF_RANGE          32768L  /* 16 位半量程，等于它时方向歧义 */

/* ---------------------------------------------------------------------------
 * 文件内私有状态（B 路独立的基准）
 * ------------------------------------------------------------------------- */
static uint32_t s_enc_b_last_cycles = 0U;     /* 上次有效采样的 DWT 时刻 */
static uint16_t s_enc_b_last_cnt    = 0U;     /* 上次有效采样的计数器快照 */
static uint8_t  s_enc_b_have_base   = 0U;     /* 基准是否已建立 */

/**
  * @brief  把 B 路编码器两相引脚配置成上拉输入，并初始化测速状态。
  *  
  * @param  无
  *   
  * @retval 无
  */
void EncoderB_Init(void)
{
    GPIO_InitTypeDef      gpio;  /* PB6/PB7 引脚配置结构（两路编码器输入） */
    TIM_TimeBaseInitTypeDef tb;  /* TIM4 时基结构：PSC=0、ARR=65535（16 位满量程计数） */
    TIM_ICInitTypeDef     ic;    /* 输入捕获结构：两路都直连 TI、不分频、滤波 6 */

    RCC_AHB1PeriphClockCmd(ENC_GPIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(ENC_TIM_CLK, ENABLE);

    /* 1) PB6/PB7 复用为 TIM4_CH1/CH2，开内部上拉便于悬空时读数稳定 */
    gpio.GPIO_Pin   = ENC_A_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    gpio.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_Init(ENC_A_PORT, &gpio);
    GPIO_PinAFConfig(ENC_A_PORT, ENC_A_PINSRC, ENC_ENC_AF);

    gpio.GPIO_Pin = ENC_B_PIN;
    GPIO_Init(ENC_B_PORT, &gpio);
    GPIO_PinAFConfig(ENC_B_PORT, ENC_B_PINSRC, ENC_ENC_AF);

    /* 2) TIM4 编码器模式 TI12、四倍频、自由运行 */
    TIM_TimeBaseStructInit(&tb);
    tb.TIM_Prescaler         = ENC_PSC;
    tb.TIM_Period            = ENC_ARR;
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(ENC_TIM, &tb);

    TIM_EncoderInterfaceConfig(ENC_TIM, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);

    /* 两通道都用直接输入、不分频、相同滤波 */
    TIM_ICStructInit(&ic);
    ic.TIM_ICPolarity  = TIM_ICPolarity_Rising;
    ic.TIM_ICSelection = TIM_ICSelection_DirectTI;
    ic.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    ic.TIM_ICFilter    = ENC_INPUT_FILTER;
    ic.TIM_Channel     = TIM_Channel_1;
    TIM_ICInit(ENC_TIM, &ic);
    ic.TIM_Channel     = TIM_Channel_2;
    TIM_ICInit(ENC_TIM, &ic);

    TIM_SetCounter(ENC_TIM, 0U);
    TIM_Cmd(ENC_TIM, ENABLE);

    /* 3) 私有基准：只清本模块状态，不动 DWT 与任何其他定时器 */
    s_enc_b_last_cnt    = (uint16_t)ENC_TIM->CNT;
    s_enc_b_last_cycles = (Dwt_IsReady() != 0U) ? Dwt_GetCycles() : 0U;
    s_enc_b_have_base   = Dwt_IsReady();
}

/**
  * @brief  用上一周期的计数差与时间差算出 B 路转速，结果写入输出结构。
  *  
  * @param  out  输出结构，回填计数差、时间差与转速
  *   
  * @retval 1 = 本次给出了新样本；0 = 数据不足或参数为空
  */
uint8_t EncoderB_ReadSpeed(EncoderB_Data_t *out)
{
    uint32_t now;         /* 本次采样时刻的 DWT 周期值 */
    uint32_t cycles;      /* 距上次有效基准经过的 CPU 周期数 */
    uint32_t elapsed_us;  /* 换算出的实际经过微秒数 */
    uint16_t cnt;         /* 本次读到的 TIM4 计数器值（0..65535） */
    uint16_t diff;        /* 两次计数之差（16 位无符号差） */
    int32_t  delta;       /* 按半量程还原方向后的计数值变化（可为负） */
    int64_t  numer;       /* 转速分子 = delta × 600 × 主频，整数运算避免浮点 */
    int64_t  denom;       /* 转速分母 = 每转计数 CPR × 周期数 */

    if (out == 0)
    {
        return 0U;                              /* NULL 安全返回 */
    }

    if (Dwt_IsReady() == 0U)
    {
        s_enc_b_have_base = 0U;                 /* 时基未就绪：不产生样本 */
        return 0U;
    }

    if (s_enc_b_have_base == 0U)
    {
        /* 时基刚就绪或刚初始化：本次只建基准，不产生样本 */
        s_enc_b_last_cnt    = (uint16_t)ENC_TIM->CNT;
        s_enc_b_last_cycles = Dwt_GetCycles();
        s_enc_b_have_base   = 1U;
        return 0U;
    }

    now    = Dwt_GetCycles();
    cycles = now - s_enc_b_last_cycles;         /* uint32 无符号差，回绕安全 */

    if (cycles == 0U)
    {
        return 0U;
    }

    /* 实际窗口时长（us），用 64 位乘除避免 32 位溢出 */
    elapsed_us = (uint32_t)(((uint64_t)cycles * 1000000ULL) / (uint64_t)SystemCoreClock);

    if (elapsed_us < ENC_MIN_WINDOW_US)
    {
        return 0U;                              /* 窗口未到：不刷新基准 */
    }

    cnt = (uint16_t)ENC_TIM->CNT;

    if (elapsed_us > ENC_RESYNC_US)
    {
        /* 间隔过长（调试停机、串口阻塞等）：重建基准并跳过本样本 */
        s_enc_b_last_cycles = now;
        s_enc_b_last_cnt    = cnt;
        return 0U;
    }

    diff = (uint16_t)(cnt - s_enc_b_last_cnt);  /* 模 65536 差 */

    if (diff == (uint16_t)ENC_HALF_RANGE)
    {
        /* 恰为半量程：方向不可判定，重建基准并跳过 */
        s_enc_b_last_cycles = now;
        s_enc_b_last_cnt    = cnt;
        return 0U;
    }

    delta = (diff > (uint16_t)ENC_HALF_RANGE) ? ((int32_t)diff - 65536) : (int32_t)diff;
    delta = delta * (int32_t)ENC_SIGN;

    /* 64 位换算：delta × 600 × SysClk / (CPR × cycles)，按实际窗口归一 */
    numer = (int64_t)delta * 600LL * (int64_t)SystemCoreClock;
    denom = (int64_t)ENC_COUNTS_PER_REV * (int64_t)cycles;

    out->raw_count   = (int32_t)cnt;
    out->delta_count = delta;
    out->elapsed_us  = elapsed_us;
    out->rpm_x10     = (denom != 0LL) ? (int32_t)(numer / denom) : 0;

    s_enc_b_last_cycles = now;
    s_enc_b_last_cnt    = cnt;
    return 1U;                                  /* delta 为 0 也是有效零速样本 */
}

/************************ (C) COPYRIGHT *****END OF FILE****/

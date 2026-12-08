/**
  ******************************************************************************
  * @file    EncoderD.c
  * @brief   D 路增量编码器驱动（TIM3 编码器模式，PB4/PB5）
  * @author  DSH
  * @date    2026-12-08
    * @warning T030 注释整理时脚本误删了本文件的 ENC_* 宏定义块，当前不可编译；
    *          该文件未编入任何工程、无备份副本，确认无价值后可删除。
  *
  * @note    本文件未编入 Demo.uvprojx；T028 起 PB4/PB5 归板载 25Q128 的 SPI1。
  ******************************************************************************
  */

/**
 * @brief 初始化 D 路增量编码器（TIM3 编码器模式，PB4/PB5）。
 *
 * @note 先把 AFIO 的 SWJ_CFG 设为 010 释放 PB4（保留 SW-DP 供下载），再将 ENC_CS
 *       拉高防止共享 SPI 被选中，随后配 PB4/PB5 复用上拉与 TIM3 四倍频计数，
 *       末尾用 DWT 建立私有测速基准；只清本模块状态，不动 DWT 和其他定时器。
 *       本文件未编入 Demo.uvprojx；T028 起 PB4/PB5 归板载 25Q128 的 SPI1，
 *       日后启用 D 路必须换到未占用引脚。
 */
void EncoderD_Init(void)
{
    GPIO_InitTypeDef      gpio;  /* PB4/PB5/PB14 引脚配置结构（两路编码器输入 + 片选） */
    TIM_TimeBaseInitTypeDef tb;  /* TIM3 时基结构：PSC=0、ARR=65535（16 位满量程计数） */
    TIM_ICInitTypeDef     ic;    /* 输入捕获结构：两路都直连 TI、不分频、滤波 6 */

    RCC_AHB1PeriphClockCmd(ENC_GPIO_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(ENC_CS_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(ENC_TIM_CLK, ENABLE);

    /* 0) 释放 PB4：复位后 PB4 是 JTAG 的 NJTRST，只要 JTAG-DP 还开着，TIM3_CH1 就拿不到
     *    这个引脚（RM0090 SWJ_CFG）。这里把 AFIO_MAPR(0x40010004) 的 SWJ_CFG[26:24]
     *    设成 010 = 关闭 JTAG-DP、保留 SW-DP：PA13/PA14 照样能下载调试，PA15/PB3/PB4
     *    交还 GPIO。AFIO 与 SYSCFG 同在 APB2、共用 SYSCFGEN 时钟；本操作只改调试脚
     *    分配，不改任何已经配置好的 GPIO 复用。 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);
    {
        /* 读改写，保留 MII_RMII_SEL 等其它位 */
        volatile uint32_t *const afio_mapr = (volatile uint32_t *)0x40010004UL;
        *afio_mapr = (*afio_mapr & ~(0x7UL << 24)) | (0x2UL << 24);
    }

    /* 1) 先把 SPI Flash 片选锁存为高并输出高，防止共享网络被选中 */
    GPIO_SetBits(ENC_CS_PORT, ENC_CS_PIN);
    gpio.GPIO_Pin   = ENC_CS_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(ENC_CS_PORT, &gpio);

    /* 2) PB4/PB5 复用为 TIM3_CH1/CH2，开内部上拉便于悬空时读数稳定 */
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

    /* 3) TIM3 编码器模式 TI12、四倍频、自由运行 */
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

    /* 4) 私有基准：只清本模块状态，不动 DWT 与任何其他定时器 */
    s_enc_d_last_cnt    = (uint16_t)ENC_TIM->CNT;
    s_enc_d_last_cycles = (Dwt_IsReady() != 0U) ? Dwt_GetCycles() : 0U;
    s_enc_d_have_base   = Dwt_IsReady();
}

/**
 * @brief 读取 D 路编码器速度样本。
 *
 * @param[out] out 采样结果：raw_count 计数器原始值、delta_count 带符号增量、
 *                 elapsed_us 窗口时长（us）、rpm_x10 转速（0.1 rpm 单位）
 * @return 1 产生新样本；0 未产生（out 为 NULL、时基未就绪、窗口不足或需重建基准）
 * @note 首次调用或 DWT 刚就绪时只建基准不产生样本；间隔超过 ENC_RESYNC_US、
 *       增量恰为半量程时丢弃本样本并重建基准；delta 为 0 也属有效零速样本。
 */
uint8_t EncoderD_ReadSpeed(EncoderD_Data_t *out)
{
    uint32_t now;         /* 本次采样时刻的 DWT 周期值 */
    uint32_t cycles;      /* 距上次有效基准经过的 CPU 周期数 */
    uint32_t elapsed_us;  /* 换算出的实际经过微秒数 */
    uint16_t cnt;         /* 本次读到的 TIM3 计数器值（0..65535） */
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
        s_enc_d_have_base = 0U;                 /* 时基未就绪：不产生样本 */
        return 0U;
    }

    if (s_enc_d_have_base == 0U)
    {
        /* 时基刚就绪或刚初始化：本次只建基准，不产生样本 */
        s_enc_d_last_cnt    = (uint16_t)ENC_TIM->CNT;
        s_enc_d_last_cycles = Dwt_GetCycles();
        s_enc_d_have_base   = 1U;
        return 0U;
    }

    now    = Dwt_GetCycles();
    cycles = now - s_enc_d_last_cycles;         /* uint32 无符号差，回绕安全 */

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
        s_enc_d_last_cycles = now;
        s_enc_d_last_cnt    = cnt;
        return 0U;
    }

    diff = (uint16_t)(cnt - s_enc_d_last_cnt);  /* 模 65536 差 */

    if (diff == (uint16_t)ENC_HALF_RANGE)
    {
        /* 恰为半量程：方向不可判定，重建基准并跳过 */
        s_enc_d_last_cycles = now;
        s_enc_d_last_cnt    = cnt;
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

    s_enc_d_last_cycles = now;
    s_enc_d_last_cnt    = cnt;
    return 1U;                                  /* delta 为 0 也是有效零速样本 */
}

/************************ (C) COPYRIGHT *****END OF FILE****/

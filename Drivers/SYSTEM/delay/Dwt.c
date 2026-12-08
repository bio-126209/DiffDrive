/**
 ******************************************************************************
 * @file    Dwt.c
 * @brief   DWT 周期计数器延时驱动实现（见 Dwt.h）
 * @author  DSH
 * @date    2026-12-08
 *
 * 原理：
 *      Cortex-M4 的 DWT->CYCCNT 每个内核时钟周期 +1，HCLK=168 MHz 时
 *      1 us = 168 个周期、1 ms = 168000 个周期，因此不需要任何定时器，
 *      也不需要用循环体标定（搬工程换主频只改 SystemCoreClock 即可）。
 *
 * 精度：
 *      纯忙等，误差只有函数调用开销（几十个周期，约 0.2 us 量级）；
 *      不关中断，中断会插入额外延时（这是忙等延时固有的）。
 *
 * 回绕：
 *      CYCCNT 是 32 位无符号数，25.6 s 回绕一次。驱动用
 *      (now - start) < chunk 的无符号差值比较，回绕时结果仍正确；
 *      单次分块上限 0x40000000 周期（约 6.4 s），远小于回绕周期。
 ******************************************************************************
 */

#include "Dwt.h"

/* DWT_DELAY_MAX_CYCLES 在 Dwt.h 里给出默认值（0x40000000），可被工程 Define 覆盖 */

static uint8_t s_dwt_ready = 0U;
/**
  * @brief  使能跟踪单元时钟与 DWT 周期计数器，并把计数清零。
  *  
  * @param  无
  *   
  * @retval  无
  */
void Dwt_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;     /* 打开跟踪/调试模块时钟 */
    DWT->CYCCNT = 0U;                                   /* 周期计数器清零 */
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;               /* 启动周期计数器 */

    s_dwt_ready = 1U;
}
/**
  * @brief  查询 DWT 周期计数器是否已初始化完成。
  *  
  * @param  无
  *   
  * @retval  1 = 可用；0 = 未初始化。
  */
uint8_t Dwt_IsReady(void)
{
    return s_dwt_ready;
}
/**
  * @brief  读取当前 DWT 周期计数（32 位，约 25 s @168 MHz 回绕）。
  *  
  * @param  无
  *   
  * @retval  启动以来的 CPU 周期数。
  */
uint32_t Dwt_GetCycles(void)
{
    return DWT->CYCCNT;
}
/**
  * @brief  把当前周期计数按系统主频换算成微秒数。
  *  
  * @param  无
  *   
  * @retval  启动以来的微秒数；主频异常时为 0。
  */
uint32_t Dwt_GetUs(void)
{
    uint32_t fac_us = SystemCoreClock / 1000000U;       /* 每 us 的周期数 */

    return (fac_us == 0U) ? 0U : (DWT->CYCCNT / fac_us);
}
/**
  * @brief  把周期数按系统主频换算成微秒。
  *  
  * @param  cycles  待换算的周期数
  *   
  * @retval  折算后的微秒数
  */
uint32_t Dwt_CyclesToUs(uint32_t cycles)
{
    uint32_t fac_us = SystemCoreClock / 1000000U;

    return (fac_us == 0U) ? 0U : (cycles / fac_us);
}
/**
  * @brief  忙等指定周期数。
  *  
  * @param  cycles  需要等待的周期数
  *   
  * @retval  无
  */
void Dwt_DelayCycles(uint32_t cycles)
{
    while (cycles != 0U)
    {
        uint32_t chunk = (cycles > DWT_DELAY_MAX_CYCLES) ? DWT_DELAY_MAX_CYCLES : cycles;
        uint32_t start = DWT->CYCCNT;

        /* 无符号差值比较：CYCCNT 回绕时依然成立 */
        while ((DWT->CYCCNT - start) < chunk)
        {
        }

        cycles -= chunk;
    }
}
/**
  * @brief  忙等指定微秒数，按周期计数实现。
  *  
  * @param  us  延时长度，单位微秒
  *   
  * @retval  无
  */
void Dwt_DelayUs(uint32_t us)
{
    uint32_t fac_us = SystemCoreClock / 1000000U;       /* 每 us 的周期数，168 MHz 下 = 168 */
    uint32_t max_us;

    if (fac_us == 0U)
    {
        fac_us = 1U;                                    /* 防御：主频低于 1 MHz 的异常配置 */
    }
    max_us = DWT_DELAY_MAX_CYCLES / fac_us;

    while (us != 0U)
    {
        uint32_t chunk = (us > max_us) ? max_us : us;

        Dwt_DelayCycles(chunk * fac_us);                /* chunk <= max_us，不会溢出 */
        us -= chunk;
    }
}
/**
  * @brief  忙等指定毫秒数，内部按微秒逐个累加。
  *  
  * @param  ms  延时长度，单位毫秒
  *   
  * @retval  无
  */
void Dwt_DelayMs(uint32_t ms)
{
    uint32_t cycles_per_ms = SystemCoreClock / 1000U;
    uint32_t max_ms;

    if (cycles_per_ms == 0U)
    {
        cycles_per_ms = 1U;
    }
    max_ms = DWT_DELAY_MAX_CYCLES / cycles_per_ms;
    if (max_ms == 0U)
    {
        max_ms = 1U;
    }

    while (ms != 0U)
    {
        uint32_t chunk = (ms > max_ms) ? max_ms : ms;

        Dwt_DelayCycles(chunk * cycles_per_ms);
        ms -= chunk;
    }
}

/************************ (C) COPYRIGHT *****END OF FILE****/

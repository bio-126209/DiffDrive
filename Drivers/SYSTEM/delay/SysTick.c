/**
 ******************************************************************************
 * @file    SysTick.c
 * @brief   SysTick 1 ms 系统节拍 + 毫秒级延时驱动实现（见 SysTick.h）
 * @author  DSH
 * @date    2026-12-08
 *
 * 结构：
 *      SysTick_Init()  -> SysTick_Config(SystemCoreClock/1000)，开中断
 *      SysTick_Handler in User/stm32f4xx_it.c -> SysTick_ISR() -> s_tick++
 *      SysTick_DelayMs() -> 轮询 tick 差值，不关中断
 *
 * 为什么毫秒延时用轮询而不是再配一次 SysTick：
 *      SysTick 只有一个，重装载会被 1 ms 节拍占用；用节拍差值做延时
 *      既不打断节拍，也不需要额外的定时器。
 ******************************************************************************
 */

#include "SysTick.h"

/* 累计节拍数：1 tick = 1/SYSTICK_TICK_HZ 秒 = 1 ms */
static volatile uint32_t s_tick = 0U;
/**
  * @brief  配置 SysTick 为固定节拍（SYSTICK_TICK_HZ）并启动计数，优先级放到最低。
  *  
  * @param  无
  *   
  * @retval  无
  */
void SysTick_Init(void)
{
    s_tick = 0U;

    /* SysTick_Config 返回 1 = 重装载值超出 24 位范围（主频/频率比过大） */
    (void)SysTick_Config(SystemCoreClock / SYSTICK_TICK_HZ);

    /* 节拍优先级放到最低，避免抢占用户外设中断 */
    NVIC_SetPriority(SysTick_IRQn, (1UL << __NVIC_PRIO_BITS) - 1UL);
}
/**
  * @brief  读取累计节拍数（1 tick = 1 ms）。
  *  
  * @param  无
  *   
  * @retval  上电以来的节拍计数。
  */
uint32_t SysTick_GetTick(void)
{
    return s_tick;
}
/**
  * @brief  读取经过的毫秒数，与 SysTick_GetTick 等价（保留两种命名）。
  *  
  * @param  无
  *   
  * @retval  上电以来的毫秒数。
  */
uint32_t SysTick_GetMs(void)
{
    return s_tick;
}
/**
  * @brief  基于毫秒计数做忙等延时，不用中断。
  *  
  * @param  ms  延时长度，单位毫秒
  *   
  * @retval  无
  */
void SysTick_DelayMs(uint32_t ms)
{
    uint32_t start;
    uint32_t ticks;

    if (ms == 0U)
    {
        return;
    }

    /* 毫秒 -> 节拍：@1 kHz 时 1:1；编译器会把常量除法折成移位/乘法 */
    ticks = (uint32_t)(((uint64_t)ms * (uint64_t)SYSTICK_TICK_HZ) / 1000U);
    start = SysTick_GetTick();

    /* 无符号差值比较，节拍回绕（约 49.7 天）时依然成立 */
    while ((SysTick_GetTick() - start) < ticks)
    {
    }
}
/**
  * @brief  把节拍计数清零（SysTick 继续运行）。
  *  
  * @param  无
  *   
  * @retval  无
  */
void SysTick_Reset(void)
{
    s_tick = 0U;
}
/**
  * @brief  用计数差值折算出的忙等微秒延时，精度受主频与循环开销限制。
  *  
  * @param  us  延时长度，单位微秒
  *   
  * @retval  无
  */
void SysTick_DelayUs(uint32_t us)
{
    uint32_t fac_us;
    uint32_t reload;
    uint32_t ms;
    uint32_t remain_us;
    uint32_t need;
    uint32_t prev;
    uint32_t cur;
    uint32_t done;

    if (us == 0U)
    {
        return;
    }

    fac_us = SystemCoreClock / 1000000U;        /* 每 us 的周期数，168 MHz 下 = 168 */
    if (fac_us == 0U)
    {
        fac_us = 1U;
    }

    /* SysTick 未启动时数不了周期：退化成整毫秒延时 */
    if ((SysTick->CTRL & SysTick_CTRL_ENABLE_Msk) == 0U)
    {
        SysTick_DelayMs(us / SYSTICK_US_PER_MS);
        return;
    }

    ms        = us / SYSTICK_US_PER_MS;
    remain_us = us % SYSTICK_US_PER_MS;

    if (ms != 0U)
    {
        SysTick_DelayMs(ms);
    }
    if (remain_us == 0U)
    {
        return;
    }

    reload = SysTick->LOAD + 1U;                /* 一个节拍的周期数（@168 MHz = 168000） */
    need   = remain_us * fac_us;                /* 恒 < reload，不会跨节拍 */
    prev   = SysTick->VAL;
    done   = 0U;

    while (done < need)
    {
        cur = SysTick->VAL;

        if (cur <= prev)
        {
            done += prev - cur;                 /* 正常倒数 */
        }
        else
        {
            done += prev + (reload - cur);      /* 中间发生了重装载，补上一圈的差值 */
        }

        prev = cur;
    }
}
/**
  * @brief  节拍中断的内容：累加毫秒计数。
  *  
  * @param  无
  *   
  * @retval  无
  */
void SysTick_ISR(void)
{
    s_tick++;
}

/************************ (C) COPYRIGHT *****END OF FILE****/

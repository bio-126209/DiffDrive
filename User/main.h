/**
  ******************************************************************************
  * @file    main.h
  * @brief   用户公共头文件（模板）
  * @author  DSH
  * @date    2026-12-08
  ******************************************************************************
  */

#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
 extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx.h"
#include "SysTick.h"
#include "Dwt.h"

/* ===== 统一延时接口（宏层） =================================================
 * 底层两套实现各自可独立使用：
 *      SysTick：SYSTICK_DELAY_MS()/SYSTICK_DELAY_US()（轮询节拍，不关中断）
 *      DWT    ：DWT_DELAY_MS()/DWT_DELAY_US()      （忙等，精确到内核周期）
 *
 * 这里再包一层不带前缀的短名字，按 DELAY_IMPL 选实现：
 *      DELAY_IMPL = 1  用 SysTick（延时可被中断打断，适合长延时）
 *      DELAY_IMPL = 2  用 DWT（busy-wait，us 级精确，默认）
 *
 * 用法：
 *      delay_init();       // 两个时基都初始化，之后随便换 DELAY_IMPL
 *      delay_us(20);       // 20 us
 *      delay_ms(500);      // 500 ms
 *      uint32_t t = delay_get_ms();
 * ========================================================================== */
#ifndef DELAY_IMPL
#define DELAY_IMPL              2
#endif

#define delay_init()            do { SysTick_Init(); Dwt_Init(); } while (0)

#if (DELAY_IMPL == 1)
#define DELAY_IMPL_NAME         "SysTick"
#define delay_ms(ms)            SysTick_DelayMs((uint32_t)(ms))
#define delay_us(us)            SysTick_DelayUs((uint32_t)(us))
#else
#define DELAY_IMPL_NAME         "DWT"
#define delay_ms(ms)            Dwt_DelayMs((uint32_t)(ms))
#define delay_us(us)            Dwt_DelayUs((uint32_t)(us))
#endif

/* 毫秒计时始终来自 SysTick 节拍（与选哪个延时实现无关） */
#define delay_get_ms()          SysTick_GetMs()
#define delay_get_tick()        SysTick_GetTick()

/* Exported types ------------------------------------------------------------*/

/* Exported constants --------------------------------------------------------*/

/* Exported macro ------------------------------------------------------------*/

/* Exported functions --------------------------------------------------------*/

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/

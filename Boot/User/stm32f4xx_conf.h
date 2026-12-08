/**
  ******************************************************************************
  * @file    Boot/User/stm32f4xx_conf.h
  * @brief   Boot 工程专用的标准外设库配置（T016/V1：Boot 独立工程）
  * @author  DSH
  * @date    2026-12-08
  *
  * 与 Demo/User/stm32f4xx_conf.h 的区别：这里只启用 Boot 真正用到的模块。
  * Boot 只做安全 GPIO、USART1 串口、向量校验与跳转，用到：
  *   - misc.h            NVIC / SysTick 等内核级封装
  *   - stm32f4xx_rcc.h   时钟使能与复位
  *   - stm32f4xx_gpio.h  GPIO 安全电平
  *   - stm32f4xx_usart.h USART1 与 printf 重定向
  * 其余外设头（ADC/TIM/SPI/DMA/FLASH...）Boot 不包含，也就不需要对应 .c。
  *
  * 依赖方向：Boot/StartUp/stm32f4xx.h 在 USE_STDPERIPH_DRIVER 下包含本文件，
  * 本文件只包含 Boot/Drivers/CMSIS/Include 内已复制的四个头，不引用 Demo 侧的
  * User/Drivers/Middlewares。Boot 与 APP 的 conf.h 各自独立，修改互不影响。
  *
  * assert_param：保留原厂开关语义，默认展开为 ((void)0)；需要参数检查时才打开
  * USE_FULL_ASSERT，并在 Boot 侧提供 assert_failed 实现。
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __STM32F4xx_CONF_H
#define __STM32F4xx_CONF_H

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_usart.h"
#include "misc.h" /* High level functions for NVIC and SysTick (add-on to CMSIS functions) */

/* Exported types ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/

/* If an external clock source is used, then the value of the following define
   should be set to the value of the external clock source, else, if no external
   clock is used, keep this define commented */
/*#define I2S_EXTERNAL_CLOCK_VAL   12288000 */ /* Value of the external clock in Hz */


/* Uncomment the line below to expanse the "assert_param" macro in the
   Standard Peripheral Library drivers code */
/* #define USE_FULL_ASSERT    1 */

/* Exported macro ------------------------------------------------------------*/
#ifdef  USE_FULL_ASSERT

/**
  * @brief  The assert_param macro is used for function's parameters check.
  * @param  expr: If expr is false, it calls assert_failed function
  *   which reports the name of the source file and the source
  *   line number of the call that failed.
  *   If expr is true, it returns no value.
  * @retval None
  */
  #define assert_param(expr) ((expr) ? (void)0 : assert_failed((uint8_t *)__FILE__, __LINE__))
/* Exported functions ------------------------------------------------------- */
  void assert_failed(uint8_t* file, uint32_t line);
#else
  #define assert_param(expr) ((void)0)
#endif /* USE_FULL_ASSERT */

#endif /* __STM32F4xx_CONF_H */

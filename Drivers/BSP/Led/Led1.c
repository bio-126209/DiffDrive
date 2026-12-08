/**
  ******************************************************************************
  * @file    Led1.c
  * @brief   板载 DS0 红灯驱动（PF9，低电平点亮）
  * @author  DSH
  * @date    2026-12-08
  *
  * 软件编号 Led1 -> 板上丝印 DS0 -> 红灯 -> PF9。
  * T012/V1：普通 C 模块，本文件自己完成端口时钟、引脚配置与电平读写，
  * 不再经过引脚描述层（Gpio/BoardPins）与操作表分派。
  *
  * 只动自己这一个引脚：
  *   - 写电平用 GPIO_SetBits/GPIO_ResetBits（BSRR 单位），不整端口读改写；
  *   - Toggle 从 IDR 读引脚真实状态再写反相，不依赖“上次写过什么”。
  *
  * 硬件依据：Agent/PROJECT.md 2.3（VCC3.3 -> 510R -> LED -> 引脚，低电平点亮）。
  ******************************************************************************
  */

#include "Led1.h"

#include "stm32f4xx.h"

/* 引脚与电气参数（唯一出现端口/脚号的地方） */
#define LED1_PORT           GPIOF
#define LED1_PIN            GPIO_Pin_9
#define LED1_GPIO_CLK       RCC_AHB1Periph_GPIOF

/* 低电平点亮：动作电平 = 低 */
#define LED1_LEVEL_ON       0U
#define LED1_LEVEL_OFF      1U

/* 私有小工具 -------------------------------------------------------------- */

/* 写物理电平：1 = 高（灭），0 = 低（亮） */
/**
  * @brief  按“点亮逻辑”写 LED1 引脚，内部处理有效电平极性。
  *  
  * @param  high_level  1 = 点亮，0 = 熄灭
  *   
  * @retval 无
  */
static void Led1_WriteLevel(uint8_t high_level)
{
    if (high_level != 0U)
    {
        GPIO_SetBits(LED1_PORT, LED1_PIN);
    }
    else
    {
        GPIO_ResetBits(LED1_PORT, LED1_PIN);
    }
}

/* 读引脚真实电平（IDR）：1 = 高，0 = 低 */
/**
  * @brief  读取 LED1 引脚当前输出电平。
  *  
  * @param  无
  *   
  * @retval 1 = 引脚为高电平；0 = 低电平。
  */
static uint8_t Led1_ReadLevel(void)
{
    return (GPIO_ReadInputDataBit(LED1_PORT, LED1_PIN) != Bit_RESET) ? 1U : 0U;
}

/* 公开接口 ---------------------------------------------------------------- */

/**
  * @brief  把 LED1 引脚配置成推挽输出，并默认熄灭。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Led1_Init(void)
{
    GPIO_InitTypeDef cfg;  /* PF9 输出配置结构：推挽、无上下拉、50MHz */

    RCC_AHB1PeriphClockCmd(LED1_GPIO_CLK, ENABLE);

    /* 先预置“灭”电平再切输出模式，避免初始化瞬间意外点亮 */
    Led1_WriteLevel(LED1_LEVEL_OFF);

    cfg.GPIO_Pin   = LED1_PIN;
    cfg.GPIO_Mode  = GPIO_Mode_OUT;
    cfg.GPIO_OType = GPIO_OType_PP;
    cfg.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    cfg.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LED1_PORT, &cfg);

    Led1_Off();         /* 重复 Init 也保证落到“灭” */
}

/**
  * @brief  点亮 LED1。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Led1_On(void)
{
    Led1_WriteLevel(LED1_LEVEL_ON);
}

/**
  * @brief  熄灭 LED1。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Led1_Off(void)
{
    Led1_WriteLevel(LED1_LEVEL_OFF);
}

/**
  * @brief  翻转 LED1 的当前状态。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Led1_Toggle(void)
{
    uint8_t on = Led1_IsOn();  /* 翻转前的真实状态：1 = 当前亮（由 Led1_IsOn 读 IDR 得到） */

    /* 当前亮 -> 写灭；当前灭 -> 写亮 */
    Led1_WriteLevel((on != 0U) ? LED1_LEVEL_OFF : LED1_LEVEL_ON);
}

/**
  * @brief  按有效电平判据查询 LED1 是否处于点亮状态。
  *  
  * @param  无
  *   
  * @retval 1 = 点亮；0 = 熄灭。
  */
uint8_t Led1_IsOn(void)
{
    /* 低有效：引脚低电平 = 亮 */
    return (Led1_ReadLevel() == LED1_LEVEL_ON) ? 1U : 0U;
}

/************************ (C) COPYRIGHT *****END OF FILE****/

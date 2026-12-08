/**
  ******************************************************************************
  * @file    Led2.c
  * @brief   板载 DS1 绿灯驱动（PF10，低电平点亮）
  * @author  DSH
  * @date    2026-12-08
  *
  * 软件编号 Led2 -> 板上丝印 DS1 -> 绿灯 -> PF10。
  * T012/V1：普通 C 模块，本文件自己完成端口时钟、引脚配置与电平读写，
  * 不再经过引脚描述层（Gpio/BoardPins）与操作表分派。
  *
  * 只动自己这一个引脚；Toggle 从 IDR 读真实电平再写反相。
  *
  * 硬件依据：Agent/PROJECT.md 2.3（VCC3.3 -> 510R -> LED -> 引脚，低电平点亮）。
  ******************************************************************************
  */

#include "Led2.h"

#include "stm32f4xx.h"

/* 引脚与电气参数（唯一出现端口/脚号的地方） */
#define LED2_PORT           GPIOF
#define LED2_PIN            GPIO_Pin_10
#define LED2_GPIO_CLK       RCC_AHB1Periph_GPIOF

/* 低电平点亮：动作电平 = 低 */
#define LED2_LEVEL_ON       0U
#define LED2_LEVEL_OFF      1U

/* 私有小工具 -------------------------------------------------------------- */

/**
  * @brief  按“点亮逻辑”写 LED2 引脚，内部处理有效电平极性。
  *  
  * @param  high_level  1 = 点亮，0 = 熄灭
  *   
  * @retval 无
  */
static void Led2_WriteLevel(uint8_t high_level)
{
    if (high_level != 0U)
    {
        GPIO_SetBits(LED2_PORT, LED2_PIN);
    }
    else
    {
        GPIO_ResetBits(LED2_PORT, LED2_PIN);
    }
}

/**
  * @brief  读取 LED2 引脚当前输出电平。
  *  
  * @param  无
  *   
  * @retval 1 = 引脚为高电平；0 = 低电平。
  */
static uint8_t Led2_ReadLevel(void)
{
    return (GPIO_ReadInputDataBit(LED2_PORT, LED2_PIN) != Bit_RESET) ? 1U : 0U;
}

/* 公开接口 ---------------------------------------------------------------- */

/**
  * @brief  把 LED2 引脚配置成推挽输出，并默认熄灭。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Led2_Init(void)
{
    GPIO_InitTypeDef cfg;  /* PF10 输出配置结构：推挽、无上下拉、50MHz */

    RCC_AHB1PeriphClockCmd(LED2_GPIO_CLK, ENABLE);

    /* 先预置“灭”电平再切输出模式，避免初始化瞬间意外点亮 */
    Led2_WriteLevel(LED2_LEVEL_OFF);

    cfg.GPIO_Pin   = LED2_PIN;
    cfg.GPIO_Mode  = GPIO_Mode_OUT;
    cfg.GPIO_OType = GPIO_OType_PP;
    cfg.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    cfg.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LED2_PORT, &cfg);

    Led2_Off();         /* 重复 Init 也保证落到“灭” */
}

/**
  * @brief  点亮 LED2。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Led2_On(void)
{
    Led2_WriteLevel(LED2_LEVEL_ON);
}

/**
  * @brief  熄灭 LED2。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Led2_Off(void)
{
    Led2_WriteLevel(LED2_LEVEL_OFF);
}

/**
  * @brief  翻转 LED2 的当前状态。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Led2_Toggle(void)
{
    uint8_t on = Led2_IsOn();  /* 翻转前的真实状态：1 = 当前亮（由 Led2_IsOn 读 IDR 得到） */

    Led2_WriteLevel((on != 0U) ? LED2_LEVEL_OFF : LED2_LEVEL_ON);
}

/**
  * @brief  按有效电平判据查询 LED2 是否处于点亮状态。
  *  
  * @param  无
  *   
  * @retval 1 = 点亮；0 = 熄灭。
  */
uint8_t Led2_IsOn(void)
{
    return (Led2_ReadLevel() == LED2_LEVEL_ON) ? 1U : 0U;
}

/************************ (C) COPYRIGHT *****END OF FILE****/

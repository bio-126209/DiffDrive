/**
  ******************************************************************************
  * @file    KeyUp.c
  * @brief   板载 KEY_UP（WK_UP）驱动（PA0，高电平按下，内部下拉）
  * @author  DSH
  * @date    2026-12-08
  *
  * 软硬件对应：板上丝印 KEY_UP / WK_UP -> PA0；按下时该脚被拉高，
  * 松开时靠内部下拉回到低电平，故极性为高有效。
  *
  * 与其他三个按键的区别（T015/V1）：
  *   KEY0(PE4) / KEY1(PE3) / KEY2(PE2) 是低有效、开内部上拉；
  *   本键高有效、开内部下拉。极性写在本文件里，不对外暴露成参数，
  *   避免上层把两套极性混用。
  *
  * 本文件不含任何消抖逻辑与时基：
  *   旧按键模块的 Scan 会调用 Dwt_DelayMs 忙等 20 ms，不适合放进 RTOS 任务；
  *   这里只给即时电平，消抖由 app_MotorCtrl 用 xTaskGetTickCount 的 tick 差完成。
  ******************************************************************************
  */

#include "KeyUp.h"

#include "stm32f4xx.h"

/* 引脚与电气参数（唯一出现端口/脚号的地方） */
#define KEYUP_PORT          GPIOA
#define KEYUP_PIN           GPIO_Pin_0
#define KEYUP_GPIO_CLK      RCC_AHB1Periph_GPIOA

/* 读有效电平：高有效，1 = 按下 */
/**
  * @brief  读取 KEYUP（PA0）电平并换算成逻辑有效值。
  *  
  * @param  无
  *   
  * @retval 1 = 当前为按下（高电平）；0 = 松开。
  */
static uint8_t KeyUp_ReadActive(void)
{
    return (GPIO_ReadInputDataBit(KEYUP_PORT, KEYUP_PIN) == Bit_SET) ? 1U : 0U;
}

/**
  * @brief  把 KEYUP 引脚配置成下拉输入，保证松开时为低电平。
  *  
  * @param  无
  *   
  * @retval 无
  */
void KeyUp_Init(void)
{
    GPIO_InitTypeDef cfg;  /* PA0 输入配置结构：GPIO_Mode_IN + 内部下拉，按下读回高电平 */

    RCC_AHB1PeriphClockCmd(KEYUP_GPIO_CLK, ENABLE);

    cfg.GPIO_Pin   = KEYUP_PIN;
    cfg.GPIO_Mode  = GPIO_Mode_IN;
    cfg.GPIO_OType = GPIO_OType_PP;         /* 输入模式不使用，保持库结构体完整 */
    cfg.GPIO_PuPd  = GPIO_PuPd_DOWN;
    cfg.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(KEYUP_PORT, &cfg);
}

/**
  * @brief  直接读取引脚原始电平，不改任何状态。
  *  
  * @param  无
  *   
  * @retval 1 = 当前为高电平（按下）；0 = 低电平。
  */
uint8_t KeyUp_ReadRaw(void)
{
    /* 纯即时读取：不消抖、不延时、不改任何状态。 */
    return KeyUp_ReadActive();
}

/************************ (C) COPYRIGHT *****END OF FILE****/

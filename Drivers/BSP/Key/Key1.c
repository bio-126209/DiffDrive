/**
  ******************************************************************************
  * @file    Key1.c
  * @brief   板载 KEY1 驱动（PE3，低电平按下，内部上拉）
  * @author  DSH
  * @date    2026-12-08
  *
  * 软硬件对应：板上丝印 KEY1 -> PE3；KEY1 一端接 GND，故开内部上拉、低电平有效。
  * T012/V1：普通 C 模块，端口/脚号/上拉/消抖窗口/已确认状态都在本文件内。
  *
  * 消抖与 DWT 未就绪的处理与 Key0.c 相同：两次复读一致才接受，
  * Dwt_IsReady()==0 时本轮返回 0 且不改状态。
  ******************************************************************************
  */

#include "Key1.h"

#include "stm32f4xx.h"
#include "Dwt.h"

/* 引脚与电气参数（唯一出现端口/脚号的地方） */
#define KEY1_PORT           GPIOE
#define KEY1_PIN            GPIO_Pin_3
#define KEY1_GPIO_CLK       RCC_AHB1Periph_GPIOE

#define KEY1_DEBOUNCE_MS    20U

/* 文件内私有状态：1 = 已确认按住 */
static uint8_t s_key1_pressed = 0U;

/* 读有效电平：低有效，1 = 按下 */
/**
  * @brief  读取 KEY1 引脚电平并换算成逻辑有效值。
  *  
  * @param  无
  *   
  * @retval 1 = 当前为按下（低电平）；0 = 松开。
  */
static uint8_t Key1_ReadActive(void)
{
    return (GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN) == Bit_RESET) ? 1U : 0U;
}

/**
  * @brief  把 KEY1 引脚配置成上拉输入，并清零内部按键状态。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Key1_Init(void)
{
    GPIO_InitTypeDef cfg;  /* PE3 输入配置结构：GPIO_Mode_IN + 内部上拉，按下读回低电平 */

    RCC_AHB1PeriphClockCmd(KEY1_GPIO_CLK, ENABLE);

    cfg.GPIO_Pin   = KEY1_PIN;
    cfg.GPIO_Mode  = GPIO_Mode_IN;
    cfg.GPIO_OType = GPIO_OType_PP;
    cfg.GPIO_PuPd  = GPIO_PuPd_UP;
    cfg.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(KEY1_PORT, &cfg);

    s_key1_pressed = 0U;
}

/**
  * @brief  按固定周期调用一次，对当前电平做去抖并更新按下状态。
  *  
  * @param  无
  *   
  * @retval 1 = 本次确认了一次新的按下；0 = 状态无变化。
  */
uint8_t Key1_Scan(void)
{
    uint8_t level = Key1_ReadActive();  /* 本次读到的有效电平：1 = 按下（低电平） */

    if (level == s_key1_pressed)
    {
        return 0U;
    }

    if (Dwt_IsReady() == 0U)
    {
        return 0U;
    }

    Dwt_DelayMs(KEY1_DEBOUNCE_MS);
    level = Key1_ReadActive();

    if (level == s_key1_pressed)
    {
        return 0U;
    }

    s_key1_pressed = level;
    return (level != 0U) ? 1U : 0U;
}

/**
  * @brief  查询最近一次扫描确认的按下状态。
  *  
  * @param  无
  *   
  * @retval 1 = 处于按下状态；0 = 松开。
  */
uint8_t Key1_IsPressed(void)
{
    return (s_key1_pressed != 0U) ? 1U : 0U;
}

/**
  * @brief  直接读取引脚原始电平，不经去抖、不改内部状态。
  *  
  * @param  无
  *   
  * @retval 1 = 当前为低电平（按下）；0 = 高电平。
  */
uint8_t Key1_ReadRaw(void)
{
    /* 纯即时读取：复用本文件的电平解析，不消抖、不延时、不改 s_key1_pressed。
     * T015/V1 起由 app_MotorCtrl 在自己的任务里做非阻塞消抖，不碰旧 Scan 状态。 */
    return Key1_ReadActive();
}

/************************ (C) COPYRIGHT *****END OF FILE****/

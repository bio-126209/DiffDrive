/**
  ******************************************************************************
  * @file    Key0.c
  * @brief   板载 KEY0 驱动（PE4，低电平按下，内部上拉）
  * @author  DSH
  * @date    2026-12-08
  *
  * 软硬件对应：板上丝印 KEY0 -> PE4；KEY0 一端接 GND，故开内部上拉、低电平有效。
  * T012/V1：普通 C 模块，端口/脚号/上拉/消抖窗口/已确认状态都在本文件内，
  * 不再经过引脚描述层（Gpio/BoardPins）与操作表分派。
  *
  * 消抖：检测到候选变化后等待 20 ms 再复读同一脚，两次一致才接受。
  * 时基：使用 SYSTEM 的 DWT 延时；若 DWT 尚未初始化（Dwt_IsReady()==0），
  *       本轮不产生事件、也不改动已确认状态（不猜测、不死等）。
  ******************************************************************************
  */

#include "Key0.h"

#include "stm32f4xx.h"
#include "Dwt.h"

/* 引脚与电气参数（唯一出现端口/脚号的地方） */
#define KEY0_PORT           GPIOE
#define KEY0_PIN            GPIO_Pin_4
#define KEY0_GPIO_CLK       RCC_AHB1Periph_GPIOE

/* 具名消抖窗口：候选电平稳定这么久才被接受 */
#define KEY0_DEBOUNCE_MS    20U

/* 文件内私有状态：1 = 已确认按住 */
static uint8_t s_key0_pressed = 0U;

/* 读有效电平：低有效，1 = 按下 */
/**
  * @brief  读取 KEY0 引脚电平并换算成逻辑有效值。
  *  
  * @param  无
  *   
  * @retval 1 = 当前为按下（低电平）；0 = 松开。
  */
static uint8_t Key0_ReadActive(void)
{
    return (GPIO_ReadInputDataBit(KEY0_PORT, KEY0_PIN) == Bit_RESET) ? 1U : 0U;
}

/**
  * @brief  把 KEY0 引脚配置成上拉输入，并清零内部按键状态。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Key0_Init(void)
{
    GPIO_InitTypeDef cfg;  /* PE4 输入配置结构：GPIO_Mode_IN + 内部上拉，按下读回低电平 */

    RCC_AHB1PeriphClockCmd(KEY0_GPIO_CLK, ENABLE);

    cfg.GPIO_Pin   = KEY0_PIN;
    cfg.GPIO_Mode  = GPIO_Mode_IN;
    cfg.GPIO_OType = GPIO_OType_PP;         /* 输入模式不使用，保持库结构体完整 */
    cfg.GPIO_PuPd  = GPIO_PuPd_UP;
    cfg.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(KEY0_PORT, &cfg);

    /* 上电时可能已经按住：状态置“松开”，让第一次 Scan 把这次按下当作新事件。 */
    s_key0_pressed = 0U;
}

/**
  * @brief  按固定周期调用一次，对当前电平做去抖并更新按下状态。
  *  
  * @param  无
  *   
  * @retval 1 = 本次确认了一次新的按下；0 = 状态无变化。
  */
uint8_t Key0_Scan(void)
{
    uint8_t level = Key0_ReadActive();  /* 本次读到的有效电平：1 = 按下（低电平） */

    if (level == s_key0_pressed)
    {
        return 0U;                          /* 与已确认状态一致：快速返回，不延时 */
    }

    if (Dwt_IsReady() == 0U)
    {
        return 0U;                          /* 无时基：不做消抖确认，不产生事件 */
    }

    Dwt_DelayMs(KEY0_DEBOUNCE_MS);          /* 每次调用最多一次消抖等待 */
    level = Key0_ReadActive();

    if (level == s_key0_pressed)
    {
        return 0U;                          /* 抖动回原电平，丢弃这次候选变化 */
    }

    s_key0_pressed = level;
    return (level != 0U) ? 1U : 0U;         /* 只有“按下”确认才产生事件；松开只重新放行 */
}

/**
  * @brief  查询最近一次扫描确认的按下状态。
  *  
  * @param  无
  *   
  * @retval 1 = 处于按下状态；0 = 松开。
  */
uint8_t Key0_IsPressed(void)
{
    return (s_key0_pressed != 0U) ? 1U : 0U;
}

/**
  * @brief  直接读取引脚原始电平，不经去抖、不改内部状态。
  *  
  * @param  无
  *   
  * @retval 1 = 当前为低电平（按下）；0 = 高电平。
  */
uint8_t Key0_ReadRaw(void)
{
    /* 纯即时读取：复用本文件的电平解析，不消抖、不延时、不改 s_key0_pressed。
     * T015/V1 起由 app_MotorCtrl 在自己的任务里做非阻塞消抖，不碰旧 Scan 状态。 */
    return Key0_ReadActive();
}

/************************ (C) COPYRIGHT *****END OF FILE****/

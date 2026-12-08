/**
  ******************************************************************************
  * @file    Led2.h
  * @brief   板载 DS1 绿灯接口（PF10，低电平点亮）
  * @author  DSH
  * @date    2026-12-08
  *
  * 软件编号 Led2 -> 板上丝印 DS1 -> 绿灯 -> PF10。
  * T012/V1 起为普通 C 模块：端口、引脚、时钟、有效电平与寄存器操作全部在
  * Led2.c 内，头文件只给函数声明。
  *
  * 硬件依据：Agent/PROJECT.md 2.3（VCC3.3 -> 510R -> LED -> 引脚，低电平点亮）。
  ******************************************************************************
  */

#ifndef __LED2_H
#define __LED2_H

#ifdef __cplusplus
 extern "C" {
#endif

#include <stdint.h>

/* 前置条件：调用 Led2_On/Off/Toggle 之前必须先调用 Led2_Init()。 */

void    Led2_Init(void);        /* 时钟 + PF10 推挽输出；完成后 DS1 熄灭，可重复调用 */
void    Led2_On(void);          /* 点亮 DS1（输出低电平）；连续调用保持点亮 */
void    Led2_Off(void);         /* 熄灭 DS1（输出高电平）；连续调用保持熄灭 */
void    Led2_Toggle(void);      /* 翻转 DS1（读回引脚真实电平再写反相）；两次复原 */
uint8_t Led2_IsOn(void);        /* 1 = 当前点亮（读 IDR），不改变引脚状态 */

#ifdef __cplusplus
}
#endif

#endif /* __LED2_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

/**
  ******************************************************************************
  * @file    Key1.h
  * @brief   板载 KEY1 接口（PE3，低电平按下，内部上拉）
  * @author  DSH
  * @date    2026-12-08
  *
  * 软硬件对应：板上丝印 KEY1 -> PE3；KEY1 一端接 GND，故开内部上拉、低电平有效。
  * T012/V1 起为普通 C 模块：端口/脚号/上拉/消抖窗口/已确认状态全部在 Key1.c。
  *
  * 事件契约与 KEY0 相同：Scan 只在“刚确认新按下”时返回 1，长按不连发，
  * 每次最多一次 20 ms 消抖等待，不阻塞等松手。
  ******************************************************************************
  */

#ifndef __KEY1_H
#define __KEY1_H

#ifdef __cplusplus
 extern "C" {
#endif

#include <stdint.h>

void    Key1_Init(void);        /* 配置 PE3 为输入 + 内部上拉，状态置“未按下” */
uint8_t Key1_Scan(void);        /* 1 = 刚确认了一次新的按下；0 = 本轮无新事件 */
uint8_t Key1_IsPressed(void);   /* 当前已确认状态，不消抖、不产生事件 */

/* 即时原始有效电平：1 = 按下（PE3 低），0 = 松开。
 * 不消抖、不延时、不依赖 DWT，也不读写 Scan 的已确认状态；
 * 供 T015/V1 的 app_MotorCtrl 在自己的 RTOS 任务里做非阻塞消抖。 */
uint8_t Key1_ReadRaw(void);

#ifdef __cplusplus
}
#endif

#endif /* __KEY1_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

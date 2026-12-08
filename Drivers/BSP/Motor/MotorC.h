/**
  ******************************************************************************
  * @file    MotorC.h
  * @brief   D24A Motor-C 单路开环电机接口（TIM10_CH1 PWM + 方向 + STBY）
  * @author  DSH
  * @date    2026-12-08
  *
  * 软件编号 MotorC -> 驱动板 Motor-C 通道；MCU 侧只剩 4 根控制线：
  *     PF6  TIM10_CH1(AF3) -> PWMC   硬件 PWM 调速
  *     PC10                -> CIN1   方向 1
  *     PC11                -> CIN2   方向 2
  *     PD7                 -> STBY   驱动使能（低 = 待机/高阻）
  *
  * T012/V1 起为普通 C 模块：端口、引脚、定时器、方向映射与安全顺序全部在
  * MotorC.c，头文件只给函数声明。
  ******************************************************************************
  */

#ifndef __MOTORC_H
#define __MOTORC_H

#ifdef __cplusplus
 extern "C" {
#endif

#include <stdint.h>

/* 配置 Motor-C 的 GPIO 与 TIM10，返回时处于停止态：
 * STBY 低、CIN1/CIN2 低、CCR1=0，不产生启动脉冲。可重复调用并回到停止。 */
void    MotorC_Init(void);

/* 只做"电气静止"，不初始化 TIM10、不开 PWM：
 * PD7(STBY) 低、PC10/PC11(CIN1/CIN2) 低、PF6(PWM) 普通推挽输出低。
 * 用于暂不接电机的场景（例如先单测双灯任务）：三个控制脚都被钉在安全电平，
 * 驱动不会因为引脚悬空而误使能；此时 MotorC_SetDuty() 不写寄存器（PWM 未就绪）。 */
void    MotorC_SafeOff(void);

/* 有符号占空比命令，单位 %：
 *     正值 = 正转（CIN1 高 / CIN2 低），负值 = 反转，0 = 停止（STBY 低，惯性滑行）
 * 超过 ±100 饱和；换向须先经 0。 */
void    MotorC_SetDuty(int16_t duty_percent);

/* 最近一次生效的占空比（%，已限幅），供诊断/上位机读取。 */
int16_t MotorC_GetDuty(void);

#ifdef __cplusplus
}
#endif

#endif /* __MOTORC_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

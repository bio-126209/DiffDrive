/**
  ******************************************************************************
  * @file    Motor.h
  * @brief   D24A B/C 双路开环电机接口（共享 TIM9 双通道 PWM + 独立方向 + 共享 STBY）
  * @author  DSH
  * @date    2026-12-08
  *
  * 硬件依据：Agent/PROJECT.md D.5.12（T014/V1）。MCU 侧共 7 根控制线：
  *     PE5  TIM9_CH1(AF3) -> PWMB    B 路硬件 PWM（10 kHz）
  *     PE6  TIM9_CH2(AF3) -> PWMC    C 路硬件 PWM（10 kHz，与 B 同频）
  *     PG6                -> BIN1    B 方向 1
  *     PG7                -> BIN2    B 方向 2
  *     PC10               -> CIN1    C 方向 1
  *     PC11               -> CIN2    C 方向 2
  *     PD7                -> STBY    两路共用的驱动使能（低 = 待机/高阻）
  *   原 Motor-C 的 PF6/TIM10 已释放，不再作电机 PWM。
  *
  * 定位
  * ----
  *   普通 C 模块：一个 .c 管住「共享资源」（TIM9 时基、STBY）与「两路独立状态」
  *   （方向脚、占空比），公开 Motor_*（共享）与 MotorB_* / MotorC_*（单路）。
  *   不做按键策略、不做编码器、不做 PID、不做加减速斜坡、不建任务、不打印、
  *   不延时。端口、脚号、定时器与寄存器配置全部留在 Motor.c。
  *
  * 初始化与使能分离
  * ----
  *   Motor_Init() 只把硬件带到「可工作但不输出」的状态：STBY 低、两路 CCR=0、
  *   四个方向脚低，并建好 10 kHz 时基。使能是独立动作 Motor_Enable()（拉高 STBY），
  *   由使用者在需要输出前显式调用；本模块不会在设置占空比时自动使能。
  *   未初始化（Motor_Init 未调用）或未使能时，非零占空比被拒绝并返回状态码。
  *
  * 单路边界（B/C 互不影响）
  * ----
  *   MotorB_* 只写 PG6/PG7 与 CCR1；MotorC_* 只写 PC10/PC11 与 CCR2。
  *   单路设置或单路停机【不拉低共享 STBY】、不改另一通道的 CCR/方向/占空比缓存。
  *   只有 Motor_Disable()、Motor_AllOff() 与故障路径才统一拉低 STBY 并清两路输出。
  *
  * 生效时机（不重置定时器、不手动强发更新事件）
  * ----
  *   TIM9 的 CH1/CH2 都开了输出比较预装载（OCxPE），ARR 也开了预装载。写 CCRx
  *   先落到预装载寄存器，在计数器的下一个更新事件（UEV）随硬件搬进活动寄存器，
  *   因此新占空比在【≤1 个 PWM 周期（100 us @10 kHz）】内生效，两路互不干扰，
  *   也不需要 TIM_GenerateEvent()。整个运行期不再调用 TIM_TimeBaseInit / TIM_Cmd，
  *   不会复位计数器或打断另一路。初始化里的一次 Update 事件只用于把 PSC/ARR/CCR=0
  *   从预装载提交到活动寄存器。
  *
  * 换向与安全顺序
  * ----
  *   单路反向前必须先经过零：上一次非零值的符号与新值相反时直接拒绝（返回
  *   MOTOR_ST_REVERSE，保留原输出），不做阻塞延时、不加斜坡。停止即占空比 0：
  *   CCR=0 且该路两个方向脚都拉低（待机滑行，TB6612 输入全低为停止）。
  *   共享 STBY 的电位由 Motor_Enable/Motor_Disable 决定，单路操作从不改变它。
  *
  * 并发模型
  * ----
  *   非线程安全：多个任务/中断同时调用同一入口（或故障路径抢用 AllOff）由调用方
  *   在自己的临界区里串行化。本模块不加锁、不关中断、不依赖 RTOS。
  ******************************************************************************
  */

#ifndef __MOTOR_H
#define __MOTOR_H

#ifdef __cplusplus
 extern "C" {
#endif

#include <stdint.h>

/* 单路设置有符号占空比的返回状态 */
typedef enum
{
    MOTOR_ST_OK = 0,     /* 命令已接受（越界值已限幅到 ±100） */
    MOTOR_ST_NOT_READY,  /* 未调用 Motor_Init，TIM9/PWM 未配置：拒绝非零输出 */
    MOTOR_ST_DISABLED,   /* 已初始化但未显式使能（STBY 低）：拒绝非零输出 */
    MOTOR_ST_REVERSE     /* 未经过零直接正负反转：拒绝，原输出保持不变 */
} Motor_Status_t;

/**
  * @brief  配置 STBY、四个方向脚与 TIM9 双通道 PWM，返回时处于停止态：
  *         STBY 低、CCR1/CCR2 = 0、四个方向脚低，不产生启动脉冲。
  * @note   可重复调用（每次都回到停止且取消使能）；不自动使能。
  */
void           Motor_Init(void);

/**
  * @brief  安全关断：只把 7 根控制脚钉在安全电平（全部推挽输出低），
  *         不初始化 TIM9、不产生 PWM；若 TIM9 已在运行则先停计数器。
  * @note   用于「不接电机/只测双灯」与故障路径：任何时刻调用都安全，
  *         调用后 Motor_IsReady() 返回 0，后续非零占空比被拒绝。
  */
void           Motor_SafeOff(void);

/**
  * @brief  显式使能：拉高共享 STBY，允许两路输出。
  * @retval 1 = 已使能；0 = 未初始化，拒绝使能（STBY 保持低）
  * @note   只动 STBY，不改 CCR/方向/占空比缓存。
  */
uint8_t        Motor_Enable(void);

/**
  * @brief  禁用：拉低共享 STBY，并把两路 CCR 清 0、四个方向脚拉低、占空比缓存清零。
  * @note   这是「两路一起停」的唯一入口之一（另一个是 Motor_AllOff）。
  */
void           Motor_Disable(void);

/**
  * @brief  全停：禁用 + 清两路输出，用于故障/收尾。
  * @note   初始化前后都可安全调用；未初始化时等价于 Motor_SafeOff()。
  */
void           Motor_AllOff(void);

/* 1 = TIM9/PWM 已由 Motor_Init 配好；0 = 尚未初始化或已被 SafeOff/AllOff 关断 */
uint8_t        Motor_IsReady(void);

/* 1 = 显式使能且初始化有效；0 = 输出被拒绝 */
uint8_t        Motor_IsEnabled(void);

/**
  * @brief  B 路设置有符号占空比。
  * @param[in] duty_percent  -100..+100（%），正 = 正转（BIN1 高 / BIN2 低），负 = 反转；
  *                       越界限幅，0 = 该路停止（不动 STBY、不动 C 路）。
  * @retval MOTOR_ST_OK / MOTOR_ST_NOT_READY / MOTOR_ST_DISABLED / MOTOR_ST_REVERSE
  */
Motor_Status_t MotorB_SetDuty(int16_t duty_percent);

/* B 路停止（等价 MotorB_SetDuty(0)），返回状态同上；不影响 C 路与 STBY */
Motor_Status_t MotorB_Stop(void);

/* B 路最近一次生效的占空比（%，已限幅；停止/未使能/未初始化时为 0） */
int16_t        MotorB_GetDuty(void);

/* C 路接口与 B 路一一对应：CIN1/CIN2 + CCR2，不触碰 B 路与 STBY */
Motor_Status_t MotorC_SetDuty(int16_t duty_percent);
Motor_Status_t MotorC_Stop(void);
int16_t        MotorC_GetDuty(void);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

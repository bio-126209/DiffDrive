/**
  ******************************************************************************
  * @file    app_Bsp.c
  * @brief   板级初始化聚合：B/C 两路电机停机 + 两颗 LED 熄灭，并提供全板关断
  * @author  DSH
  * @date    2026-12-08
  *
  * 顺序与理由：
  *   1) Motor_Init() / Motor_SafeOff() —— 先把两路电机带到停机态：
  *                        共享 STBY 低、B 路 PG6/PG7 与 PE5 低、C 路 PC10/PC11 与
  *                        PE6 低、两路 CCR=0。电机是唯一会"动"的执行器，放在最前面，
  *                        避免上电瞬间在执行器状态未知的情况下继续做别的初始化。
  *   2) Key0/Key1/Key2/KeyUp_Init() —— 仅当 APP_BSP_MOTOR_ENABLE != 0（电机测试轮）
  *                        配置四个按键输入：KEY0(PE4)/KEY1(PE3)/KEY2(PE2) 上拉低有效，
  *                        KEY_UP(PA0) 下拉高有效。宏为 0 时完全不碰按键引脚。
  *   3) Led1_Init()    —— PF9 / DS0 红灯，推挽输出，返回时熄灭。
  *   4) Led2_Init()    —— PF10 / DS1 绿灯，推挽输出，返回时熄灭。
  *                        两灯初始化后即灭，是 4.1 E.3 的"上电复位先两灯灭"。
  *
  * 本文件只做"聚合"：不碰寄存器，不代替驱动做配置，也不持有业务状态。
  * 调用点走各驱动的公开函数（T014/V1 普通 C：Led1_* / Led2_* / MotorB_* / MotorC_*；
  * T015/V1 追加 Key0_* / Key1_* / Key2_* / KeyUp_*），引脚映射与寄存器配置留在各自的 .c。
  *
  * 不在此处做的事（都有明确归属）：
  *   NVIC_PriorityGroup_4  -> main（FreeRTOS 与后续外设中断的公共前提，必须在任何
  *                            NVIC_Init 之前设，属内核级而非板级外设）
  *   USART1 / UART5        -> 各自驱动，本入口不启用
  *   DWT / SysTick 时基     -> main.h 的 delay_init()，RTOS 入口下不使用
  *   任务创建 / 调度器       -> APP.c 与 app_Tasks.c / main
  *   编码器采集 / PID 计算   -> 驱动与算法各自就绪后由上层决定，本入口不启动
  ******************************************************************************
  */

#include "app_Bsp.h"

#include <stdint.h>             /* uint8_t（不依赖驱动头文件的间接包含） */

#include "Motor.h"
#include "Key0.h"
#include "Key1.h"
#include "Key2.h"
#include "KeyUp.h"
#include "Led1.h"
#include "Led2.h"

/* 两灯是否已初始化完成。故障路径可能在内核启动早期触发，
 * 未初始化时不写 GPIO，避免依赖尚未使能的外设时钟。 */
static uint8_t s_led_ready = 0U;  /* 两灯是否已初始化：0 = 时钟/引脚还没配，故障路径不要写 GPIO */

/**
  * @brief  板级初始化总入口：按开关初始化电机与按键、LED，并标记 LED 可用。
  *  
  * @param  无
  *   
  * @retval 无
  */
void App_Bsp_Init(void)
{
#if (APP_TIMING_TEST_ENABLE != 0)
    /* T024/V1 隔离测试：只把电机钉在停机态，不初始化 TIM9、不配按键。
     * Motor_SafeOff() 只开 GPIO 时钟：STBY(PD7) 低、B 路 PG6/PG7、C 路 PC10/PC11、
     * 两路 PWM(PE5/PE6) 全部推挽输出低，等于把功率级输入钉死为 0；
     * 定时器与计数器都不启动，不产生任何 PWM。 */
    Motor_SafeOff();
#elif (APP_BSP_MOTOR_ENABLE != 0)
    Motor_Init();           /* 电机测试轮：TIM9 就绪但 STBY 低、两路 CCR=0（仍需 Motor_Enable 才输出） */
    Key0_Init();            /* 测试用四键：只配输入，不消抖、不启动任何事件源 */
    Key1_Init();
    Key2_Init();
    KeyUp_Init();
#else
    Motor_SafeOff();        /* 单测双灯：只把两路电机的控制脚钉在低电平，不开 TIM9/PWM，也不碰按键 */
#endif
    Led1_Init();            /* DS0 红灯 PF9：配置后熄灭 */
    Led2_Init();            /* DS1 绿灯 PF10：配置后熄灭 */

    s_led_ready = 1U;
}

/**
  * @brief  故障安全关断：停全部电机输出并熄灭 LED，可在初始化前后安全调用。
  *  
  * @param  无
  *   
  * @retval 无
  */
void App_Bsp_SafeOff(void)
{
    /* 电机优先：先撤掉使能与两路输出，再灭灯。Motor_AllOff() 内部按就绪状态
     * 分派（已初始化 -> 拉低 STBY + 清两路 CCR/方向；未初始化 -> 重新钉住安全
     * 电平），所以 App_Bsp_Init() 之前调用也是安全的。 */
    Motor_AllOff();
    App_Bsp_LedsOff();
}

/**
  * @brief  熄灭两颗 LED；LED 尚未初始化时直接返回。
  *  
  * @param  无
  *   
  * @retval 无
  */
void App_Bsp_LedsOff(void)
{
    if (s_led_ready != 0U)
    {
        Led1_Off();
        Led2_Off();
    }
}

/************************ (C) COPYRIGHT *****END OF FILE****/

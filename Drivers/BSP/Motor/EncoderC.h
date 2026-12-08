/**
  ******************************************************************************
  * @file    EncoderC.h
  * @brief   C 路增量编码器接口（TIM3 编码器模式 TI12，四倍频）
  * @author  DSH
  * @date    2026-12-08
  *
  * 硬件依据：Agent/PROJECT.md D.5.12（T014/V1，目标接线，未上板验证）。
  *     B3A(E3A) / J6.10 -> PB4 / P9.6  TIM3_CH1，AF2
  *     B3B(E3B) / J6.12 -> PB5 / P9.5  TIM3_CH2，AF2
  *   PB4/PB5 与板载 SPI Flash 共用：驱动先把 F_CS(PB14) 输出高再配输入，
  *   不初始化 SPI Flash、不访问 Flash 内容。
  *
  * 定位
  * ----
  *   T020/V1 覆盖原旧 EncoderC 历史接口（旧版为 500 ms 固定窗口），
  *   本轮以原 D 路实现（EncoderD.c）改名迁移，仍是普通 C 模块：
  *   引脚、定时器、计数参数、CPR 推导、方向修正与采样基准全部在 EncoderC.c。
  *   C 路与 B 路（EncoderB.c）各自持有计数基准与测速状态，互不共享。
  *
  * 时间基准与初始化职责
  * ----
  *   时基复用 DWT->CYCCNT（32 位，@168 MHz 约 25.6 s 回绕），不新增 SysTick
  *   时基、不占中断、不建任务。调用方须先 Dwt_Init()；EncoderC_Init() 只用
  *   Dwt_IsReady()/Dwt_GetCycles() 读计数，不初始化 DWT。DWT 未就绪时不产生
  *   样本（返回 0），就绪后的第一次调用只建基准。
  *   回绕安全：区间长度一律用无符号周期差计算；超过 ENCODERC_RESYNC_US 的
  *   断档（调试停机、串口阻塞等）判无效并重建基准，不把绕回当转速。
  *
  * 采样语义
  * ----
  *   调用间隔就是采样窗口，不再有固定 500 ms 门槛：窗口只需 >= 1 ms
  *   （ENCODERC_MIN_WINDOW_US），因此 10 ms / 20 ms 的周期调用都可用，
  *   转速按实际窗口周期数归一化（见 .c 的换算说明）。
  *   返回 1 = 本次为有效样本，*out 已填好；delta_count 可以为 0，表示
  *   有效零速（与「无效样本」用返回值区分）。
  *   返回 0 = 无有效样本：NULL、DWT 未就绪、窗口未到、断档重同步、
  *   16 位半量程歧义。此时 *out 不被修改。
  *   约束：调用周期 × 最大转速必须保证每次位移绝对值 < 32768 count
  *   （半量程），否则方向歧义、样本判无效。
  ******************************************************************************
  */

#ifndef __ENCODERC_H
#define __ENCODERC_H

#ifdef __cplusplus
 extern "C" {
#endif

#include <stdint.h>

/* 标定参数（唯一来源在这里；推导与用法在 EncoderC.c）。
 * CPR 沿用旧电机手转实测的 1364 count/输出轴圈，仅作【暂定参考】：
 * C 路新电机尚未标定，不宣称已通过，也不套宣传减速比反推 1320。 */
#define ENCODERC_CPR            1364UL   /* 每输出轴一圈的计数（待实测复核） */
#define ENCODERC_SIGN           1        /* 方向修正，仅 +1 / -1（正转计数递增为正） */
#define ENCODERC_MIN_WINDOW_US  1000UL   /* 最小有效窗口 1 ms，兼容 10/20 ms 采样 */

/* 一次有效采样结果（只有返回 1 时字段才有效） */
typedef struct
{
    int32_t  raw_count;      /* 采样瞬间计数器原始值（0..65535） */
    int32_t  delta_count;    /* 相对上次有效采样的有符号增量（已乘方向修正） */
    uint32_t elapsed_us;     /* 本次窗口的实际时长，单位 us */
    int32_t  rpm_x10;        /* 输出轴转速 ×10（600 表示 60.0 RPM），已按实际窗口归一化 */
} EncoderC_Data_t;

/* 配置 PB14 片选高、PB4/PB5 复用与 TIM3 编码器模式，清零计数器并建立
 * 时间/计数基准。须先 Dwt_Init()（未就绪时基准延后到首次 ReadSpeed 重建）。 */
void    EncoderC_Init(void);

/* 轮询采样：窗口到期且样本有效时填写 *out 并返回 1；否则返回 0（*out 不动）。 */
uint8_t EncoderC_ReadSpeed(EncoderC_Data_t *out);

#ifdef __cplusplus
}
#endif

#endif /* __ENCODERC_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

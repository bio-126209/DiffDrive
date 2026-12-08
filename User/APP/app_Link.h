/**
  ******************************************************************************
  * @file    app_Link.h
  * @brief   上位机链路协议层（BM V1）：帧解析、指令分发、ACK、FEEDBACK
  * @author  DSH
  * @date    2026-12-08
  *
  * @note    协议正文见 联调.md 第 6781-6899 行。本层职责边界：
  *          - 只做协议与状态机，不做 PWM/PI，不碰电机寄存器；
  *          - 目标速度通过 Link_TakeTarget() 交给电机任务，由电机任务决定
  *            何时真正输出（本层不直接写占空比）；
  *          - 不做里程计位姿积分（V1 反馈里没有 x/y/θ，交上位机）。
  *
  *          线程模型：
  *          - Link_Task（优先级 5，10 ms）：搬 FIFO、解析、分发、发 ACK/反馈；
  *          - Link_OnControlTick（电机任务，优先级 4，10 ms）：超时判定、
  *            零速判据、目标斜坡、把目标交给电机任务；
  *          - 两者用 PRIMASK/taskENTER_CRITICAL 保护共享状态，临界区都很短。
  *
  *          硬约束落点：
  *          ①帧边界由 LEN 计算，0D 0A 只在 LEN 算出的偏移上校验 -> Link_ParseStep；
  *          ②CRC16/CCITT-FALSE，自测向量写在本文件实现里 -> Link_Crc16；
  *          ③500 ms 从字节到达时刻算 -> 使用 Usart2 记录的 CYCCNT；
  *          ⑤逐字段编解码 -> RdU16/RdU32/RdU64/Wr*，绝不强转结构体；
  *          ⑥旧 SESSION 的 SET_VEL 回 BAD_SESSION，STOP/ESTOP 不受 SESSION 约束；
  *          ⑦零速判据用编码器计数连续无变化 -> Link_UpdateZeroSpeed。
  ******************************************************************************
  */

#ifndef __APP_LINK_H
#define __APP_LINK_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#include "app_LinkCfg.h"

/* --------------------------------------------------------------------------- */
/* 对外可观察量（只读；Watch 可直接展开）                                        */
/* --------------------------------------------------------------------------- */

/**
  * @brief  链路运行统计
  * @note   全部是单调计数，便于看"哪类错误在涨"。
  */
typedef struct
{
    uint32_t rx_frames;         /* 收到的完整且校验通过的帧 */
    uint32_t rx_drop_len;       /* LEN 超限被丢的候选帧 */
    uint32_t rx_drop_crc;       /* CRC 错 */
    uint32_t rx_drop_tail;      /* 0D 0A 错 */
    uint32_t rx_drop_ver;       /* VER 不是 1 */
    uint32_t rx_resync;         /* 重新找帧头次数（噪声/坏帧） */
    uint32_t rx_gap_timeout;    /* 半帧拼接超时 */
    uint32_t rx_unknown_type;   /* 未知 TYPE */
    uint32_t cmd_arm;           /* 收到 ARM 条数 */
    uint32_t cmd_set_vel;       /* 收到 SET_VEL 条数 */
    uint32_t cmd_stop;          /* 收到 STOP 条数 */
    uint32_t cmd_estop;         /* 收到 SOFT_ESTOP 条数 */
    uint32_t cmd_clear;         /* 收到 CLEAR_FAULT 条数 */
    uint32_t cmd_query;         /* 收到 QUERY 条数 */
    uint32_t rej_session;       /* 因令牌不符被拒（含旧 SESSION） */
    uint32_t rej_seq;           /* 因序号重复/倒退被拒 */
    uint32_t rej_value;         /* 因长度/越界被拒 */
    uint32_t rej_state;         /* 因状态不允许被拒 */
    uint32_t ack_sent;
    uint32_t feedback_sent;
    uint32_t tx_drop;           /* 发送槽满被拒 */
    uint32_t timeout_trip;      /* 500 ms 到期撤权次数 */
    uint32_t session_roll;      /* 令牌更新次数 */
} Link_Stats_t;

extern Link_Stats_t g_app_link_stats;

/* --------------------------------------------------------------------------- */
/* 生命周期                                                                     */
/* --------------------------------------------------------------------------- */

/**
  * @brief  初始化链路：CRC 自测、USART2、FIFO 与状态机，并创建 Link 任务。
  * @retval 无
  * @note   必须在 APP 任务创建阶段调用一次（Dwt_Init 已由电机任务/系统完成；
  *         若未完成，本函数会补一次，Dwt_Init 是幂等的）。
  */
void     Link_Init(void);

/**
  * @brief  链路任务主体（由 Link_Init 创建，周期 10 ms，优先级 5）。
  * @param[in] arg  FreeRTOS 任务参数，未使用
  * @retval 无（不返回）
  */
void     Link_Task(void *arg);

/**
  * @brief  控制拍钩子：由电机任务每 10 ms 调用一次。
  * @retval 无
  * @note   做四件事：采样编码器原始计数与零速判据、500 ms 到期判定、
  *         目标斜坡、把目标发布给电机任务。不解析帧、不做串口 IO。
  */
void     Link_OnControlTick(void);

/**
  * @brief  取当前应下发给电机的目标转速（RPM）。
  * @param[out] left_rpm   输出：左轮目标（RPM）；可为 NULL
  * @param[out] right_rpm  输出：右轮目标（RPM）；可为 NULL
  * @retval 1 = 目标自上次调用后发生变化，需要重新下发给电机；
  *         0 = 无变化（调用方可以不重复设置）
  * @note   只在电机任务（Link_OnControlTick 的调用者）里用。
  *         非 REMOTE 状态下这里给出的是 0。
  */
uint8_t  Link_TakeTarget(int32_t *left_rpm, int32_t *right_rpm);

/* --------------------------------------------------------------------------- */
/* 只读查询                                                                     */
/* --------------------------------------------------------------------------- */

/**
  * @brief  取当前链路状态（LINK_ST_*）。
  * @retval 状态值
  */
uint8_t  Link_GetState(void);

/**
  * @brief  取当前故障位（LINK_FAULT_* 的组合）。
  * @retval 故障位
  */
uint32_t Link_GetFaultBits(void);

/**
  * @brief  取当前会话令牌（64 位，非 0）。
  * @retval 令牌
  */
uint64_t Link_GetSession(void);

/**
  * @brief  CRC 自测结果：在 Link_Init 里跑一次 "123456789" -> 0x29B1。
  * @retval 1 = 通过；0 = 不通过（此时链路拒绝 ARM）
  */
uint8_t  Link_SelfTestOk(void);

/**
  * @brief  计算 CRC16/CCITT-FALSE（poly 0x1021, init 0xFFFF, refin/refout=false,
  *         xorout 0）。导出给自测与上位机对拍用。
  * @param[in] data  数据首地址
  * @param[in] len   长度
  * @retval CRC 值
  */
uint16_t Link_Crc16(const uint8_t *data, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* __APP_LINK_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

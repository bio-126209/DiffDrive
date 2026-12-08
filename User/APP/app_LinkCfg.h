/**
  ******************************************************************************
  * @file    app_LinkCfg.h
  * @brief   USART2 底盘控制链路（BM V1）常量集中定义
  * @author  DSH
  * @date    2026-12-08
  *
  * @note    协议正文见 联调.md 第 6781-6899 行（BM 附录），本文件只放常量，
  *          不放逻辑、不放代码。改协议参数只改这里。
  *
  *          分类：链路参数 / 缓冲 / 超时 / 限值 / 标定占位 / 状态与故障位 /
  *          任务参数。凡是"要现场标定"的量都留占位并单独标注 TODO。
  ******************************************************************************
  */

#ifndef __APP_LINKCFG_H
#define __APP_LINKCFG_H

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * 1. 开关
 * ========================================================================== */

/* 1 = 编译并启用整条链路；0 = 全部退化为空实现（Usart2 不初始化、任务不建、
 *     Link_OnControlTick 立即返回），用于临时排除链表对 10 ms 控制拍的影响。 */
#define LINK_ENABLE                         1

/* ==========================================================================
 * 2. 协议常量（BM.3）
 * ========================================================================== */

#define LINK_VER                            1U      /* 协议版本 */
#define LINK_HEAD0                          0xAAU
#define LINK_HEAD1                          0x55U
#define LINK_TAIL0                          0x0DU   /* CR */
#define LINK_TAIL1                          0x0AU   /* LF */

#define LINK_TYPE_ARM                       0x01U
#define LINK_TYPE_SET_VEL                   0x02U
#define LINK_TYPE_DISARM_STOP               0x03U
#define LINK_TYPE_SOFT_ESTOP                0x04U
#define LINK_TYPE_CLEAR_FAULT               0x05U
#define LINK_TYPE_QUERY                     0x06U
#define LINK_TYPE_ACK                       0x81U
#define LINK_TYPE_FEEDBACK                  0x82U

/* ACK 结果码（BM.4） */
#define LINK_RES_OK                         0U
#define LINK_RES_BAD_STATE                  1U
#define LINK_RES_BAD_SESSION                2U
#define LINK_RES_STALE_SEQ                  3U
#define LINK_RES_BAD_VALUE                  4U
#define LINK_RES_NOT_READY                  5U
#define LINK_RES_BUSY                       6U

#define LINK_VALUE_MAX                      64U     /* LEN 上限 */
#define LINK_FRAME_MAX                      (22U + LINK_VALUE_MAX)   /* 86 B */
#define LINK_ACK_VALUE_LEN                  8U
#define LINK_FEEDBACK_VALUE_LEN             58U

/* ==========================================================================
 * 3. 缓冲与队列
 * ========================================================================== */

/* USART2 接收 FIFO：存"字节 + 4 字节到达时刻"记录，每条 5 B，
 * 512 条 ≈ 4.4 s @115200 满速。积压上限远大于协议要求的 100 ms。 */
#define LINK_RX_FIFO_RECORDS                512U
#define LINK_RX_RECORD_BYTES                5U
#define LINK_RX_FIFO_BYTES                  (LINK_RX_FIFO_RECORDS * LINK_RX_RECORD_BYTES)

#define LINK_RX_DRAIN_MAX                   256U    /* 一拍最多从 FIFO 搬多少字节 */

/* 发送帧槽：DMA 起始地址保持不变的一批固定缓冲。
 * 4 槽 × 96 B 足够容纳"反馈(82B) + 两个 ACK(30B) 同时在飞"的场景。 */
#define LINK_TX_SLOT_NUM                    4U
#define LINK_TX_SLOT_BYTES                  (LINK_FRAME_MAX + 10U)   /* 96 B */

/* ==========================================================================
 * 4. 时间参数（全部毫秒；超时判定用 CYCCNT 差值，不用 tick）
 * ========================================================================== */

#define LINK_CMD_TIMEOUT_MS                 500U    /* 运动许可窗口（BM.6） */
#define LINK_FRAME_GAP_MS                   100U    /* 半帧拼接上限（BM.3） */
#define LINK_TASK_PERIOD_MS                 10U     /* 链路任务周期 */
#define LINK_FEEDBACK_PERIOD_MS             20U     /* 反馈周期（BM.7） */
#define LINK_RX_BACKLOG_MS                  100U    /* 持续积压超过此时长 -> 记 bit9 */

/* 500 ms 判据的兜底门限：CYCCNT 是 32 位、168 MHz 下 25.6 s 回绕。
 * 控制拍 10 ms 一次，差值只会在 500 ms 处被锁存并转入 LINK_LOST，
 * 之后才可能回绕；这里再补一道"差值大得离谱就直接判过期"的保险。 */
#define LINK_AGE_GUARD_CYCLES               0x40000000UL  /* ≈6.4 s @168MHz */

/* ==========================================================================
 * 5. 运动限值（BM.6：任一车体/推算轮速越界，整条拒绝且不续命）
 * ========================================================================== */

#define LINK_V_MAX_MM_S                     200     /* ±mm/s，受电机 60 RPM 上限约束 */
#define LINK_W_MAX_MRAD_S                   1500    /* ±mrad/s */
#define LINK_WHEEL_MAX_MM_S                 200     /* 单轮推算限值 */
#define LINK_ACCEL_MM_S2                    400     /* 目标斜坡加速度，约 0.5 s 到满速 */

/* 1 = 允许负速度（反转）；0 = 只接受前进。
 * 当前电机层 PI 输出被限在 [0, PWM_MAX]、目标下限 0（app_MotorCtrl.h），
 * 反转走不通，故默认 0：SET_VEL 带负值一律 BAD_VALUE_OR_LENGTH。
 * 等驱动方向与 PI 输出放开后再打开。 */
#define LINK_ALLOW_REVERSE                  0

/* ==========================================================================
 * 6. 零速判据（硬约束 7：编码器计数连续无变化，不用速度阈值）
 * ========================================================================== */

/* 连续多少个控制拍计数完全不变 -> 认定零速。20 拍 = 200 ms。
 * 依据：CPR=1364、轮径 68 mm 时 5 mm/s 只有约 0.33 count/拍，
 * 20 拍全空的概率 e^-6.4 ≈ 0.17%，不会把"慢速爬行"误判成停止。 */
#define LINK_ZERO_SPEED_TICKS               20U

/* ==========================================================================
 * 7. 标定占位（TODO：台架实测后替换；未标定时 LINK_CAL_VALID 置 0）
 * ========================================================================== */

/* 轮径（半径 mm）与轮距（mm）。BM.6：外径与 b 必须实测标定。 */
#define LINK_WHEEL_RADIUS_MM                34      /* TODO 标定：当前为占位 */
#define LINK_TRACK_B_MM                     160     /* TODO 标定：当前为占位 */

#define LINK_WHEEL_CIRC_MM_X10              ((int32_t)(2.0f * 3.14159265f * (float)LINK_WHEEL_RADIUS_MM * 10.0f + 0.5f))

/* 编码器：与 EncoderB.c / EncoderC.c 保持一致（这里只读原始计数，不调度它们的采样器） */
#define LINK_ENCODER_CPR                    1364

/* 左右轮的物理方向系数：正数表示"该轮计数增加 = 车体前进"。
 * EncoderB: TIM4/PB6/PB7，方向系数 -1；EncoderC: TIM3/PB4/PB5，方向系数 +1。
 * 哪个轮子是左轮尚未标定，这里按 B=左 占位。 */
#define LINK_LEFT_IS_B                      1
#define LINK_ENC_B_SIGN                     (-1)
#define LINK_ENC_C_SIGN                     (1)

/* 1 = 标定已完成，可以 ARM；0 = 未标定，ARM 一律 NOT_READY（BM.6）。
 * 出厂占位值可跑台架，但正式上车前必须实测替换上面三个量。 */
#define LINK_CAL_VALID                      1

/* ==========================================================================
 * 8. 状态、持有者、故障位（BM.4 / BM.7）
 * ========================================================================== */

#define LINK_ST_DISABLED                    0U
#define LINK_ST_REMOTE                      1U
#define LINK_ST_LINK_LOST                   2U
#define LINK_ST_FAULT                       3U
#define LINK_ST_LOCAL_TEST                  4U

#define LINK_OWNER_NONE                     0U
#define LINK_OWNER_LOCAL                    1U
#define LINK_OWNER_REMOTE                   2U

#define LINK_FAULT_CMD_TIMEOUT              (1UL << 0)   /* 命令失联 */
#define LINK_FAULT_LEFT_FB                  (1UL << 1)   /* 左轮反馈无效 */
#define LINK_FAULT_RIGHT_FB                 (1UL << 2)   /* 右轮反馈无效 */
#define LINK_FAULT_LEFT_STALL               (1UL << 3)   /* 左轮堵转/断线 */
#define LINK_FAULT_RIGHT_STALL              (1UL << 4)   /* 右轮堵转/断线 */
#define LINK_FAULT_LOOP_OVERRUN             (1UL << 5)   /* 控制周期超限 */
#define LINK_FAULT_DRIVER                   (1UL << 6)   /* 驱动拒绝命令 */
#define LINK_FAULT_SOFT_ESTOP               (1UL << 7)   /* 软件急停/本地停止 */
#define LINK_FAULT_NOT_READY                (1UL << 8)   /* 配置未就绪 */
#define LINK_FAULT_RX_BACKLOG               (1UL << 9)   /* 接收溢出/积压 */

/* ==========================================================================
 * 9. 任务参数
 * ========================================================================== */

/* 优先级 5 高于 MTR(4)：链路任务只做解析/组帧/DMA 投递，不做运动控制；
 * 前提是 FreeRTOSConfig.h 的 configMAX_PRIORITIES >= 6（有效值 0..5）。 */
#define LINK_TASK_PRIORITY                  5U
#define LINK_TASK_STACK_WORDS               640U
#define LINK_TASK_NAME                      "LINK"

/* ==========================================================================
 * 10. 串口物理层
 * ========================================================================== */

#define LINK_UART_BAUD                      115200U

#ifdef __cplusplus
}
#endif

#endif /* __APP_LINKCFG_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

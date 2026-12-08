/**
  ******************************************************************************
  * @file    Imu.h
  * @brief   YIS（Yesense）私有协议解析：字节流 -> 完整有效帧 -> 字段快照
  * @author  DSH
  * @date    2026-12-08
  *
  * 协议（YIS 通讯协议 V2.3）：
  *   59 53 | TID_L TID_H | LEN | payload[LEN] | CK1 CK2
  *   - TID：帧序号 1~60000，小端
  *   - payload：重复的 TLV：ID(1) LEN(1) DATA(LEN)
  *   - 校验：a=b=0，从 TID_L 起（含 TID 两字节、LEN、全部 payload）逐字节
  *           a=(a+x)&0xFF; b=(b+a)&0xFF; 末尾 CK1=a、CK2=b（不含 59/53）
  *
  * 本层只做"字节流 -> 帧"：
  *   - 不接触串口/DMA/GPIO，不依赖 FreeRTOS、APP、LVGL，可单独做自检
  *   - 无动态分配、无 printf、无阻塞
  *   - 半帧、粘包、噪声、payload 内出现 59 53、坏校验、TLV 越界、未知 ID、
  *     0 长度 TLV 都要能正确处理（见 Imu.c 的 Digest 状态机）
  *
  * 单位与系数（与协议表一致）：
  *   0x10 加速度  3×s32 ×1e-6  m/s^2
  *   0x20 角速度  3×s32 ×1e-6  deg/s
  *   0x40 欧拉角  3×s32 ×1e-6  deg，顺序 pitch、roll、yaw
  *   0x41 四元数  4×s32 ×1e-6，顺序 q0、q1、q2、q3
  *   0x01 温度    1×s16 ×0.01  ℃
  *   0x31 磁场强度 3×s32 ×0.001 mGauss
  *   0x51/0x52 时间戳 u32  us
  *   0x80 导航状态 u8（高 4 位 GNSS，低 4 位融合）
  ******************************************************************************
  */

#ifndef __IMU_H
#define __IMU_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 帧结构常量 -------------------------------------------------------------- */
#define IMU_FRAME_HEAD0             0x59U   /* 帧头第 1 字节 */
#define IMU_FRAME_HEAD1             0x53U   /* 帧头第 2 字节 */
#define IMU_FRAME_OVERHEAD          7U      /* 头2 + TID2 + LEN1 + CK2 */
#define IMU_PAYLOAD_MAX             255U    /* LEN 上限 */
#define IMU_FRAME_MAX               (IMU_FRAME_OVERHEAD + IMU_PAYLOAD_MAX)  /* 262 */

/* DATA ID ----------------------------------------------------------------- */
#define IMU_ID_TEMP                 0x01U
#define IMU_ID_ACCEL                0x10U
#define IMU_ID_GYRO                 0x20U
#define IMU_ID_MAG_STRENGTH         0x31U
#define IMU_ID_EULER                0x40U
#define IMU_ID_QUAT                 0x41U
#define IMU_ID_SAMPLE_TS            0x51U
#define IMU_ID_READY_TS             0x52U
#define IMU_ID_NAV_STATUS           0x80U

/* 本帧实际出现的字段（Imu_Frame_t.valid_mask 的位） ---------------------- */
#define IMU_F_ACCEL                 (1UL << 0)
#define IMU_F_GYRO                  (1UL << 1)
#define IMU_F_EULER                 (1UL << 2)
#define IMU_F_QUAT                  (1UL << 3)
#define IMU_F_TEMP                  (1UL << 4)
#define IMU_F_MAG_STRENGTH          (1UL << 5)
#define IMU_F_SAMPLE_TS             (1UL << 6)
#define IMU_F_READY_TS              (1UL << 7)
#define IMU_F_NAV_STATUS            (1UL << 8)

/* 本轮关注的四个字段：用于上层判断"这一帧是否够用" */
#define IMU_F_CORE_MASK             (IMU_F_ACCEL | IMU_F_GYRO | IMU_F_EULER | IMU_F_QUAT)

/**
  * @brief  一帧有效数据（校验通过 + TLV 合法）
  * @note   只有 valid_mask 置位的字段才可信；未置位的数值保持 0，不得当成测量值。
  */
typedef struct
{
    uint32_t tid;               /* 帧序号 1~60000 */
    uint32_t valid_mask;        /* IMU_F_* 组合：本帧实际出现的字段 */

    float    accel[3];          /* m/s^2，x/y/z */
    float    gyro[3];           /* deg/s，x/y/z（本轮重点 Z 轴） */
    float    euler[3];          /* deg：pitch、roll、yaw */
    float    quat[4];           /* q0、q1、q2、q3 */
    float    mag[3];            /* mGauss，仅 IMU_F_MAG_STRENGTH 置位时有效 */
    int16_t  temp_c100;         /* 0.01 ℃，仅 IMU_F_TEMP 置位时有效 */

    uint32_t sample_ts_us;      /* 设备采样时间戳（us），可能回绕 */
    uint32_t ready_ts_us;       /* 设备数据就绪时间戳（us），可能回绕 */
    uint8_t  nav_status;        /* 0x80：高 4 位 GNSS、低 4 位融合状态 */
} Imu_Frame_t;

/**
  * @brief  解析统计（Keil Watch 可展开）
  */
typedef struct
{
    uint32_t bytes_fed;         /* 累计喂入字节数 */
    uint32_t frames_total;      /* 校验通过的帧数（含空 payload） */
    uint32_t frames_valid;      /* 至少含一个已知字段的帧数 */
    uint32_t err_crc;           /* 校验失败的帧（每次都从下一字节重新同步） */
    uint32_t err_len;           /* 长度非法（防御性，正常不出现） */
    uint32_t err_tlv;           /* TLV 越界或已知 ID 长度不符 */
    uint32_t err_empty;         /* 校验通过但 payload 无任何字段 */
    uint32_t resync_drop;       /* 重同步丢弃的字节数 */
    uint32_t tid_dup;           /* TID 与上一帧相同 */
    uint32_t tid_jump;          /* TID 非 +1（乱序或丢帧） */
    uint32_t tid_reset;         /* TID 大幅回退（设备复位） */
    uint16_t pending;           /* 当前候选帧已缓存字节数 */
} Imu_Stats_t;

/* 接口 -------------------------------------------------------------------- */

/**
  * @brief  清空解析状态与统计（不动外部缓冲）
  */
void Imu_Init(void);

/**
  * @brief  丢弃半帧候选与 TID 记忆（链路中断后调用，避免旧半帧干扰）
  */
void Imu_Reset(void);

/**
  * @brief  喂入任意长度的字节流（可在任务中按 128 字节分块调用）
  * @note   内部按需缓冲，最多缓存一帧（262 字节）+ 等待中的字节；
  *         不阻塞、不分配内存。
  */
void Imu_Feed(const uint8_t *data, uint16_t len);

/**
  * @brief  取最近一次有效帧
  * @param[out] out   输出缓冲（可为 NULL，此时只取计数）
  * @param[out] count 输出累计有效帧计数（可为 NULL）；调用方比较前后两次即可判断"有新帧"
  * @retval 1 至少解析过一帧；0 尚无有效帧
  */
uint8_t Imu_GetLatest(Imu_Frame_t *out, uint32_t *count);

/**
  * @brief  取解析统计快照
  */
void Imu_GetStats(Imu_Stats_t *out);

/**
  * @brief  解析统计（导出供 Keil Watch 直接展开；与 Imu_GetStats 同源）
  * @note   中断侧不写此结构（解析只在任务上下文），读它无需关闭中断。
  */
extern Imu_Stats_t g_imu_stats;

/**
  * @brief  轻量自检：用协议文档第 15 页的 95 字节示例帧验证解析与重同步
  * @param[out] fail_mask 输出失败用例位图（可为 NULL）：bit0 整帧、bit1 逐字节、
  *                   bit2 噪声同步、bit3 坏校验后重同步、bit4 粘包、
  *                   bit5 未知 ID/0 长度 TLV、bit6 空 payload
  * @retval 1 全部通过；0 有失败（看 fail_mask）
  * @note   会临时改动内部状态，返回前恢复；建议只在启动阶段调用。
  */
uint8_t Imu_SelfTest(uint32_t *fail_mask);

#ifdef __cplusplus
}
#endif

#endif /* __IMU_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

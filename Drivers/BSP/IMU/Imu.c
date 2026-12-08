/**
  ******************************************************************************
  * @file    Imu.c
  * @brief   YIS 私有协议解析实现：字节流 -> 完整有效帧 -> 字段快照
  * @author  DSH
  * @date    2026-12-08
  *
  * 状态机（Imu_Digest）：
  *   缓冲里始终只有"一帧候选 + 未定字节"，按以下顺序推进：
  *     1) 头两字节不是 59 53 -> 丢 1 字节（resync_drop++），继续找
  *     2) 不足 3 字节 -> 等 LEN
  *     3) 不足 LEN+7 字节 -> 等整帧（半帧留在缓冲里，下次接着补）
  *     4) 足够 -> 校验：通过则解析并消费整帧；失败则丢 1 字节重新同步
  *   因此 payload 内部出现 59 53、59 59 53 重叠、坏帧后紧跟好帧，都能收敛。
  *
  * 长度安全：
  *   LEN 是 1 字节，最大 255，所以 LEN+7 <= 262 恒成立；仍保留上限检查作为防御。
  *   TLV 解析前先判 pos+2+dl <= plen，越界或已知 ID 长度不符一律判整帧无效，
  *   不发布半截数据（"先验整帧再发布"）。
  *
  * 字节序与有符号：
  *   全部按小端手工拼装，不依赖结构体对齐/强制类型转换；
  *   有符号数用"取反加一"转换，不做有符号左移，避免实现定义行为。
  ******************************************************************************
  */

#include "Imu.h"

#include <stddef.h>
#include <string.h>

/* 换算系数（与协议表一致，浮点用 float，避免引入 double 运行时） */
#define IMU_SCALE_ACCEL         1e-6f   /* m/s^2 */
#define IMU_SCALE_GYRO          1e-6f   /* deg/s */
#define IMU_SCALE_EULER         1e-6f   /* deg */
#define IMU_SCALE_QUAT          1e-6f   /* 无量纲 */
#define IMU_SCALE_MAG           1e-3f   /* mGauss */
#define IMU_SCALE_TEMP          0.01f   /* ℃ */

/* ==========================================================================
 * 私有状态
 * ========================================================================== */
static uint8_t      s_buf[IMU_FRAME_MAX];   /* 候选帧缓冲：最多一帧（262 字节） */
static uint16_t     s_len;                  /* 缓冲中已有字节数 */
static Imu_Frame_t  s_latest;               /* 最近一次校验并解析成功的帧 */
static uint32_t     s_latest_count;         /* 累计有效帧数（供调用方判断"有新帧"） */
Imu_Stats_t          g_imu_stats;            /* 解析统计（导出供 Watch 直读） */
static uint32_t     s_last_tid;             /* 上一帧 TID，用于重复/跳变判断 */
static uint8_t      s_have_tid;             /* s_last_tid 是否有效 */

/* ==========================================================================
 * 私有工具：小端读取与校验
 * ========================================================================== */

/**
  * @brief  按小端读取 16 位无符号数。
  *  
  * @param  p  指向 2 字节数据的指针
  *   
  * @retval 读到的无符号 16 位值
  */
static uint16_t Imu_RdU16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/**
  * @brief  按小端读取 32 位无符号数。
  *  
  * @param  p  指向 4 字节数据的指针
  *   
  * @retval 读到的无符号 32 位值
  */
static uint32_t Imu_RdU32(const uint8_t *p)
{
    return ((uint32_t)p[0]) |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

/* 有符号 32 位：取反加一，避免 (int32_t)0x80000000 之类的实现定义行为 */
/**
  * @brief  按小端读取 32 位有符号数。
  *  
  * @param  p  指向 4 字节数据的指针
  *   
  * @retval 读到的有符号 32 位值
  */
static int32_t Imu_RdS32(const uint8_t *p)
{
    uint32_t u = Imu_RdU32(p);

    if ((u & 0x80000000UL) != 0UL)
    {
        return -(int32_t)(~u + 1UL);
    }
    return (int32_t)u;
}

/**
  * @brief  按小端读取 16 位有符号数。
  *  
  * @param  p  指向 2 字节数据的指针
  *   
  * @retval 读到的有符号 16 位值
  */
static int16_t Imu_RdS16(const uint8_t *p)
{
    uint16_t u = Imu_RdU16(p);

    if ((u & 0x8000U) != 0U)
    {
        return -(int16_t)((uint16_t)(~u) + 1U);
    }
    return (int16_t)u;
}

/**
  * @brief  按帧格式累加校验和。
  *  
  * @param  frame  整帧数据的指针
  *   
  * @retval 校验和（取低 16 位）
  */
static uint16_t Imu_Checksum(const uint8_t *frame)
{
    uint8_t  a = 0U;
    uint8_t  b = 0U;
    uint16_t i;
    uint16_t end = (uint16_t)(5U + (uint16_t)frame[4]);  /* CK1 所在下标 */

    for (i = 2U; i < end; i++)
    {
        a = (uint8_t)(a + frame[i]);
        b = (uint8_t)(b + a);
    }

    return (uint16_t)(((uint16_t)b << 8) | (uint16_t)a);
}

/* 丢掉缓冲头部 n 字节 */
/**
  * @brief  从接收缓冲头部丢弃指定字节数（前移读指针，用于丢废帧）。
  *  
  * @param  n  要丢弃的字节数
  *   
  * @retval 无
  */
static void Imu_DropFront(uint16_t n)
{
    if (n >= s_len)
    {
        s_len = 0U;
        return;
    }

    memmove(s_buf, &s_buf[n], (size_t)(s_len - n));
    s_len = (uint16_t)(s_len - n);
}

/* ==========================================================================
 * 私有工具：TLV 解析
 * ========================================================================== */

/**
  * @brief  解析一帧的负载，把各测量值装入帧结构。
  *  
  * @param  frame  整帧数据指针
  * @param  out  输出结构，回填解析结果
  *   
  * @retval 1 = 解析成功；0 = 长度或格式不符
  */
static uint8_t Imu_ParsePayload(const uint8_t *frame, Imu_Frame_t *out)
{
    const uint8_t *p    = &frame[5];
    uint16_t       plen = (uint16_t)frame[4];
    uint16_t       pos  = 0U;
    uint32_t       mask = 0U;

    out->tid = (uint32_t)Imu_RdU16(&frame[2]);

    while ((uint16_t)(pos + 2U) <= plen)
    {
        uint8_t id = p[pos];
        uint8_t dl = p[pos + 1U];

        if ((uint16_t)(pos + 2U + (uint16_t)dl) > plen)
        {
            return 0U;  /* TLV 越界 */
        }

        switch (id)
        {
        case IMU_ID_ACCEL:
            if (dl != 12U)
            {
                return 0U;
            }
            out->accel[0] = (float)Imu_RdS32(&p[pos + 2U]) * IMU_SCALE_ACCEL;
            out->accel[1] = (float)Imu_RdS32(&p[pos + 6U]) * IMU_SCALE_ACCEL;
            out->accel[2] = (float)Imu_RdS32(&p[pos + 10U]) * IMU_SCALE_ACCEL;
            mask |= IMU_F_ACCEL;
            break;

        case IMU_ID_GYRO:
            if (dl != 12U)
            {
                return 0U;
            }
            out->gyro[0] = (float)Imu_RdS32(&p[pos + 2U]) * IMU_SCALE_GYRO;
            out->gyro[1] = (float)Imu_RdS32(&p[pos + 6U]) * IMU_SCALE_GYRO;
            out->gyro[2] = (float)Imu_RdS32(&p[pos + 10U]) * IMU_SCALE_GYRO;
            mask |= IMU_F_GYRO;
            break;

        case IMU_ID_EULER:
            if (dl != 12U)
            {
                return 0U;
            }
            /* 协议顺序固定为 pitch、roll、yaw，不要按 x/y/z 理解 */
            out->euler[0] = (float)Imu_RdS32(&p[pos + 2U]) * IMU_SCALE_EULER;
            out->euler[1] = (float)Imu_RdS32(&p[pos + 6U]) * IMU_SCALE_EULER;
            out->euler[2] = (float)Imu_RdS32(&p[pos + 10U]) * IMU_SCALE_EULER;
            mask |= IMU_F_EULER;
            break;

        case IMU_ID_QUAT:
            if (dl != 16U)
            {
                return 0U;
            }
            out->quat[0] = (float)Imu_RdS32(&p[pos + 2U]) * IMU_SCALE_QUAT;
            out->quat[1] = (float)Imu_RdS32(&p[pos + 6U]) * IMU_SCALE_QUAT;
            out->quat[2] = (float)Imu_RdS32(&p[pos + 10U]) * IMU_SCALE_QUAT;
            out->quat[3] = (float)Imu_RdS32(&p[pos + 14U]) * IMU_SCALE_QUAT;
            mask |= IMU_F_QUAT;
            break;

        case IMU_ID_TEMP:
            if (dl != 2U)
            {
                return 0U;
            }
            out->temp_c100 = Imu_RdS16(&p[pos + 2U]);
            mask |= IMU_F_TEMP;
            break;

        case IMU_ID_MAG_STRENGTH:
            if (dl != 12U)
            {
                return 0U;
            }
            out->mag[0] = (float)Imu_RdS32(&p[pos + 2U]) * IMU_SCALE_MAG;
            out->mag[1] = (float)Imu_RdS32(&p[pos + 6U]) * IMU_SCALE_MAG;
            out->mag[2] = (float)Imu_RdS32(&p[pos + 10U]) * IMU_SCALE_MAG;
            mask |= IMU_F_MAG_STRENGTH;
            break;

        case IMU_ID_SAMPLE_TS:
            if (dl != 4U)
            {
                return 0U;
            }
            out->sample_ts_us = Imu_RdU32(&p[pos + 2U]);
            mask |= IMU_F_SAMPLE_TS;
            break;

        case IMU_ID_READY_TS:
            if (dl != 4U)
            {
                return 0U;
            }
            out->ready_ts_us = Imu_RdU32(&p[pos + 2U]);
            mask |= IMU_F_READY_TS;
            break;

        case IMU_ID_NAV_STATUS:
            if (dl != 1U)
            {
                return 0U;
            }
            out->nav_status = p[pos + 2U];
            mask |= IMU_F_NAV_STATUS;
            break;

        default:
            /* 未使用的 ID：按声明长度跳过（含 0 长度），不影响后续字段 */
            break;
        }

        pos = (uint16_t)(pos + 2U + (uint16_t)dl);
    }

    if (pos != plen)
    {
        return 0U;  /* 尾部不足一个 TLV 头 */
    }

    out->valid_mask = mask;
    return 1U;
}

/* TID 连续性统计：重复、跳变、复位分开计数 */
/**
  * @brief  记录事务号，检测模块重启或帧丢失。
  *  
  * @param  tid  本帧事务号
  *   
  * @retval 无
  */
static void Imu_TrackTid(uint32_t tid)
{
    if (s_have_tid != 0U)
    {
        if (tid == s_last_tid)
        {
            g_imu_stats.tid_dup++;
        }
        else
        {
            int32_t diff = (int32_t)tid - (int32_t)s_last_tid;

            if (diff < 0)
            {
                if (diff < -30000)
                {
                    g_imu_stats.tid_reset++;   /* 大幅回退：设备重启 */
                }
                else
                {
                    g_imu_stats.tid_jump++;    /* 小幅回退：乱序/丢帧 */
                }
            }
            else if (diff > 1)
            {
                g_imu_stats.tid_jump++;        /* 跨帧：中间丢了 */
            }
        }
    }

    s_last_tid = tid;
    s_have_tid = 1U;
}

/* ==========================================================================
 * 私有工具：消化缓冲（状态机主体）
 * ========================================================================== */
/**
  * @brief  汇总当前解析状态，把结果发布到最新帧快照。
  *  
  * @param  无
  *   
  * @retval 无
  */
static void Imu_Digest(void)
{
    while (s_len >= 2U)
    {
        uint16_t frame_len;

        if ((s_buf[0] != IMU_FRAME_HEAD0) || (s_buf[1] != IMU_FRAME_HEAD1))
        {
            Imu_DropFront(1U);
            g_imu_stats.resync_drop++;
            continue;
        }

        if (s_len < 3U)
        {
            return;  /* 等 LEN */
        }

        frame_len = (uint16_t)((uint16_t)s_buf[2] + IMU_FRAME_OVERHEAD);

        if (frame_len > (uint16_t)IMU_FRAME_MAX)
        {
            Imu_DropFront(1U);
            g_imu_stats.err_len++;
            g_imu_stats.resync_drop++;
            continue;
        }

        if (s_len < frame_len)
        {
            return;  /* 等整帧 */
        }

        if (Imu_Checksum(s_buf) == Imu_RdU16(&s_buf[frame_len - 2U]))
        {
            Imu_Frame_t tmp;

            memset(&tmp, 0, sizeof(tmp));
            g_imu_stats.frames_total++;
            Imu_TrackTid((uint32_t)Imu_RdU16(&s_buf[2]));

            if (Imu_ParsePayload(s_buf, &tmp) != 0U)
            {
                if (tmp.valid_mask != 0UL)
                {
                    g_imu_stats.frames_valid++;
                    s_latest = tmp;
                    s_latest_count++;
                }
                else
                {
                    g_imu_stats.err_empty++;   /* 校验对的空 payload：计数但不刷新字段 */
                }
            }
            else
            {
                g_imu_stats.err_tlv++;
            }

            Imu_DropFront(frame_len);
        }
        else
        {
            g_imu_stats.err_crc++;
            Imu_DropFront(1U);
            g_imu_stats.resync_drop++;
        }
    }

    /* 只剩 1 字节且不可能是帧头：直接丢，避免长期占位 */
    if ((s_len == 1U) && (s_buf[0] != IMU_FRAME_HEAD0))
    {
        Imu_DropFront(1U);
        g_imu_stats.resync_drop++;
    }
}

/* ==========================================================================
 * 公开接口
 * ========================================================================== */

/**
  * @brief  初始化解析状态、统计与帧缓冲。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Imu_Init(void)
{
    s_len = 0U;
    memset(&s_latest, 0, sizeof(s_latest));
    memset(&g_imu_stats, 0, sizeof(g_imu_stats));
    s_latest_count = 0U;
    s_last_tid = 0U;
    s_have_tid = 0U;
}

/**
  * @brief  复位解析状态与接收游标，保留统计。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Imu_Reset(void)
{
    s_len = 0U;
    s_have_tid = 0U;
    g_imu_stats.pending = 0U;
}

/**
  * @brief  把串口收到的字节流送入解析器，自动找帧头并校验。
  *  
  * @param  data  本次收到的数据
  * @param  len  数据字节数
  *   
  * @retval 无
  */
void Imu_Feed(const uint8_t *data, uint16_t len)
{
    if ((data == NULL) || (len == 0U))
    {
        return;
    }

    g_imu_stats.bytes_fed += (uint32_t)len;

    while (len > 0U)
    {
        uint16_t space;

        Imu_Digest();

        space = (uint16_t)((uint16_t)IMU_FRAME_MAX - s_len);
        if (space == 0U)
        {
            /* 缓冲满且仍无法成帧：丢 1 字节强制推进（防御性，正常构型不会走到） */
            Imu_DropFront(1U);
            g_imu_stats.resync_drop++;
            continue;
        }

        {
            uint16_t n = (len < space) ? len : space;

            memcpy(&s_buf[s_len], data, (size_t)n);
            s_len = (uint16_t)(s_len + n);
            data += n;
            len = (uint16_t)(len - n);
        }
    }

    Imu_Digest();
    g_imu_stats.pending = s_len;
}

/**
  * @brief  取最近一次解析成功的帧。
  *  
  * @param  out  输出结构，回填帧内容
  * @param  count  输出参数，回填累计有效帧数
  *   
  * @retval 1 = 取到过有效帧；0 = 尚无有效帧或参数为空
  */
uint8_t Imu_GetLatest(Imu_Frame_t *out, uint32_t *count)
{
    if (count != NULL)
    {
        *count = s_latest_count;
    }

    if (out != NULL)
    {
        *out = s_latest;
    }

    return (s_latest_count != 0U) ? 1U : 0U;
}

/**
  * @brief  读取解析统计（收字节、帧数、校验错、长度错等）。
  *  
  * @param  out  输出结构，回填统计副本
  *   
  * @retval 无
  */
void Imu_GetStats(Imu_Stats_t *out)
{
    if (out != NULL)
    {
        *out = g_imu_stats;
        out->pending = s_len;
    }
}

/* ==========================================================================
 * 自检：协议文档第 15 页的 95 字节示例帧
 *   期望：ax=-0.122565 m/s^2、wy=0.373242 deg/s、yaw=-155.831760 deg
 * ========================================================================== */
static const uint8_t s_selftest_frame_u8[] =
{
    0x59U, 0x53U, 0x40U, 0x92U, 0x58U,
    0x10U, 0x0CU, 0x3BU, 0x21U, 0xFEU, 0xFFU, 0x89U, 0x2CU, 0xFEU, 0xFFU, 0x59U, 0x9CU, 0x6AU, 0xFFU,
    0x20U, 0x0CU, 0xD1U, 0xA2U, 0x02U, 0x00U, 0xFAU, 0xB1U, 0x05U, 0x00U, 0x38U, 0xD0U, 0x00U, 0x00U,
    0x30U, 0x0CU, 0x20U, 0xFFU, 0xF1U, 0x07U, 0xD0U, 0xA0U, 0xEAU, 0xF4U, 0xC0U, 0x8EU, 0xC6U, 0xEFU,
    0x31U, 0x0CU, 0xB4U, 0x08U, 0x02U, 0x00U, 0xA2U, 0x29U, 0xFDU, 0xFFU, 0xB8U, 0xD8U, 0xFBU, 0xFFU,
    0x40U, 0x0CU, 0xCBU, 0xE4U, 0xF4U, 0xFFU, 0xB1U, 0xBEU, 0x09U, 0x00U, 0x30U, 0x32U, 0xB6U, 0xF6U,
    0x41U, 0x10U, 0xD4U, 0x31U, 0x03U, 0x00U, 0x4DU, 0xECU, 0xFFU, 0xFFU, 0x86U, 0xE5U, 0xFFU, 0xFFU,
    0xA9U, 0x14U, 0xF1U, 0xFFU,
    0x12U, 0xF3U
};

/* 构造一帧：填入头、TID、LEN、payload 并重算校验，返回总长 */
/**
  * @brief  按协议拼出一帧，供自检与回环验证使用。
  *  
  * @param  frame  输出缓冲区
  * @param  payload  负载内容
  * @param  plen  负载长度
  * @param  tid  事务号
  *   
  * @retval 整帧字节数
  */
static uint16_t Imu_BuildFrame(uint8_t *frame, const uint8_t *payload, uint8_t plen, uint16_t tid)
{
    uint16_t i;
    uint8_t  a = 0U;
    uint8_t  b = 0U;
    uint16_t total = (uint16_t)(plen + IMU_FRAME_OVERHEAD);

    frame[0] = IMU_FRAME_HEAD0;
    frame[1] = IMU_FRAME_HEAD1;
    frame[2] = (uint8_t)(tid & 0xFFU);
    frame[3] = (uint8_t)(tid >> 8);
    frame[4] = plen;

    for (i = 0U; i < (uint16_t)plen; i++)
    {
        frame[5U + i] = payload[i];
    }

    for (i = 2U; i < (uint16_t)(5U + plen); i++)
    {
        a = (uint8_t)(a + frame[i]);
        b = (uint8_t)(b + a);
    }

    frame[5U + plen]     = a;
    frame[6U + plen] = b;

    return total;
}

/* 浮点近似比较（自检用） */
/**
  * @brief  判断实测值是否落在期望值的容差范围内。
  *  
  * @param  actual  实测值
  * @param  expect  期望值
  * @param  tol  允许偏差
  *   
  * @retval 1 = 在容差内；0 = 超出容差
  */
static uint8_t Imu_Near(float actual, float expect, float tol)
{
    float d = actual - expect;

    if (d < 0.0f)
    {
        d = -d;
    }
    return (d <= tol) ? 1U : 0U;
}

/* 检查示例帧的三个关键值是否与文档一致 */
/**
  * @brief  核对帧内各物理量是否与手册示例值一致（带容差比较）。
  *  
  * @param  f  待核对的帧，其 valid_mask 必须覆盖核心字段
  *   
  * @retval  1 = 全部一致；0 = 字段缺失或超出容差。
  */
static uint8_t Imu_CheckDocValues(const Imu_Frame_t *f)
{
    if ((f->valid_mask & IMU_F_CORE_MASK) != IMU_F_CORE_MASK)
    {
        return 0U;
    }
    if (Imu_Near(f->accel[0], -0.122565f, 2e-5f) == 0U)
    {
        return 0U;
    }
    if (Imu_Near(f->gyro[1], 0.373242f, 2e-5f) == 0U)
    {
        return 0U;
    }
    if (Imu_Near(f->euler[2], -155.831760f, 2e-3f) == 0U)
    {
        return 0U;
    }
    if (f->tid != 37440UL)
    {
        return 0U;
    }
    return 1U;
}

/**
  * @brief  用构造帧做离线自检：（拼帧→解析→比对）。
  *  
  * @param  fail_mask  输出参数，按位标记失败的检查项
  *   
  * @retval 1 = 全部通过；0 = 有检查项失败
  */
uint8_t Imu_SelfTest(uint32_t *fail_mask)
{
    /* 保存现场：自检不应影响真实链路的统计与最新帧 */
    Imu_Stats_t saved_stats   = g_imu_stats;
    Imu_Frame_t saved_frame   = s_latest;
    uint32_t    saved_count   = s_latest_count;
    uint32_t    saved_tid     = s_last_tid;
    uint8_t     saved_have    = s_have_tid;
    uint16_t    saved_len     = s_len;

    uint32_t mask = 0U;
    uint8_t  frame[IMU_FRAME_MAX];
    uint8_t  payload[IMU_PAYLOAD_MAX];
    uint16_t flen;
    Imu_Frame_t got;
    uint32_t cnt;
    uint16_t i;

    /* ---- bit0：整帧一次喂入 ---- */
    Imu_Init();
    Imu_Feed(s_selftest_frame_u8, (uint16_t)sizeof(s_selftest_frame_u8));
    (void)Imu_GetLatest(&got, &cnt);
    if ((cnt != 1UL) || (Imu_CheckDocValues(&got) == 0U))
    {
        mask |= (1UL << 0);
    }

    /* ---- bit1：逐字节喂入 ---- */
    Imu_Init();
    for (i = 0U; i < (uint16_t)sizeof(s_selftest_frame_u8); i++)
    {
        Imu_Feed(&s_selftest_frame_u8[i], 1U);
    }
    (void)Imu_GetLatest(&got, &cnt);
    if ((cnt != 1UL) || (Imu_CheckDocValues(&got) == 0U))
    {
        mask |= (1UL << 1);
    }

    /* ---- bit2：重叠帧头（先 59，再 59 53...）后仍能同步 ---- */
    Imu_Init();
    {
        uint8_t head = IMU_FRAME_HEAD0;

        Imu_Feed(&head, 1U);
        Imu_Feed(s_selftest_frame_u8, (uint16_t)sizeof(s_selftest_frame_u8));
    }
    (void)Imu_GetLatest(&got, &cnt);
    if ((cnt != 1UL) || (Imu_CheckDocValues(&got) == 0U))
    {
        mask |= (1UL << 2);
    }

    /* ---- bit3：坏校验帧被丢弃，后续好帧仍解析 ---- */
    Imu_Init();
    {
        uint8_t bad[sizeof(s_selftest_frame_u8)];

        memcpy(bad, s_selftest_frame_u8, sizeof(bad));
        bad[sizeof(bad) - 2U] = (uint8_t)(bad[sizeof(bad) - 2U] ^ 0xFFU);  /* 破坏 CK1 */
        Imu_Feed(bad, (uint16_t)sizeof(bad));
        Imu_Feed(s_selftest_frame_u8, (uint16_t)sizeof(s_selftest_frame_u8));
    }
    (void)Imu_GetLatest(&got, &cnt);
    if ((cnt != 1UL) || (g_imu_stats.err_crc == 0UL) || (Imu_CheckDocValues(&got) == 0U))
    {
        mask |= (1UL << 3);
    }

    /* ---- bit4：两帧粘包 ---- */
    Imu_Init();
    {
        uint8_t two[sizeof(s_selftest_frame_u8) * 2U];

        memcpy(&two[0], s_selftest_frame_u8, sizeof(s_selftest_frame_u8));
        memcpy(&two[sizeof(s_selftest_frame_u8)], s_selftest_frame_u8,
               sizeof(s_selftest_frame_u8));
        Imu_Feed(two, (uint16_t)sizeof(two));
    }
    (void)Imu_GetLatest(&got, &cnt);
    if ((cnt != 2UL) || (Imu_CheckDocValues(&got) == 0U))
    {
        mask |= (1UL << 4);
    }

    /* ---- bit5：未知 ID + 0 长度 TLV 不影响已知字段 ---- */
    Imu_Init();
    memcpy(payload, &s_selftest_frame_u8[5], 88U);
    payload[88] = 0xAAU;   /* 未知 ID */
    payload[89] = 0x00U;   /* 长度 0：也要能推进 */
    flen = Imu_BuildFrame(frame, payload, 90U, 37441U);
    Imu_Feed(frame, flen);
    (void)Imu_GetLatest(&got, &cnt);
    if ((cnt != 1UL) || (Imu_CheckDocValues(&got) == 0U) || (got.tid != 37441UL))
    {
        mask |= (1UL << 5);
    }

    /* ---- bit6：空 payload 帧计有效传输帧，但不刷新字段 ---- */
    Imu_Init();
    flen = Imu_BuildFrame(frame, payload, 0U, 7U);
    Imu_Feed(frame, flen);
    (void)Imu_GetLatest(&got, &cnt);
    if ((g_imu_stats.frames_total != 1UL) || (g_imu_stats.err_empty != 1UL) || (cnt != 0UL))
    {
        mask |= (1UL << 6);
    }

    /* 恢复现场 */
    g_imu_stats      = saved_stats;
    s_latest     = saved_frame;
    s_latest_count = saved_count;
    s_last_tid   = saved_tid;
    s_have_tid   = saved_have;
    s_len        = saved_len;

    if (fail_mask != NULL)
    {
        *fail_mask = mask;
    }

    return (mask == 0U) ? 1U : 0U;
}

/************************ (C) COPYRIGHT *****END OF FILE****/

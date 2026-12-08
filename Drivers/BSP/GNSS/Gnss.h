/**
  ******************************************************************************
  * @file    Gnss.h
  * @brief   G60 GNSS 模块 NMEA0183 增量解析（RMC/GGA）。
  * @author  DSH
  * @date    2026-12-08
  *
  *          只做“字节流 -> 结构化快照”的解析，不依赖 UART、FreeRTOS 或系统时基：
  *          时间戳由调用方通过 now_ms 传入，便于离线自测与上板复用同一份代码。
  *          本轮只解析 RMC 与 GGA；GSV/GSA 卫星列表、融合与滤波不在本版本范围。
  ******************************************************************************
  */

#ifndef __GNSS_H
#define __GNSS_H

#include <stdint.h>

/* 单帧最大长度：GGA/RMC 实测不足 100 字节，留给噪声与超长语句判别 */
#define GNSS_SENTENCE_MAX       120U
/* 单帧最多字段数：GGA 15 段、RMC 14 段，留出余量 */
#define GNSS_FIELD_MAX          20U
/* 默认过期阈值：模块默认 1 Hz 输出，连续 3 个周期无合法定位即判过旧 */
#define GNSS_STALE_MS_DEFAULT   3000U

/* 定位类别：估算/外推必须与真实卫星解区分，不能把任何非零质量当正常定位 */
#define GNSS_FIX_NONE           0U      /* 无定位解或状态无效 */
#define GNSS_FIX_SATELLITE      1U      /* 真实卫星定位解（单点/差分/RTK 均属此类） */
#define GNSS_FIX_ESTIMATED      2U      /* 推算/外推/仿真，不能当作实时卫星定位 */

/* UTC 时间：hhmmss.sss 拆成 hh:mm:ss 与毫秒 */
typedef struct
{
    uint8_t  valid;         /* 1=时间字段合法 */
    uint8_t  hour;          /* 0~23 */
    uint8_t  minute;        /* 0~59 */
    uint8_t  second;        /* 0~60，允许闰秒 */
    uint16_t millis;        /* 0~999 */
} Gnss_Utc_t;

/* 日期：ddmmyy 转换为 20yy 年 */
typedef struct
{
    uint8_t  valid;         /* 1=日期字段合法 */
    uint8_t  day;           /* 1~31 */
    uint8_t  month;         /* 1~12 */
    uint16_t year;          /* 2000 + yy */
} Gnss_Date_t;

/**
  * @brief  统一快照：其他模块只读这一份结构，不直接碰解析内部状态。
  * @note   有效性按“字段级”给出，位置/速度/质量互不牵连；
  *         *_age_ms 均以调用方传入的 now_ms 为基准，无合法数据时为 0xFFFFFFFF。
  */
typedef struct
{
    /* 通信新鲜度 */
    uint8_t  link_alive;        /* 1=过期窗口内收到过校验通过的语句（断线判据） */
    uint32_t rx_age_ms;         /* 距最近一次校验通过语句的时间 */

    /* 定位新鲜度与类别 */
    uint8_t  fix_valid;         /* 1=当前为未过期的实时卫星定位解 */
    uint8_t  position_valid;    /* 1=位置字段可直接用于导航 */
    uint8_t  historical;        /* 1=位置是历史缓存，不能当当前定位用 */
    uint8_t  fix_kind;          /* GNSS_FIX_xxx */
    uint8_t  quality;           /* GGA 原始质量因子（0~9），未收到为 0 */
    uint8_t  rmc_status;        /* RMC 状态 'A'/'V'，未收到为 0 */
    uint8_t  rmc_mode;          /* RMC 模式 'A'/'D'/'E'/'N'/'M'，未给出为 0 */
    uint8_t  satellites;        /* GGA 参与解算卫星数 */

    /* 字段级有效性 */
    uint8_t  hdop_valid;
    uint8_t  altitude_valid;
    uint8_t  speed_valid;
    uint8_t  course_valid;

    /* 数值：角度为十进制度，南纬/西经为负 */
    double   latitude_deg;      /* double：1e-7 度约为 1 cm，float 精度不够 */
    double   longitude_deg;
    float    speed_mps;         /* 地面速度，kn * 1852/3600 */
    float    course_deg;        /* 真航向 0~360，与车体姿态角无关 */
    float    hdop;              /* 无量纲 */
    float    altitude_m;        /* 海拔（相对大地水准面），单位 m */

    /* 数据年龄 */
    uint32_t position_age_ms;   /* 距最近一次合法坐标 */
    uint32_t time_age_ms;       /* 距最近一次合法 UTC */

    Gnss_Utc_t  utc;
    Gnss_Date_t date;
} Gnss_Snapshot_t;

/**
  * @brief  解析统计：用于 Watch 观察与现场排障，不做连续串口打印。
  */
typedef struct
{
    uint32_t rx_bytes;          /* 送入解析器的字节数 */
    uint32_t sentences;         /* 校验通过的语句数（含未知类型） */
    uint32_t rmc_ok;            /* RMC 且给出实时定位 */
    uint32_t gga_ok;            /* GGA 且质量因子为有效解 */
    uint32_t rmc_invalid;       /* RMC 校验通过但判为无效/估算 */
    uint32_t gga_invalid;       /* GGA 校验通过但质量因子为无解/估算 */
    uint32_t drop_checksum;     /* 校验和错误 */
    uint32_t drop_format;       /* 帧格式错误（缺 '*'、非可打印字节等） */
    uint32_t drop_overlong;     /* 超长语句，已丢弃并重新同步 */
    uint32_t drop_field;        /* 必需字段缺失或字段非法 */
    uint32_t drop_unknown;      /* 未知语句类型，整句跳过 */
    uint32_t resync;            /* 丢字节后放弃半帧的次数 */
    uint32_t pending;           /* 当前未收完的半帧长度 */
} Gnss_Stats_t;

/**
 * @brief 初始化解析器：清状态、清统计并恢复默认过期阈值。
 *
 * @note 上电后调用一次；会把过期阈值重置为 GNSS_STALE_MS_DEFAULT。
 */
void     Gnss_Init(void);

/**
 * @brief 清空解析状态与快照字段，保留统计与过期阈值。
 *
 * @note 不关中断，调用方需保证此时没有 Gnss_Feed 在并发执行。
 */
void     Gnss_Reset(void);

/**
 * @brief 喂入一段字节流，内部完成找帧、校验与解析。
 *
 * @param[in] data   字节流起始地址，允许任意切分边界
 * @param[in] len    字节数，0 表示空调用
 * @param[in] now_ms 调用方时基（ms），用于新鲜度判定与时间戳
 * @note 缓冲存满 GNSS_SENTENCE_MAX-1 字节后再收字节即整帧丢弃并重新找 '$'；
 *       不可重入，需单一写者。
 */
void     Gnss_Feed(const uint8_t *data, uint16_t len, uint32_t now_ms);

/**
 * @brief 取一份一致的解析快照，并计算新鲜度与有效性。
 *
 * @param[out] out    快照输出，函数内先整体清零再逐字段填充
 * @param[in]  now_ms 调用方时基（ms），用于计算各 *_age_ms
 * @return 1 快照一致且已填好；0 out 为空或连续 4 次重试仍撞上写入
 * @note 无锁读：用 s_seq 奇偶校验重试；从未收到数据时 age 为 0xFFFFFFFF。
 */
uint8_t  Gnss_GetSnapshot(Gnss_Snapshot_t *out, uint32_t now_ms);

/**
 * @brief 读取解析统计计数器副本。
 *
 * @param[out] out 统计输出，out 为空时直接返回
 * @note 结构体整体赋值非原子，可能取到写入过程中的瞬时值。
 */
void     Gnss_GetStats(Gnss_Stats_t *out);

/**
 * @brief 设置定位与链路的过期阈值。
 *
 * @param[in] stale_ms 过期阈值（ms），传 0 时恢复 GNSS_STALE_MS_DEFAULT
 * @note 同一阈值同时用于 rx_age_ms 与 position_age_ms 的判定。
 */
void     Gnss_SetStaleMs(uint32_t stale_ms);

/**
 * @brief 读取当前过期阈值。
 *
 * @return 过期阈值（ms），默认 GNSS_STALE_MS_DEFAULT
 */
uint32_t Gnss_GetStaleMs(void);

/**
 * @brief 运行解析器自测用例集，默认不自动运行。
 *
 * @param[out] fail_mask 失败用例位图，bit n 对应用例 n，允许传 NULL
 * @return 1 全部用例通过；0 存在失败用例
 * @note 用例编号与覆盖范围见 Gnss.c 中 Gnss_SelfTest 的注释；
 *       运行会改写全局解析状态，勿与 Gnss_Feed 并发调用。
 */
uint8_t  Gnss_SelfTest(uint32_t *fail_mask);

#endif /* __GNSS_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

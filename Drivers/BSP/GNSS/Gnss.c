/**
  ******************************************************************************
  * @file    Gnss.c
  * @brief   G60 GNSS 模块 NMEA0183 增量解析实现（RMC/GGA）。
  * @author  DSH
  * @date    2026-12-08
  *
  *          设计要点：
  *          1) 接收与解析解耦：本文件只吃字节，不读 FIFO、不碰 NVIC、不调 RTOS；
  *          2) 有界缓冲：单帧最大 GNSS_SENTENCE_MAX 字节，超长即丢弃并重新找 '$'，
  *             丢字节后绝不把半帧拼成一句；
  *          3) 保留空字段：按逗号切分不吞连续逗号，空字段交给各字段自己判“不可用”，
  *             不会把空字段当成合法 0；
  *          4) 字段级有效性：位置/速度/航向/质量各自带 valid 标志，互不牵连；
  *          5) 单一写者 + 序号读：解析只在 Gnss_Feed 内改状态，读侧用序号校验重试，
  *             避免读到写一半的快照，也不需要长临界区。
  ******************************************************************************
  */

#include "Gnss.h"
#include <string.h>

/* -------------------------- 内部状态（仅 Gnss_Feed 写入） -------------------------- */

typedef struct
{
    const char *p;
    uint16_t    n;
} Gnss_Field_t;

static char     s_frame[GNSS_SENTENCE_MAX];     /**< 当前帧缓冲（不含前导 '$'），长度由 s_len 指示 */
static uint16_t s_len;                          /**< s_frame 中已存字节数，0 ~ GNSS_SENTENCE_MAX-1 */
static uint8_t  s_in_frame;                     /**< 1=已收到 '$' 正在攒帧；0=帧外 */
static uint32_t s_seq;                          /**< 写入序号：Gnss_Feed 进出各加 1，奇数表示正在写 */

static uint8_t  s_has_sentence;                 /**< 1=至少收到过一条校验通过的语句 */
static uint8_t  s_has_position;                 /**< 1=至少拿到过一次合法坐标 */
static uint8_t  s_has_time;                     /**< 1=至少解析出过一次合法 UTC */

static double   s_lat_deg;                      /**< 最近合法纬度（十进制度，南纬为负），-90~90 */
static double   s_lon_deg;                      /**< 最近合法经度（十进制度，西经为负），-180~180 */

static float    s_speed_mps;                    /**< 最近地面速度（m/s），由节换算 */
static float    s_course_deg;                   /**< 最近真航向（度），0~360 */
static float    s_hdop;                         /**< 最近 HDOP，无量纲 */
static float    s_altitude_m;                   /**< 最近海拔（m，相对大地水准面） */

static Gnss_Utc_t  s_utc;                       /**< 最近合法 UTC，valid=0 表示尚未收到 */
static Gnss_Date_t s_date;                      /**< 最近合法日期，valid=0 表示尚未收到 */

static uint8_t  s_fix_valid;                    /**< 1=最近一次解析判为实时有效定位 */
static uint8_t  s_fix_kind;                     /**< GNSS_FIX_xxx，最近一次判定的定位类别 */
static uint8_t  s_quality;                      /**< GGA 原始质量因子 0~9，未收到为 0 */
static uint8_t  s_rmc_status;                   /**< RMC 状态字符 'A'/'V'，未收到为 0 */
static uint8_t  s_rmc_mode;                     /**< RMC 模式字符，未给出为 0 */
static uint8_t  s_satellites;                   /**< GGA 参与解算卫星数 0~64 */
static uint8_t  s_hdop_valid;                   /**< 1=s_hdop 可用 */
static uint8_t  s_altitude_valid;               /**< 1=s_altitude_m 可用 */
static uint8_t  s_speed_valid;                  /**< 1=s_speed_mps 可用 */
static uint8_t  s_course_valid;                 /**< 1=s_course_deg 可用 */

static uint32_t s_last_sentence_ms;             /**< 最近一条校验通过语句的 now_ms（ms） */
static uint32_t s_last_position_ms;             /**< 最近一次合法坐标的 now_ms（ms） */
static uint32_t s_last_time_ms;                 /**< 最近一次合法 UTC 的 now_ms（ms） */

/** 过期阈值（ms）：同时约束链路与定位新鲜度，0 会被归一为默认值 */
static uint32_t s_stale_ms = GNSS_STALE_MS_DEFAULT;

static Gnss_Stats_t s_stats;                    /**< 解析统计：Gnss_Feed 累加，Gnss_GetStats 读出 */

/* ------------------------------- 基础字符/数值处理 ------------------------------- */

/**
 * @brief 判断字符是否为 ASCII 字母。
 *
 * @param[in] c 待判定字符，任意 char 值
 * @return 1 属于 A~Z 或 a~z；0 不属于
 * @note 仅用于 NMEA talker 两个字母的合法性检查，不涉及扩展字符集
 */
static int Gnss_IsAlpha(char c)
{
    return (((c >= 'A') && (c <= 'Z')) || ((c >= 'a') && (c <= 'z'))) ? 1 : 0;
}

/**
 * @brief 将单个十六进制字符转换为数值。
 *
 * @param[in] c 待转换字符，取值 '0'~'9'、'A'~'F'、'a'~'f'
 * @return 0~15 为对应数值；-1 表示非法字符
 * @note 只认单字符，不跳空白，供 '*' 后两位校验和解析使用
 */
static int Gnss_HexVal(char c)
{
    if ((c >= '0') && (c <= '9')) { return (int)(c - '0'); }
    if ((c >= 'A') && (c <= 'F')) { return (int)(c - 'A') + 10; }
    if ((c >= 'a') && (c <= 'f')) { return (int)(c - 'a') + 10; }
    return -1;
}

/**
 * @brief 解析带可选符号与小数的十进制数字串。
 *
 * @param[in]  p   数字串起始地址，不要求以 '\0' 结尾
 * @param[in]  n   数字串长度，须覆盖整个字段（含符号与小数点）
 * @param[out] out 解析结果写出处，仅成功时被修改
 * @return 1 整段合法；0 参数为空、长度为 0 或含非法字符
 * @note 不复用 strtod，避免把浮点扫描器与 errno 带进固件；
 *       "12."、单独的 "+"、空串一律判非法而不是悄悄成 0，取值范围由 double 决定。
 */
static uint8_t Gnss_ParseNumber(const char *p, uint16_t n, double *out)
{
    uint16_t i = 0U;
    uint8_t  neg = 0U;
    uint8_t  digits = 0U;
    double   value = 0.0;
    double   scale = 1.0;

    if ((p == NULL) || (out == NULL) || (n == 0U))
    {
        return 0U;
    }
    if ((p[0] == '-') || (p[0] == '+'))
    {
        neg = (p[0] == '-') ? 1U : 0U;
        i = 1U;
    }
    while ((i < n) && (p[i] >= '0') && (p[i] <= '9'))
    {
        value = value * 10.0 + (double)(p[i] - '0');
        digits++;
        i++;
    }
    if ((i < n) && (p[i] == '.'))
    {
        i++;
        while ((i < n) && (p[i] >= '0') && (p[i] <= '9'))
        {
            scale *= 10.0;
            value += (double)(p[i] - '0') / scale;
            digits++;
            i++;
        }
    }
    if ((digits == 0U) || (i != n))
    {
        return 0U;
    }
    *out = (neg != 0U) ? -value : value;
    return 1U;
}

/**
 * @brief 按逗号把 NMEA 语句体切成字段视图。
 *
 * @param[in]  body       语句体起点（'$' 之后、'*' 之前），只读，不写 '\0'、不改内容
 * @param[in]  len        语句体字节数
 * @param[out] fields     字段数组，元素指向 body 内部，不复制内容
 * @param[in]  max_fields fields 容量，超出即判失败
 * @return 实际字段数（含空字段）；0 表示参数非法；0xFF 表示字段数超过 max_fields
 * @note 连续逗号产生 n=0 的空字段，由调用方各自判可用性，不在此层吞掉
 */
static uint8_t Gnss_Split(char *body, uint16_t len, Gnss_Field_t *fields, uint8_t max_fields)
{
    uint16_t i = 0U;
    uint16_t start;
    uint8_t  n = 0U;

    if ((body == NULL) || (fields == NULL) || (max_fields == 0U))
    {
        return 0U;
    }
    for (;;)
    {
        if (n >= max_fields)
        {
            return 0xFFU;
        }
        start = i;
        while ((i < len) && (body[i] != ','))
        {
            i++;
        }
        fields[n].p = &body[start];
        fields[n].n = (uint16_t)(i - start);
        n++;
        if (i >= len)
        {
            break;
        }
        i++;    /* 跳过逗号；下一轮从这里开始，空字段自然得到 n=0 */
    }
    return n;
}

/**
 * @brief 把 hhmmss.sss 解析为 UTC 时分秒与毫秒。
 *
 * @param[in]  p   NMEA UTC 字段起点，格式 hhmmss[.sss]
 * @param[in]  n   字段长度，至少 6 字节
 * @param[out] out 解析结果，仅在返回 1 时 valid 置 1
 * @return 1 合法；0 参数为空、长度不足、含非数字、小数段残缺或时分秒越界
 * @note 秒允许取 60（闰秒）；毫秒只取小数点后前三位，多余位忽略
 */
static uint8_t Gnss_ParseUtc(const char *p, uint16_t n, Gnss_Utc_t *out)
{
    uint16_t i;
    uint32_t hh;
    uint32_t mm;
    uint32_t ss;
    uint32_t ms = 0U;
    uint32_t div = 100U;

    if ((p == NULL) || (out == NULL) || (n < 6U))
    {
        return 0U;
    }
    for (i = 0U; i < 6U; i++)
    {
        if ((p[i] < '0') || (p[i] > '9'))
        {
            return 0U;
        }
    }
    hh = (uint32_t)(p[0] - '0') * 10U + (uint32_t)(p[1] - '0');
    mm = (uint32_t)(p[2] - '0') * 10U + (uint32_t)(p[3] - '0');
    ss = (uint32_t)(p[4] - '0') * 10U + (uint32_t)(p[5] - '0');

    i = 6U;
    if ((i < n) && (p[i] == '.'))
    {
        i++;
        if (i >= n)
        {
            return 0U;      /* "235316." 这种残缺小数段判非法 */
        }
        while ((i < n) && (p[i] >= '0') && (p[i] <= '9'))
        {
            if (div > 0U)
            {
                ms += (uint32_t)(p[i] - '0') * div;
                div /= 10U;
            }
            i++;
        }
    }
    if (i != n)
    {
        return 0U;
    }
    if ((hh > 23U) || (mm > 59U) || (ss > 60U))
    {
        return 0U;
    }
    out->valid = 1U;
    out->hour = (uint8_t)hh;
    out->minute = (uint8_t)mm;
    out->second = (uint8_t)ss;
    out->millis = (uint16_t)ms;
    return 1U;
}

/**
 * @brief 把 ddmmyy 解析为日期，年份按 2000+yy 计算。
 *
 * @param[in]  p   NMEA 日期字段起点，长度必须正好 6
 * @param[in]  n   字段长度，仅接受 6
 * @param[out] out 解析结果，仅在返回 1 时 valid 置 1
 * @return 1 合法；0 参数为空、长度不为 6、含非数字或日/月越界
 * @note 只校验 1~31 与 1~12，不校验每月天数与闰年
 */
static uint8_t Gnss_ParseDate(const char *p, uint16_t n, Gnss_Date_t *out)
{
    uint16_t i;
    uint32_t dd;
    uint32_t mo;
    uint32_t yy;

    if ((p == NULL) || (out == NULL) || (n != 6U))
    {
        return 0U;
    }
    for (i = 0U; i < 6U; i++)
    {
        if ((p[i] < '0') || (p[i] > '9'))
        {
            return 0U;
        }
    }
    dd = (uint32_t)(p[0] - '0') * 10U + (uint32_t)(p[1] - '0');
    mo = (uint32_t)(p[2] - '0') * 10U + (uint32_t)(p[3] - '0');
    yy = (uint32_t)(p[4] - '0') * 10U + (uint32_t)(p[5] - '0');

    if ((dd < 1U) || (dd > 31U) || (mo < 1U) || (mo > 12U))
    {
        return 0U;
    }
    out->valid = 1U;
    out->day = (uint8_t)dd;
    out->month = (uint8_t)mo;
    out->year = (uint16_t)(2000U + yy);
    return 1U;
}

/**
 * @brief 把 ddmm.mmmm/dddmm.mmmm 加半球字母转换为十进制度。
 *
 * @param[in]  coord   坐标字段，度分格式，纬度 4 位整数部分、经度 5 位
 * @param[in]  hemi    半球字段，单字符 N/S/E/W，大小写均可
 * @param[in]  is_lat  1 按纬度解析；0 按经度解析
 * @param[out] out_deg 十进制度，南纬/西经为负，仅成功时写出
 * @return 1 合法；0 参数为空、位数不符、分值不小于 60、超 90/180 上限或半球与类型不匹配
 * @note 端点（90/180）只允许 0 分；内部用 Gnss_ParseNumber，不引入浮点库
 */
static uint8_t Gnss_ParseCoord(const Gnss_Field_t *coord, const Gnss_Field_t *hemi,
                               uint8_t is_lat, double *out_deg)
{
    double   raw;
    double   deg;
    double   minutes;
    double   limit;
    uint16_t i;
    uint16_t int_digits = 0U;
    uint8_t  positive = 1U;

    if ((coord == NULL) || (hemi == NULL) || (out_deg == NULL))
    {
        return 0U;
    }
    if ((coord->n == 0U) || (hemi->n != 1U))
    {
        return 0U;
    }
    if (Gnss_ParseNumber(coord->p, coord->n, &raw) == 0U)
    {
        return 0U;
    }
    for (i = 0U; (i < coord->n) && (coord->p[i] != '.'); i++)
    {
        int_digits++;
    }
    if (int_digits != ((is_lat != 0U) ? 4U : 5U))
    {
        return 0U;
    }

    deg = (double)(uint32_t)(raw / 100.0);
    minutes = raw - deg * 100.0;
    limit = (is_lat != 0U) ? 90.0 : 180.0;
    if ((minutes < 0.0) || (minutes >= 60.0) || (deg > limit))
    {
        return 0U;
    }
    if ((deg == limit) && (minutes > 0.0))
    {
        return 0U;
    }

    switch (hemi->p[0])
    {
        case 'N':
        case 'n':
            if (is_lat == 0U) { return 0U; }
            positive = 1U;
            break;
        case 'S':
        case 's':
            if (is_lat == 0U) { return 0U; }
            positive = 0U;
            break;
        case 'E':
        case 'e':
            if (is_lat != 0U) { return 0U; }
            positive = 1U;
            break;
        case 'W':
        case 'w':
            if (is_lat != 0U) { return 0U; }
            positive = 0U;
            break;
        default:
            return 0U;
    }

    *out_deg = (positive != 0U) ? (deg + minutes / 60.0) : -(deg + minutes / 60.0);
    return 1U;
}

/* ---------------------------------- 语句处理 ---------------------------------- */

/**
 * @brief 解析 RMC 语句，更新定位、速度、航向、UTC 与日期。
 *
 * @param[in] fields 已切分的字段数组，字段序见下方 @note
 * @param[in] nf     字段数量，少于 10 段整句丢弃
 * @param[in] now_ms 调用方时基（ms），写入各 last_* 时间戳
 * @note 字段序：id,UTC,status,lat,uLat,lon,uLon,spd,cog,date[,mv,mvE,mode,navStatus]；
 *       前 10 段必需，其后的磁偏角与模式可缺省；status 非 A/V 直接丢弃；
 *       V 状态或 mode 为 N/E/M 时清实时定位标志、记 fix_kind 并累计 rmc_invalid，
 *       不再解析速度与航向；坐标非法时保留历史坐标但仍判非实时；
 *       速度/航向字段为空表示不可用，不按 0 处理。
 */
static void Gnss_ParseRmc(Gnss_Field_t *fields, uint8_t nf, uint32_t now_ms)
{
    Gnss_Utc_t  utc;
    Gnss_Date_t date;
    double      lat;
    double      lon;
    double      knots;
    double      cog;
    uint8_t     status;
    uint8_t     mode = 0U;

    if (nf < 10U)
    {
        s_stats.drop_field++;
        return;
    }

    status = (fields[2].n == 1U) ? fields[2].p[0] : (char)0;
    if ((status != 'A') && (status != 'V'))
    {
        s_stats.drop_field++;
        return;
    }
    if ((nf > 12U) && (fields[12].n == 1U))
    {
        mode = fields[12].p[0];
    }

    /* 时间与日期属于补充信息：该句为空时保留上一有效值，由 time_age_ms 表达新鲜度 */
    if (Gnss_ParseUtc(fields[1].p, fields[1].n, &utc) != 0U)
    {
        s_utc = utc;
        s_last_time_ms = now_ms;
        s_has_time = 1U;
    }
    if (Gnss_ParseDate(fields[9].p, fields[9].n, &date) != 0U)
    {
        s_date = date;
    }

    s_rmc_status = status;
    s_rmc_mode = mode;

    /* V 状态、N（无效）、E（推算）、M（无解但有历史位置）：本句不能确认实时定位 */
    if ((status == 'V') || (mode == 'N') || (mode == 'E') || (mode == 'M'))
    {
        s_fix_valid = 0U;
        s_fix_kind = (mode == 'E') ? GNSS_FIX_ESTIMATED : GNSS_FIX_NONE;
        s_stats.rmc_invalid++;
        return;
    }

    if ((Gnss_ParseCoord(&fields[3], &fields[4], 1U, &lat) != 0U) &&
        (Gnss_ParseCoord(&fields[5], &fields[6], 0U, &lon) != 0U))
    {
        s_lat_deg = lat;
        s_lon_deg = lon;
        s_has_position = 1U;
        s_last_position_ms = now_ms;
        s_fix_valid = 1U;
        s_fix_kind = GNSS_FIX_SATELLITE;
        s_stats.rmc_ok++;
    }
    else
    {
        /* 坐标缺失或非法：本句无法确认实时位置，历史坐标保持不变但转为历史态 */
        s_fix_valid = 0U;
        s_fix_kind = GNSS_FIX_NONE;
        s_stats.rmc_invalid++;
        return;
    }

    if (Gnss_ParseNumber(fields[7].p, fields[7].n, &knots) != 0U)
    {
        s_speed_mps = (float)(knots * (1852.0 / 3600.0));
        s_speed_valid = 1U;
    }
    else
    {
        s_speed_valid = 0U;     /* 空字段表示不可用，不能当 0 m/s */
    }

    if ((Gnss_ParseNumber(fields[8].p, fields[8].n, &cog) != 0U) &&
        (cog >= 0.0) && (cog <= 360.0))
    {
        s_course_deg = (float)cog;
        s_course_valid = 1U;
    }
    else
    {
        s_course_valid = 0U;
    }
}

/**
 * @brief 解析 GGA 语句，更新定位质量、卫星数、HDOP、海拔与 UTC。
 *
 * @param[in] fields 已切分的字段数组，字段序见下方 @note
 * @param[in] nf     字段数量，少于 10 段整句丢弃
 * @param[in] now_ms 调用方时基（ms），写入最近 UTC 时间戳
 * @note 字段序：id,UTC,lat,uLat,lon,uLon,quality,numSv,HDOP,alt,uAlt,sep,uSep,...；
 *       坐标只作交叉校验，不作为位置来源（位置统一由 RMC 提供，避免同秒两句互相覆盖）；
 *       质量因子缺失或超 0~9 即整句判废；0/6/8 视为无解或推算，不计入 gga_ok。
 */
static void Gnss_ParseGga(Gnss_Field_t *fields, uint8_t nf, uint32_t now_ms)
{
    Gnss_Utc_t utc;
    double     quality_raw;
    double     sv_raw;
    double     hdop_raw;
    double     alt_raw;
    uint8_t    quality;

    if (nf < 10U)
    {
        s_stats.drop_field++;
        return;
    }

    if (Gnss_ParseUtc(fields[1].p, fields[1].n, &utc) != 0U)
    {
        s_utc = utc;
        s_last_time_ms = now_ms;
        s_has_time = 1U;
    }

    if ((Gnss_ParseNumber(fields[6].p, fields[6].n, &quality_raw) != 0U) &&
        (quality_raw >= 0.0) && (quality_raw <= 9.0))
    {
        quality = (uint8_t)quality_raw;
    }
    else
    {
        s_stats.drop_field++;   /* 质量因子是解算判据，缺失即整句不可用 */
        return;
    }
    s_quality = quality;

    if ((Gnss_ParseNumber(fields[7].p, fields[7].n, &sv_raw) != 0U) &&
        (sv_raw >= 0.0) && (sv_raw <= 64.0))
    {
        s_satellites = (uint8_t)sv_raw;
    }

    if (Gnss_ParseNumber(fields[8].p, fields[8].n, &hdop_raw) != 0U)
    {
        s_hdop = (float)hdop_raw;
        s_hdop_valid = 1U;
    }
    else
    {
        s_hdop_valid = 0U;
    }

    if ((Gnss_ParseNumber(fields[9].p, fields[9].n, &alt_raw) != 0U) &&
        ((fields[10].n == 0U) || ((fields[10].n == 1U) && (fields[10].p[0] == 'M'))))
    {
        s_altitude_m = (float)alt_raw;
        s_altitude_valid = 1U;
    }
    else
    {
        s_altitude_valid = 0U;
    }

    /* 0=无解；6=推算；8=仿真。其余（1/2/3/4/5/7）为真实卫星解 */
    if ((quality == 0U) || (quality == 6U) || (quality == 8U))
    {
        s_fix_valid = 0U;
        s_fix_kind = (quality == 6U) ? GNSS_FIX_ESTIMATED : GNSS_FIX_NONE;
        s_stats.gga_invalid++;
        return;
    }
    s_stats.gga_ok++;
}

/**
 * @brief 校验并分发一帧完整语句。
 *
 * @param[in] flen   帧长度，不含前导 '$'，含结尾 "*CS"
 * @param[in] now_ms 调用方时基（ms），透传给语句解析函数
 * @note 先定位 '*' 并校验其位置（必须恰好占帧尾 3 字节），再异或求校验和；
 *       通过后按 talker 后三位分发 RMC/GGA，未知类型只累计 drop_unknown。
 */
static void Gnss_ProcessFrame(uint16_t flen, uint32_t now_ms)
{
    const char  *star;
    uint16_t     star_idx;
    uint16_t     i;
    uint8_t      sum = 0U;
    int          hi;
    int          lo;
    Gnss_Field_t fields[GNSS_FIELD_MAX];
    uint8_t      nf;

    if (flen < 4U)
    {
        s_stats.drop_format++;
        return;
    }

    star = (const char *)memchr(s_frame, '*', (size_t)flen);
    if (star == NULL)
    {
        s_stats.drop_format++;
        return;
    }
    star_idx = (uint16_t)(star - s_frame);
    /* 校验和段固定为 "*HH" 且必须在帧尾，多一个字符即视为格式错误 */
    if (((uint16_t)(star_idx + 3U)) != flen)
    {
        s_stats.drop_format++;
        return;
    }
    hi = Gnss_HexVal(star[1]);
    lo = Gnss_HexVal(star[2]);
    if ((hi < 0) || (lo < 0))
    {
        s_stats.drop_format++;
        return;
    }

    for (i = 0U; i < star_idx; i++)
    {
        sum ^= (uint8_t)s_frame[i];
    }
    if (sum != (uint8_t)((hi << 4) | lo))
    {
        s_stats.drop_checksum++;
        return;
    }

    s_stats.sentences++;
    s_has_sentence = 1U;
    s_last_sentence_ms = now_ms;

    nf = Gnss_Split(s_frame, star_idx, fields, (uint8_t)GNSS_FIELD_MAX);
    if ((nf == 0xFFU) || (nf == 0U) || (fields[0].n < 5U))
    {
        s_stats.drop_field++;
        return;
    }
    if ((Gnss_IsAlpha(fields[0].p[0]) == 0) || (Gnss_IsAlpha(fields[0].p[1]) == 0))
    {
        s_stats.drop_format++;
        return;
    }

    /* 按语句类型分发；talker 可为 GP/GN/BD/GL 等，不在本层限制 */
    if ((fields[0].p[2] == 'R') && (fields[0].p[3] == 'M') && (fields[0].p[4] == 'C'))
    {
        Gnss_ParseRmc(fields, nf, now_ms);
    }
    else if ((fields[0].p[2] == 'G') && (fields[0].p[3] == 'G') && (fields[0].p[4] == 'A'))
    {
        Gnss_ParseGga(fields, nf, now_ms);
    }
    else
    {
        s_stats.drop_unknown++;
    }
}

/* ----------------------------------- 对外接口 ----------------------------------- */

/**
 * @brief 清空解析状态与快照字段。
 *
 * @note 保留过期阈值 s_stale_ms 与统计 s_stats，统计清零见 Gnss_Init；
 *       不关中断，调用方需保证此时没有 Gnss_Feed 在跑。
 */
void Gnss_Reset(void)
{
    s_len = 0U;
    s_in_frame = 0U;
    s_has_sentence = 0U;
    s_has_position = 0U;
    s_has_time = 0U;
    s_lat_deg = 0.0;
    s_lon_deg = 0.0;
    s_speed_mps = 0.0f;
    s_course_deg = 0.0f;
    s_hdop = 0.0f;
    s_altitude_m = 0.0f;
    (void)memset(&s_utc, 0, sizeof(s_utc));
    (void)memset(&s_date, 0, sizeof(s_date));
    s_fix_valid = 0U;
    s_fix_kind = GNSS_FIX_NONE;
    s_quality = 0U;
    s_rmc_status = 0U;
    s_rmc_mode = 0U;
    s_satellites = 0U;
    s_hdop_valid = 0U;
    s_altitude_valid = 0U;
    s_speed_valid = 0U;
    s_course_valid = 0U;
    s_last_sentence_ms = 0U;
    s_last_position_ms = 0U;
    s_last_time_ms = 0U;
    s_seq = 0U;
}

/**
 * @brief 初始化解析器：清状态、清统计并恢复默认过期阈值。
 *
 * @note 上电后调用一次；会把 s_stale_ms 重置为 GNSS_STALE_MS_DEFAULT。
 */
void Gnss_Init(void)
{
    Gnss_Reset();
    (void)memset(&s_stats, 0, sizeof(s_stats));
    s_stale_ms = GNSS_STALE_MS_DEFAULT;
}

/**
 * @brief 喂入一段字节流，内部完成找帧、校验与解析。
 *
 * @param[in] data   字节流起始地址，允许任意切分边界
 * @param[in] len    字节数，0 表示空调用
 * @param[in] now_ms 调用方时基（ms），用于新鲜度判定，本层不读系统时钟
 * @note 可一次送多句；缓冲存满 GNSS_SENTENCE_MAX-1 字节后再收字节即判超长，
 *       整帧丢弃并等待下一个 '$'；写入期间 s_seq 为奇数，读侧据此重试；不可重入。
 */
void Gnss_Feed(const uint8_t *data, uint16_t len, uint32_t now_ms)
{
    uint16_t i;
    char     c;
    uint16_t flen;

    if ((data == NULL) || (len == 0U))
    {
        return;
    }

    s_seq++;    /* 进入写入临界，读侧看到奇数序号会重试 */

    for (i = 0U; i < len; i++)
    {
        c = (char)data[i];
        s_stats.rx_bytes++;

        if (c == '$')
        {
            if (s_len > 0U)
            {
                s_stats.resync++;   /* 上一句没等到行尾就来了新句首：放弃半帧 */
            }
            s_in_frame = 1U;
            s_len = 0U;
            continue;
        }

        if (s_in_frame == 0U)
        {
            continue;               /* 帧外噪声直接丢，不影响同步 */
        }

        if ((c == '\r') || (c == '\n'))
        {
            flen = s_len;
            s_in_frame = 0U;
            s_len = 0U;
            if (flen >= 4U)
            {
                Gnss_ProcessFrame(flen, now_ms);
            }
            else if (flen > 0U)
            {
                s_stats.drop_format++;
            }
            continue;
        }

        if ((c < 0x20) || (c > 0x7E))
        {
            /* 非可打印字节：本帧已不可信，丢弃并等待下一个 '$' */
            s_stats.drop_format++;
            s_stats.resync++;
            s_in_frame = 0U;
            s_len = 0U;
            continue;
        }

        if (s_len >= (uint16_t)(GNSS_SENTENCE_MAX - 1U))
        {
            s_stats.drop_overlong++;
            s_in_frame = 0U;
            s_len = 0U;
            continue;
        }
        s_frame[s_len] = c;
        s_len++;
    }

    s_stats.pending = s_len;
    s_seq++;    /* 退出写入临界 */
}

/**
 * @brief 取一份一致的解析快照，并计算新鲜度与有效性。
 *
 * @param[out] out    快照输出，函数内先整体清零再逐字段填充
 * @param[in]  now_ms 调用方时基（ms），用于计算各 *_age_ms
 * @return 1 快照一致且已填好；0 out 为空或连续 4 次重试仍撞上写入
 * @note 用 s_seq 奇偶与前后比对做无锁重试；无历史数据时 age 为 0xFFFFFFFF；
 *       未定位时速度/航向强制置无效，从未拿到坐标时不返回伪造的 0,0。
 */
uint8_t Gnss_GetSnapshot(Gnss_Snapshot_t *out, uint32_t now_ms)
{
    uint8_t  tries;
    uint8_t  ok = 0U;
    uint32_t seq;

    if (out == NULL)
    {
        return 0U;
    }

    for (tries = 0U; tries < 4U; tries++)
    {
        seq = s_seq;
        if ((seq & 1U) != 0U)
        {
            continue;   /* 正在写入，重试 */
        }

        (void)memset(out, 0, sizeof(*out));
        out->fix_kind = s_fix_kind;
        out->quality = s_quality;
        out->rmc_status = s_rmc_status;
        out->rmc_mode = s_rmc_mode;
        out->satellites = s_satellites;
        out->hdop_valid = s_hdop_valid;
        out->altitude_valid = s_altitude_valid;
        out->speed_valid = s_speed_valid;
        out->course_valid = s_course_valid;
        out->latitude_deg = s_lat_deg;
        out->longitude_deg = s_lon_deg;
        out->speed_mps = s_speed_mps;
        out->course_deg = s_course_deg;
        out->hdop = s_hdop;
        out->altitude_m = s_altitude_m;
        out->utc = s_utc;
        out->date = s_date;

        if (s_seq == seq)
        {
            ok = 1U;
            break;
        }
    }

    if (ok == 0U)
    {
        return 0U;
    }

    /* 新鲜度统一在这里计算，避免快照里出现“写入时刻的年龄” */
    out->rx_age_ms = (s_has_sentence != 0U)
                     ? (uint32_t)(now_ms - s_last_sentence_ms) : 0xFFFFFFFFU;
    out->position_age_ms = (s_has_position != 0U)
                           ? (uint32_t)(now_ms - s_last_position_ms) : 0xFFFFFFFFU;
    out->time_age_ms = (s_has_time != 0U)
                       ? (uint32_t)(now_ms - s_last_time_ms) : 0xFFFFFFFFU;

    out->link_alive = ((s_has_sentence != 0U) && (out->rx_age_ms <= s_stale_ms)) ? 1U : 0U;

    /* 实时定位 = 最近解析判为有效 + 有合法坐标 + 未超过过期阈值 */
    out->fix_valid = ((s_fix_valid != 0U) && (s_has_position != 0U) &&
                      (out->position_age_ms <= s_stale_ms)) ? 1U : 0U;
    out->position_valid = out->fix_valid;
    out->historical = ((s_has_position != 0U) && (out->position_valid == 0U)) ? 1U : 0U;

    if (s_has_position == 0U)
    {
        /* 从未拿到过坐标：不提供 0,0 这种“看似有效”的值 */
        out->latitude_deg = 0.0;
        out->longitude_deg = 0.0;
    }
    if (out->fix_valid == 0U)
    {
        /* 无实时解时速度/航向不可宣称有效，数值保留供显示“上次值 + 历史标记” */
        out->speed_valid = 0U;
        out->course_valid = 0U;
    }

    return 1U;
}

/**
 * @brief 读取解析统计计数器副本。
 *
 * @param[out] out 统计输出，out 为空时直接返回
 * @note 结构体整体赋值非原子，可能取到写入过程中的瞬时值，仅供观察与排障。
 */
void Gnss_GetStats(Gnss_Stats_t *out)
{
    if (out == NULL)
    {
        return;
    }
    *out = s_stats;
}

/**
 * @brief 设置定位与链路的过期阈值。
 *
 * @param[in] stale_ms 过期阈值（ms），传 0 时恢复 GNSS_STALE_MS_DEFAULT
 * @note 同一阈值同时用于 rx_age_ms 与 position_age_ms 的判定。
 */
void Gnss_SetStaleMs(uint32_t stale_ms)
{
    s_stale_ms = (stale_ms == 0U) ? GNSS_STALE_MS_DEFAULT : stale_ms;
}

/**
 * @brief 读取当前过期阈值。
 *
 * @return 过期阈值（ms），默认 GNSS_STALE_MS_DEFAULT
 */
uint32_t Gnss_GetStaleMs(void)
{
    return s_stale_ms;
}

/* ------------------------------------ 自测 ------------------------------------ */

#define GNSS_ST_TOL_DEG     1e-6    /* 约 0.1 m，足以判定度分转换正确 */
#define GNSS_ST_TOL_MPS     1e-4
#define GNSS_ST_TOL_DEG_C   1e-3

/**
 * @brief 判断两个 double 的绝对差是否在容差内。
 *
 * @param[in] a   被测值
 * @param[in] b   参考值
 * @param[in] tol 允许的绝对误差，须非负
 * @return 1 差值不超过 tol；0 超出容差
 * @note 仅自测使用，不处理 NaN/Inf。
 */
static uint8_t Gnss_CloseTo(double a, double b, double tol)
{
    double d = a - b;
    if (d < 0.0)
    {
        d = -d;
    }
    return (d <= tol) ? 1U : 0U;
}

/**
 * @brief 运行解析器自测用例集。
 *
 * @param[out] fail_mask 失败用例位图，bit n 对应用例 n；允许传 NULL
 * @return 1 全部用例通过；0 存在失败用例
 * @note 默认不自动运行，由 APP_GNSS_SELFTEST_ENABLE 或调试入口调用；会改写全局解析状态，
 *       结束时复位并恢复默认过期阈值，勿与 Gnss_Feed 并发调用。用例位定义：
 *       0 整句 RMC；1 同一句按 3 字节切片；2 GGA 与 RMC 连续两句；
 *       3 校验和错误；4 V 状态且坐标为空；5 GGA 质量 0；6 200 字节超长语句；
 *       7 GN talker；8 南纬/西经；9 超阈值转历史态；10 模式 E 推算；11 半帧后补全。
 */
uint8_t Gnss_SelfTest(uint32_t *fail_mask)
{
    static const char rmc_full[] =
        "$GPRMC,235316.000,A,2959.9925,S,12000.0090,E,0.009,75.020,020711,,,A*45\r\n";
    static const char gga_full[] =
        "$GPGGA,235316.000,2959.9925,S,12000.0090,E,1,06,1.21,62.77,M,0.00,M,,*7B\r\n";
    static const char gga_nofix[] =
        "$GPGGA,235318.000,2959.9925,S,12000.0090,E,0,00,99.99,62.77,M,0.00,M,,*40\r\n";
    static const char rmc_void[] =
        "$GPRMC,235318.000,V,,,,,,,020711,,,N*46\r\n";
    static const char rmc_gn[] =
        "$GNRMC,235319.000,A,2959.9925,S,12000.0090,E,0.009,75.020,020711,,,A*54\r\n";
    static const char rmc_west[] =
        "$GPRMC,120000.000,A,3959.9925,N,12000.0090,W,1.000,270.000,020711,,,A*75\r\n";
    static const char rmc_est[] =
        "$GPRMC,235321.000,A,2959.9925,S,12000.0090,E,0.500,90.000,020711,,,E*40\r\n";
    static const char rmc_bad[] =
        "$GPRMC,235316.000,A,2959.9925,S,12000.0090,E,0.009,75.020,020711,,,A*00\r\n";

    Gnss_Snapshot_t snap;
    Gnss_Stats_t    st;
    uint32_t        fail = 0U;
    uint32_t        before;
    uint16_t        i;
    uint16_t        n;

    /* 用例 0：整句 RMC */
    Gnss_Reset();
    (void)memset(&s_stats, 0, sizeof(s_stats));
    Gnss_Feed((const uint8_t *)rmc_full, (uint16_t)strlen(rmc_full), 1000U);
    (void)Gnss_GetSnapshot(&snap, 1000U);
    if ((snap.position_valid != 1U) || (snap.fix_valid != 1U) ||
        (snap.fix_kind != GNSS_FIX_SATELLITE) || (snap.rmc_status != 'A') ||
        (snap.utc.valid != 1U) || (snap.utc.hour != 23U) || (snap.utc.minute != 53U) ||
        (snap.utc.second != 16U) || (snap.date.valid != 1U) || (snap.date.year != 2007U) ||
        (Gnss_CloseTo(snap.latitude_deg, -29.999875, GNSS_ST_TOL_DEG) == 0U) ||
        (Gnss_CloseTo(snap.longitude_deg, 120.000150, GNSS_ST_TOL_DEG) == 0U) ||
        (snap.speed_valid != 1U) ||
        (Gnss_CloseTo((double)snap.speed_mps, 0.00463, GNSS_ST_TOL_MPS) == 0U) ||
        (snap.course_valid != 1U) ||
        (Gnss_CloseTo((double)snap.course_deg, 75.020, GNSS_ST_TOL_DEG_C) == 0U))
    {
        fail |= (1UL << 0);
    }

    /* 用例 1：按 3 字节切片喂同一句 */
    Gnss_Reset();
    n = (uint16_t)strlen(rmc_full);
    for (i = 0U; i < n; i = (uint16_t)(i + 3U))
    {
        uint16_t left = (uint16_t)(n - i);
        Gnss_Feed((const uint8_t *)&rmc_full[i], (left > 3U) ? 3U : left, 2000U);
    }
    (void)Gnss_GetSnapshot(&snap, 2000U);
    if ((snap.position_valid != 1U) ||
        (Gnss_CloseTo(snap.latitude_deg, -29.999875, GNSS_ST_TOL_DEG) == 0U) ||
        (Gnss_CloseTo(snap.longitude_deg, 120.000150, GNSS_ST_TOL_DEG) == 0U))
    {
        fail |= (1UL << 1);
    }

    /* 用例 2：GGA + RMC 连续两句（同一秒，RMC 提供位置、GGA 提供质量） */
    Gnss_Reset();
    (void)memset(&s_stats, 0, sizeof(s_stats));
    Gnss_Feed((const uint8_t *)gga_full, (uint16_t)strlen(gga_full), 3000U);
    Gnss_Feed((const uint8_t *)rmc_full, (uint16_t)strlen(rmc_full), 3000U);
    (void)Gnss_GetSnapshot(&snap, 3000U);
    (void)Gnss_GetStats(&st);
    if ((snap.position_valid != 1U) || (snap.satellites != 6U) ||
        (snap.hdop_valid != 1U) || (Gnss_CloseTo((double)snap.hdop, 1.21, 1e-3) == 0U) ||
        (snap.altitude_valid != 1U) ||
        (Gnss_CloseTo((double)snap.altitude_m, 62.77, 1e-2) == 0U) ||
        (st.gga_ok != 1U) || (st.rmc_ok != 1U) || (st.sentences != 2U))
    {
        fail |= (1UL << 2);
    }

    /* 用例 3：校验和错误 —— 不应改变定位，只累计 drop_checksum */
    Gnss_Reset();
    Gnss_Feed((const uint8_t *)rmc_full, (uint16_t)strlen(rmc_full), 1000U);
    (void)Gnss_GetStats(&st);
    before = st.drop_checksum;
    Gnss_Feed((const uint8_t *)rmc_bad, (uint16_t)strlen(rmc_bad), 3500U);
    (void)Gnss_GetStats(&st);
    (void)Gnss_GetSnapshot(&snap, 3500U);
    if ((st.drop_checksum != (before + 1U)) || (snap.position_valid != 1U))
    {
        fail |= (1UL << 3);
    }

    /* 用例 4：V 状态 + 空坐标字段 */
    Gnss_Reset();
    Gnss_Feed((const uint8_t *)rmc_void, (uint16_t)strlen(rmc_void), 1000U);
    (void)Gnss_GetSnapshot(&snap, 1000U);
    if ((snap.position_valid != 0U) || (snap.fix_valid != 0U) ||
        (snap.speed_valid != 0U) || (snap.course_valid != 0U) ||
        (snap.historical != 0U) || (snap.latitude_deg != 0.0) || (snap.longitude_deg != 0.0))
    {
        fail |= (1UL << 4);
    }

    /* 用例 5：GGA 质量 0 */
    Gnss_Reset();
    Gnss_Feed((const uint8_t *)gga_nofix, (uint16_t)strlen(gga_nofix), 1000U);
    (void)Gnss_GetSnapshot(&snap, 1000U);
    if ((snap.fix_valid != 0U) || (snap.position_valid != 0U) || (snap.fix_kind != GNSS_FIX_NONE))
    {
        fail |= (1UL << 5);
    }

    /* 用例 6：超长语句（'$' + 200 字节填充）后仍可同步到下一句 */
    Gnss_Reset();
    (void)memset(&s_stats, 0, sizeof(s_stats));
    Gnss_Feed((const uint8_t *)"$", 1U, 1000U);
    for (i = 0U; i < 200U; i++)
    {
        uint8_t junk = (uint8_t)'A';
        Gnss_Feed(&junk, 1U, 1000U);
    }
    Gnss_Feed((const uint8_t *)"\r\n", 2U, 1000U);
    Gnss_Feed((const uint8_t *)rmc_full, (uint16_t)strlen(rmc_full), 1000U);
    (void)Gnss_GetSnapshot(&snap, 1000U);
    (void)Gnss_GetStats(&st);
    if ((st.drop_overlong == 0U) || (snap.position_valid != 1U))
    {
        fail |= (1UL << 6);
    }

    /* 用例 7：GN talker */
    Gnss_Reset();
    Gnss_Feed((const uint8_t *)rmc_gn, (uint16_t)strlen(rmc_gn), 1000U);
    (void)Gnss_GetSnapshot(&snap, 1000U);
    if ((snap.position_valid != 1U) ||
        (Gnss_CloseTo(snap.latitude_deg, -29.999875, GNSS_ST_TOL_DEG) == 0U))
    {
        fail |= (1UL << 7);
    }

    /* 用例 8：北纬 + 西经 */
    Gnss_Reset();
    Gnss_Feed((const uint8_t *)rmc_west, (uint16_t)strlen(rmc_west), 1000U);
    (void)Gnss_GetSnapshot(&snap, 1000U);
    if ((Gnss_CloseTo(snap.latitude_deg, 39.999875, GNSS_ST_TOL_DEG) == 0U) ||
        (Gnss_CloseTo(snap.longitude_deg, -120.000150, GNSS_ST_TOL_DEG) == 0U) ||
        (Gnss_CloseTo((double)snap.course_deg, 270.0, GNSS_ST_TOL_DEG_C) == 0U))
    {
        fail |= (1UL << 8);
    }

    /* 用例 9：过期后转历史态，坐标保留但不再声称有效 */
    Gnss_Reset();
    Gnss_SetStaleMs(GNSS_STALE_MS_DEFAULT);
    Gnss_Feed((const uint8_t *)rmc_full, (uint16_t)strlen(rmc_full), 1000U);
    (void)Gnss_GetSnapshot(&snap, (uint32_t)(1000U + GNSS_STALE_MS_DEFAULT + 1U));
    if ((snap.fix_valid != 0U) || (snap.position_valid != 0U) || (snap.historical != 1U) ||
        (snap.link_alive != 0U) ||
        (Gnss_CloseTo(snap.latitude_deg, -29.999875, GNSS_ST_TOL_DEG) == 0U))
    {
        fail |= (1UL << 9);
    }

    /* 用例 10：模式 E（推算） */
    Gnss_Reset();
    Gnss_Feed((const uint8_t *)rmc_est, (uint16_t)strlen(rmc_est), 1000U);
    (void)Gnss_GetSnapshot(&snap, 1000U);
    if ((snap.fix_kind != GNSS_FIX_ESTIMATED) || (snap.position_valid != 0U) ||
        (snap.rmc_mode != 'E'))
    {
        fail |= (1UL << 10);
    }

    /* 用例 11：半帧后补全 */
    Gnss_Reset();
    n = (uint16_t)strlen(rmc_full);
    Gnss_Feed((const uint8_t *)rmc_full, (uint16_t)(n / 2U), 1000U);
    (void)Gnss_GetStats(&st);
    before = st.pending;
    Gnss_Feed((const uint8_t *)&rmc_full[n / 2U], (uint16_t)(n - (n / 2U)), 1000U);
    (void)Gnss_GetSnapshot(&snap, 1000U);
    if ((before == 0U) || (snap.position_valid != 1U))
    {
        fail |= (1UL << 11);
    }

    if (fail_mask != NULL)
    {
        *fail_mask = fail;
    }
    Gnss_Reset();
    Gnss_SetStaleMs(GNSS_STALE_MS_DEFAULT);
    return (fail == 0U) ? 1U : 0U;
}

/************************ (C) COPYRIGHT *****END OF FILE****/

/**
  ******************************************************************************
  * @file    Iap_Meta.h
  * @brief   IAP 升级元数据（片内 Flash S4 追加日志）读写接口
  * @author  DSH
  * @date    2026-12-08
  *
  * 供 Boot 与 APP 两个工程共用：Boot 在安装前后判定与提交，APP 在运行稳定后
  * 调 healthy（本轮只约定接口，默认不启用）。依赖 iap_layout.h，不依赖 RTOS/外设。
  *
  * 记录（128 字节定长）的写入与校验顺序：
  *   1. 槽的定位：扫描 S4，取第一个首字仍为 0xFFFFFFFF 的槽，即“未占用”槽；
  *   2. 先写 word0（magic）——这一笔落下后该槽即被占用，即使后面掉电，
  *      追加指针也不会再回到这个槽（避免在半条记录上重写引发 PGERR）；
  *   3. 再写 word1~word16（状态、长度、SHA-256、CRC32 等）；
  *   4. 再写 word18~word31（保留区清零）；
  *   5. 最后写 word17（commit 字）——这是提交点，写完才可能被判有效。
  *
  * 因此“残缺写入”的形状是可识别的：
  *   - magic 未写（全 0xFF）        → 空槽，可追加；
  *   - magic 已写、commit 未写      → 半条记录，校验必失败，只会被跳过；
  *   - magic/commit 都在、CRC32 不符 → 位翻转或掉电撕裂，同样被跳过。
  * 由于只有 commit 落笔后才算提交，任何时刻掉电都只能看到“旧记录 + 一条无用槽”，
  * 不会读到处于中间状态却被当作有效的记录。
  *
  * 擦除策略：只追加、不原地改写；2048 → 512 条槽用满才整扇区擦一次（约 0.5~1 s，
  * S4 是单个 64 KB 扇区）。擦除会连同旧记录一起丢掉，所以 Boot 只在“运行区镜像
  * 仍然完整”的安全时机主动调用 Iap_Meta_Compact()（见下），扇区满时的兜底擦除
  * 也只在 Save 内部发生，并立即回写当前最新记录。
  ******************************************************************************
  */

#ifndef __IAP_META_H
#define __IAP_META_H

#include <stdint.h>
#include "iap_layout.h"

/** @brief 记录魔数：小端写入 Flash 后字节序列为 "MIAP" */
#define IAP_META_MAGIC            0x5041494DUL

/** @brief 提交字：小端字节序列 "COMT"，必须是记录里最后一个写入的字 */
#define IAP_META_COMMIT           0x544D4F43UL

/** @brief 单条记录字节数（32 个字，按字编程） */
#define IAP_META_RECORD_SIZE      128U

/** @brief 元数据区槽数（64 KB / 128 B = 512） */
#define IAP_META_SLOT_COUNT       (IAP_META_SIZE / IAP_META_RECORD_SIZE)

/** @brief 记录内 CRC32 覆盖长度：magic 起到 sha256 结束（前 64 字节） */
#define IAP_META_CRC_LEN          64U

/** @brief 记录内 commit 字所在偏移 */
#define IAP_META_COMMIT_OFFSET    68U

/** @brief 单条记录的字数 */
#define IAP_META_WORDS            (IAP_META_RECORD_SIZE / 4U)

/** @brief 擦除后的 Flash 内容 */
#define IAP_META_ERASED           0xFFFFFFFFUL

/** @brief 记录 flags 位定义 */
#define IAP_META_FLAG_VERIFY_ON_BOOT  0x01U  /* 启动时复核运行区 SHA-256 */
#define IAP_META_FLAG_HEALTHY         0x02U  /* APP 已上报健康（待启用） */
#define IAP_META_FLAG_SERIAL_RESCUE   0x04U  /* 请求留在 Boot 等串口救援（预留） */

/**
  * @brief 启动/安装状态字
  * @note  Boot 只按状态决定“装 / 不装 / 跳 / 驻留”，不推断隐含动作。
  */
typedef enum
{
    IAP_META_STATE_IDLE       = 0U,  /* 空闲：无升级请求，按已装镜像启动 */
    IAP_META_STATE_PENDING    = 1U,  /* 候选就绪，等待 Boot 安装 */
    IAP_META_STATE_INSTALLING = 2U,  /* 安装进行中，progress = 已校验落盘的字节数 */
    IAP_META_STATE_INSTALLED  = 3U,  /* 安装完成且整镜像 SHA-256 复核通过 */
    IAP_META_STATE_FAILED     = 4U,  /* 安装失败（可凭保留的候选区重试） */
    IAP_META_STATE_REJECTED   = 5U,  /* 候选被拒绝（超长/哈希不符/向量非法），不再重试 */
    IAP_META_STATE_MAINT      = 6U   /* 维护：无可信镜像，禁止跳转，电机保持 SafeOff */
} Iap_Meta_State_t;

/** @brief 元数据操作返回码 */
typedef enum
{
    IAP_META_OK        = 0U,  /* 成功 */
    IAP_META_NOT_FOUND = 1U,  /* 没有一条有效记录（空片或已损坏） */
    IAP_META_ERASE_ERR = 2U,  /* 扇区擦除失败 */
    IAP_META_WRITE_ERR = 3U,  /* 编程失败或回读不一致 */
    IAP_META_PARAM_ERR = 4U   /* 入参非法 */
} Iap_Meta_Status_t;

/**
  * @brief 单条元数据记录
  * @note  字段顺序即 Flash 内字节顺序；改动必须同步 Boot/Tools/iap_meta_gen.py
  *        与联调文档里的记录表，否则 PC 侧生成的记录会被 Boot 判为无效。
  */
typedef struct
{
    uint32_t magic;        /* +0   IAP_META_MAGIC */
    uint16_t seq;          /* +4   单调序号，取最大者为最新 */
    uint8_t  state;        /* +6   Iap_Meta_State_t */
    uint8_t  flags;        /* +7   IAP_META_FLAG_* */
    uint32_t image_len;    /* +8   镜像字节数（1 ~ IAP_IMAGE_MAX_LEN） */
    uint32_t image_addr;   /* +12  镜像链接地址，必须等于 IAP_APP_START */
    uint32_t version;      /* +16  镜像版本号（数值化，便于比较） */
    uint32_t progress;     /* +20  已安装字节数，按扇区边界落盘 */
    uint32_t source_addr;  /* +24  候选镜像存放地址，应等于 IAP_CAND_START */
    uint16_t boot_try;     /* +28  试运行次数（boot_try 接口预留） */
    uint16_t healthy_seq;  /* +30  上报健康时的记录序号（healthy 接口预留） */
    uint8_t  sha256[32];   /* +32  镜像 SHA-256 */
    uint32_t crc32;        /* +64  前 64 字节的 CRC32 */
    uint32_t commit;       /* +68  IAP_META_COMMIT，最后写入 */
    uint8_t  reserved[56]; /* +72  保留，写 0 */
} Iap_Meta_Record_t;

/* 布局由 Flash 编程粒度与 PC 工具共同决定，编译期拦住误改 */
typedef char Iap_Meta_RecordSizeCheck_t[(sizeof(Iap_Meta_Record_t) == IAP_META_RECORD_SIZE) ? 1 : -1];

/**
  * @brief  CRC32（IEEE 802.3：多项式 0xEDB88320，初值/末异或 0xFFFFFFFF）
  * @param  data 数据首地址
  * @param  len  字节数
  * @retval 校验值（与 Python binascii.crc32 一致）
  */
uint32_t Iap_Meta_Crc32(const void *data, uint32_t len);

/**
  * @brief  判断一条记录是否有效（magic + commit + CRC32 三者都过）
  * @param  rec 记录指针
  * @retval 1 有效，0 无效
  */
uint8_t Iap_Meta_IsValid(const Iap_Meta_Record_t *rec);

/**
  * @brief  读取最新一条有效记录
  * @param  out 输出记录，允许为 NULL（仅判存在）
  * @retval Iap_Meta_Status_t
  * @note   只读，不改 Flash；最坏扫描 64 KB，Boot 启动路径可直接调用
  */
Iap_Meta_Status_t Iap_Meta_Load(Iap_Meta_Record_t *out);

/**
  * @brief  追加一条记录（自动填 magic/seq/commit/crc32）
  * @param  rec 待写入记录（state/flags/image_len/... 由调用方填）
  * @retval Iap_Meta_Status_t
  * @note   写完回读逐字节比对；槽满时整扇区擦除后从槽 0 重写
  */
Iap_Meta_Status_t Iap_Meta_Save(const Iap_Meta_Record_t *rec);

/**
  * @brief  整片擦除 S4 并写入一条 IDLE 记录（seq = 0）
  * @retval Iap_Meta_Status_t
  */
Iap_Meta_Status_t Iap_Meta_Format(void);

/**
  * @brief  统计仍可追加的空槽数
  * @retval 空槽数（0 表示必须 Compact 或由 Save 兜底擦除）
  */
uint32_t Iap_Meta_FreeSlots(void);

/**
  * @brief  压缩日志：保留最新有效记录，整扇区擦除后以 seq=0 重写
  * @retval Iap_Meta_Status_t
  * @note   擦除到重写之间约 0.5~1 s 的无记录窗口；调用方必须保证此时运行区
  *         镜像完整（Boot 只在启动校验通过后或安装开始前调用），这样万一下电
  *         退化为“无元数据 + 正常镜像”，仍能启动，不会跳进半写镜像。
  */
Iap_Meta_Status_t Iap_Meta_Compact(void);

/**
  * @brief  把状态字翻成短字符串，供 Boot 串口判读
  * @param  state Iap_Meta_State_t 取值
  * @retval 常量字符串，未知值返回 "?"
  */
const char *Iap_Meta_StateName(uint8_t state);

/**
  * @brief  boot_try 接口（预留）：把最新记录的 boot_try 加 1
  * @retval 无
  * @note   本轮不启用：等 APP 配套“启动确认”后再由 Boot 在跳转前调用。
  */
void Iap_Meta_MarkBootTry(void);

/**
  * @brief  healthy 接口（预留）：置健康位并记下当时序号
  * @retval 无
  * @note   本轮不启用：APP 稳定运行后调用（见 User/APP/app_Boot.c）。
  */
void Iap_Meta_MarkHealthy(void);

#endif /* __IAP_META_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

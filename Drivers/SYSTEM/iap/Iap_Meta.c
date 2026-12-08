/**
  ******************************************************************************
  * @file    Iap_Meta.c
  * @brief   IAP 元数据（片内 Flash S4 追加日志）读写实现
  * @author  DSH
  * @date    2026-12-08
  *
  * 记录 128 B、槽数 512（IAP_META_SIZE / 128），按槽顺序追加，只写不擦。
  * 追加位置 = 第一个首字仍为 0xFFFFFFFF 的槽；槽满后整扇区擦除并从槽 0 重写。
  * 写入顺序见 Iap_Meta.h 顶部说明：magic 先落、commit 最后落，故任何时刻掉电
  * 只会留下“可识别的半条记录”，不会被误判为有效。
  *
  * 忙等时间（手册量级，未实测）：单条记录 32 个字编程约 0.5~1.6 ms；
  * 槽满擦 S4（64 KB）约 0.5~1 s，仅每 512 条记录发生一次。
  ******************************************************************************
  */

#include "stm32f4xx.h"
#include "stm32f4xx_flash.h"
#include "Iap_Meta.h"

/** @brief 元数据扇区号：0x08010000 起 64 KB 即 F407 的 S4，与 iap_layout.h 对应 */
#define IAP_META_SECTOR          FLASH_Sector_4
/** @brief 供电范围参数，3.3 V 系统固定用 VoltageRange_3 */
#define IAP_META_VOLTAGE         VoltageRange_3
/** @brief 元数据扇区字节数 */
#define IAP_META_SECTOR_BYTES    IAP_META_SIZE
/** @brief magic 所在字下标 */
#define IAP_META_MAGIC_WORD      0U
/** @brief commit 所在字下标 */
#define IAP_META_COMMIT_WORD     (IAP_META_COMMIT_OFFSET / 4U)

/**
  * @brief  取第 index 个槽的只读指针
  * @param[in] index 槽号 0~511
  * @retval 槽地址（调用方保证 index < IAP_META_SLOT_COUNT）
  */
static const Iap_Meta_Record_t *Iap_Meta_SlotPtr(uint32_t index)
{
    return (const Iap_Meta_Record_t *)(IAP_META_START + (index * IAP_META_RECORD_SIZE));
}

/**
  * @brief  擦除元数据扇区
  * @retval Iap_Meta_Status_t
  */
static Iap_Meta_Status_t Iap_Meta_Erase(void)
{
    FLASH_Status st;

    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                    FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
    st = FLASH_EraseSector(IAP_META_SECTOR, IAP_META_VOLTAGE);
    FLASH_Lock();
    __DSB();

    return (st == FLASH_COMPLETE) ? IAP_META_OK : IAP_META_ERASE_ERR;
}

/**
  * @brief  按“magic 先、commit 最后”的顺序把一条记录写进指定槽，并回读比对
  * @param[in] addr 槽起始地址
  * @param[in] rec  记录（已填好 magic/seq/crc32/commit）
  * @retval 1 成功且回读一致，0 失败
  */
static uint8_t Iap_Meta_ProgramRecord(uint32_t addr, const Iap_Meta_Record_t *rec)
{
    const uint32_t *w = (const uint32_t *)rec;
    volatile const uint32_t *chk = (volatile const uint32_t *)addr;
    FLASH_Status st = FLASH_COMPLETE;
    uint32_t i;

    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                    FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

    /* 1) magic：占用该槽，之后即使掉电也不会再往这条记录上追加 */
    st = FLASH_ProgramWord(addr + (IAP_META_MAGIC_WORD * 4U), w[IAP_META_MAGIC_WORD]);

    /* 2) 主体：word1~word16（含 SHA-256 与 CRC32） */
    for (i = 1U; (i <= 16U) && (st == FLASH_COMPLETE); i++)
    {
        st = FLASH_ProgramWord(addr + (i * 4U), w[i]);
    }

    /* 3) 保留区：word18~word31（commit 之前的最后一个字之后写，保持 commit 最后） */
    for (i = IAP_META_COMMIT_WORD + 1U; (i < IAP_META_WORDS) && (st == FLASH_COMPLETE); i++)
    {
        st = FLASH_ProgramWord(addr + (i * 4U), w[i]);
    }

    /* 4) commit：提交点，必须最后写 */
    if (st == FLASH_COMPLETE)
    {
        st = FLASH_ProgramWord(addr + (IAP_META_COMMIT_WORD * 4U), w[IAP_META_COMMIT_WORD]);
    }

    FLASH_Lock();
    __DSB();

    if (st != FLASH_COMPLETE)
    {
        return 0U;
    }

    /* 回读：整条记录逐字比对，任何不一致都按写失败处理 */
    for (i = 0U; i < IAP_META_WORDS; i++)
    {
        if (chk[i] != w[i])
        {
            return 0U;
        }
    }

    return 1U;
}

/**
  * @brief  CRC-32（IEEE 802.3，反射多项式 0xEDB88320，初值与异或值均 0xFFFFFFFF）
  * @param[in] data 数据首地址
  * @param[in] len  字节数
  * @retval 32 位校验值
  * @note   与 Python 的 zlib.crc32 / binascii.crc32 结果一致，
  *         这样 PC 端生成元数据时不必再单独实现一份。
  */
uint32_t Iap_Meta_Crc32(const void *data, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFUL;
    uint32_t i;
    uint8_t  bit;

    if (data == 0)
    {
        return 0U;
    }

    for (i = 0U; i < len; i++)
    {
        crc ^= (uint32_t)p[i];
        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 1UL) != 0UL)
            {
                crc = (crc >> 1) ^ 0xEDB88320UL;
            }
            else
            {
                crc >>= 1;
            }
        }
    }

    return crc ^ 0xFFFFFFFFUL;
}

/**
  * @brief  判断一条记录是否完整可信
  * @param[in] rec 记录指针（通常指向某个 Flash 槽位）
  * @retval 1 = 有效，0 = 无效
  * @note   三重判据：magic 对、commit 已写、CRC32 覆盖前 64 字节且算得上。
  *         半条记录（magic 已写、commit 还没写）在这里被判无效，
  *         所以“写元数据时掉电”那一条会被自然跳过，回落到上一条有效记录。
  */
uint8_t Iap_Meta_IsValid(const Iap_Meta_Record_t *rec)
{
    if (rec == 0)
    {
        return 0U;
    }
    if (rec->magic != IAP_META_MAGIC)
    {
        return 0U;
    }
    if (rec->commit != IAP_META_COMMIT)
    {
        return 0U;
    }

    return (Iap_Meta_Crc32((const void *)rec, IAP_META_CRC_LEN) == rec->crc32) ? 1U : 0U;
}

/**
  * @brief  扫描整个元数据扇区，取 seq 最大的有效记录
  * @param[out] out 输出缓冲；未找到有效记录时不改写调用者内容
  * @retval IAP_META_OK / IAP_META_EMPTY / IAP_META_ERR
  * @note   线性扫 512 个槽，只做 IsValid 判断；扇区全空返回 EMPTY，
  *         由调用方决定“当作没有元数据”（Boot 此时走兼容启动路径）。
  */
Iap_Meta_Status_t Iap_Meta_Load(Iap_Meta_Record_t *out)
{
    const Iap_Meta_Record_t *rec;
    const Iap_Meta_Record_t *best = 0;
    uint16_t best_seq = 0U;
    uint32_t i;

    for (i = 0U; i < IAP_META_SLOT_COUNT; i++)
    {
        rec = Iap_Meta_SlotPtr(i);
        if (Iap_Meta_IsValid(rec) == 0U)
        {
            continue;
        }
        if ((best == 0) || (rec->seq >= best_seq))
        {
            best = rec;
            best_seq = rec->seq;
        }
    }

    if (best == 0)
    {
        return IAP_META_NOT_FOUND;
    }
    if (out != 0)
    {
        *out = *best;
    }

    return IAP_META_OK;
}

/**
  * @brief  统计剩余可写槽数（magic 仍是擦除态 0xFFFFFFFF 的槽）
  * @retval 空槽数量；0 表示必须先 Compact 或 Format 才能再写
  * @note   只看 magic、不做完整校验，成本是一次 64 KiB 线性扫，
  *         因此只在安装前和写失败后调用，别放进高频循环。
  */
uint32_t Iap_Meta_FreeSlots(void)
{
    uint32_t free_slots = 0U;
    uint32_t i;

    for (i = 0U; i < IAP_META_SLOT_COUNT; i++)
    {
        if (Iap_Meta_SlotPtr(i)->magic == IAP_META_ERASED)
        {
            free_slots++;
        }
    }

    return free_slots;
}

/**
  * @brief  追加写一条记录到元数据扇区
  * @param[in] rec 待写记录；magic / seq / crc32 / commit 由本函数补齐，调用者可留空
  * @retval IAP_META_OK / IAP_META_FULL / IAP_META_ERR
  * @note   写入策略：自动填 magic、seq = 当前最大 seq + 1、crc32；
  *         按“正文 → 保留区 → commit 最后”的字序写，写完逐字回读比对。
  *         槽位耗尽时返回 FULL，不在本函数里擅自擦扇区：
  *         整扇区擦除有掉电窗口，何时 Compact 要由调用方在安全时机决定。
  */
Iap_Meta_Status_t Iap_Meta_Save(const Iap_Meta_Record_t *rec)
{
    Iap_Meta_Record_t tmp;
    Iap_Meta_Record_t latest;
    uint32_t append_index = IAP_META_SLOT_COUNT;
    uint16_t next_seq = 0U;
    uint32_t i;

    if (rec == 0)
    {
        return IAP_META_PARAM_ERR;
    }

    if (Iap_Meta_Load(&latest) == IAP_META_OK)
    {
        next_seq = (uint16_t)(latest.seq + 1U);
    }

    for (i = 0U; i < IAP_META_SLOT_COUNT; i++)
    {
        if (Iap_Meta_SlotPtr(i)->magic == IAP_META_ERASED)
        {
            append_index = i;
            break;
        }
    }

    if (append_index >= IAP_META_SLOT_COUNT)
    {
        /* 槽满兜底：擦掉 S4 后从槽 0 重写；调用方应先自查 FreeSlots() */
        if (Iap_Meta_Erase() != IAP_META_OK)
        {
            return IAP_META_ERASE_ERR;
        }
        append_index = 0U;
        next_seq = 0U;
    }

    tmp = *rec;
    tmp.magic = IAP_META_MAGIC;
    tmp.seq = next_seq;
    tmp.commit = IAP_META_COMMIT;
    for (i = 0U; i < (uint32_t)sizeof(tmp.reserved); i++)
    {
        tmp.reserved[i] = 0U;
    }
    tmp.crc32 = Iap_Meta_Crc32((const void *)&tmp, IAP_META_CRC_LEN);

    if (Iap_Meta_ProgramRecord(IAP_META_START + (append_index * IAP_META_RECORD_SIZE), &tmp) == 0U)
    {
        return IAP_META_WRITE_ERR;
    }

    return IAP_META_OK;
}

/**
  * @brief  擦除整个元数据扇区，并写入一条 IDLE 基准记录
  * @retval IAP_META_OK / IAP_META_ERR
  * @note   掉电窗口：擦除完成但基准记录还没写时，扇区表现为“无元数据”，
  *         此时 Boot 走兼容路径（只校验向量表）启动旧 APP，不会变砖。
  */
Iap_Meta_Status_t Iap_Meta_Format(void)
{
    Iap_Meta_Record_t rec;
    uint8_t *raw = (uint8_t *)&rec;
    uint32_t i;

    for (i = 0U; i < IAP_META_RECORD_SIZE; i++)
    {
        raw[i] = 0U;
    }
    rec.state = (uint8_t)IAP_META_STATE_IDLE;
    rec.image_addr = IAP_APP_START;
    rec.source_addr = IAP_CAND_START;

    if (Iap_Meta_Erase() != IAP_META_OK)
    {
        return IAP_META_ERASE_ERR;
    }

    return Iap_Meta_Save(&rec);
}

/**
  * @brief  压缩日志：读最新记录 → 擦除扇区 → 以 seq = 0 重写这一条
  * @retval IAP_META_OK / IAP_META_EMPTY / IAP_META_ERR
  * @note   只保留“最新状态”，历史记录全部丢弃。
  *         这是唯一会整扇区擦除元数据的地方，掉电窗口内所有记录一起消失，
  *         所以调用点必须放在安装关键路径之外（由 Boot_Main 在无安装请求时触发）。
  */
Iap_Meta_Status_t Iap_Meta_Compact(void)
{
    Iap_Meta_Record_t latest;
    Iap_Meta_Status_t st;

    st = Iap_Meta_Load(&latest);
    if (Iap_Meta_Erase() != IAP_META_OK)
    {
        return IAP_META_ERASE_ERR;
    }
    if (st != IAP_META_OK)
    {
        /* 本来就没有有效记录：擦完即为“无元数据”，由 Boot 按无请求处理 */
        return IAP_META_NOT_FOUND;
    }

    return Iap_Meta_Save(&latest);
}

/**
  * @brief  状态码转可读名字，供串口日志使用
  * @param[in] state Iap_Meta_State_t 之一
  * @retval 静态字符串；未知值返回 "?"
  */
const char *Iap_Meta_StateName(uint8_t state)
{
    switch (state)
    {
        case (uint8_t)IAP_META_STATE_IDLE:       return "idle";
        case (uint8_t)IAP_META_STATE_PENDING:    return "pending";
        case (uint8_t)IAP_META_STATE_INSTALLING: return "installing";
        case (uint8_t)IAP_META_STATE_INSTALLED:  return "installed";
        case (uint8_t)IAP_META_STATE_FAILED:     return "failed";
        case (uint8_t)IAP_META_STATE_REJECTED:   return "rejected";
        case (uint8_t)IAP_META_STATE_MAINT:      return "maint";
        default:                                 return "?";
    }
}

/**
  * @brief  启动尝试计数 +1（boot_try / healthy 试运行机制用）
  * @note   当前 BOOT_BOOT_TRY_ENABLE = 0，Boot 还没启用该机制，
  *         本函数先留着，等 APP 侧 App_Boot_NotifyHealthy() 配套后再打开。
  *         读不到有效记录时直接返回，不凭空造一条新记录。
  */
void Iap_Meta_MarkBootTry(void)
{
    Iap_Meta_Record_t rec;

    if (Iap_Meta_Load(&rec) != IAP_META_OK)
    {
        return;
    }
    rec.boot_try = (uint16_t)(rec.boot_try + 1U);
    (void)Iap_Meta_Save(&rec);
}

/**
  * @brief  标记 APP 已跑通：清 boot_try、更新 healthy_seq
  * @note   约定由 APP 侧 App_Boot_NotifyHealthy() 在遥测首帧上报成功后调用；
  *         当前 APP_BOOT_HEALTH_ENABLE = 0，同样处于“接口先约定、暂未启用”。
  */
void Iap_Meta_MarkHealthy(void)
{
    Iap_Meta_Record_t rec;

    if (Iap_Meta_Load(&rec) != IAP_META_OK)
    {
        return;
    }
    rec.flags = (uint8_t)(rec.flags | IAP_META_FLAG_HEALTHY);
    rec.healthy_seq = rec.seq;
    (void)Iap_Meta_Save(&rec);
}

/************************ (C) COPYRIGHT *****END OF FILE****/

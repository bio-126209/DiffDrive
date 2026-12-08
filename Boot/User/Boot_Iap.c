/**
  ******************************************************************************
  * @file    Boot_Iap.c
  * @brief   Boot 侧离线 IAP：候选镜像校验、安装、运行区复核
  * @author  DSH
  * @date    2026-12-08
  *
  * 只读候选区（S8~S11），只擦写运行区（S5~S7）与元数据（S4 由 Iap_Meta 负责）。
  * 全程裸机、无中断：擦写期间的取指停顿不影响本流程（Boot 不跑其它任务），
  * 但也意味着这段时间整机只可能停在 Boot，电机必须保持 SafeOff（由 Boot_Main 保证）。
  *
  * 时间量级（手册量级，未实测，168 MHz）：
  *   擦 1 个 128 KiB 扇区 1~2 s；写 4 字节字约 16 us（384 KiB ≈ 1.6 s + 回读）；
  *   一次完整安装约 3~6 s，SHA-256 复核 50~80 ms。
  ******************************************************************************
  */

#include "stm32f4xx.h"
#include "stm32f4xx_flash.h"
#include "Boot_Iap.h"
#include "Iap_Sha256.h"

/** @brief 3.3 V 供电固定用 VoltageRange_3 */
#define BOOT_IAP_VOLTAGE          VoltageRange_3
/** @brief 擦写前统一清理的错误标志 */
#define BOOT_IAP_FLAGS_CLEAR      (FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR | \
                                   FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR)

/** @brief 注入的日志函数，NULL 表示静默 */
static void (*s_iap_log)(const char *text) = 0;  /**< 注入的日志回调；NULL = 静默，安装过程不输出 */

/**
 * @brief  输出一行 Boot 日志。
 *
 * @param[in]  text  以 '\0' 结尾的文本，不要求自带换行。
 * @note   转交给 Boot_Main 注册的日志出口（USART1），回调为 NULL 时静默返回。
 */
static void Boot_Iap_Log(const char *text)
{
    if ((s_iap_log != 0) && (text != 0))
    {
        s_iap_log(text);
    }
}

/**
 * @brief  把无符号数按指定进制写进缓冲（不依赖 stdio）。
 *
 * @param[in]  p     写入起点。
 * @param[in]  v     待转换数值。
 * @param[in]  base  进制，只支持 10 或 16。
 * @param[in]  pad   最小位数，不足补 '0'。
 * @return 写入后的下一个位置（不写结束符）。
 */
static char *Boot_Iap_PutU32(char *p, uint32_t v, uint32_t base, uint32_t pad)
{
    char     digits[10];
    uint32_t n = 0U;

    if (v == 0U)
    {
        digits[n++] = '0';
    }
    while (v != 0U)
    {
        uint32_t d = v % base;
        digits[n++] = (char)((d < 10U) ? ('0' + d) : ('A' + (d - 10U)));
        v /= base;
    }
    while (n < pad)
    {
        digits[n++] = '0';
    }
    while (n != 0U)
    {
        *p++ = digits[--n];
    }

    return p;
}

/**
 * @brief  打印单个扇区的擦除/写入进度行。
 *
 * @param[in]  sector  物理扇区号（0~11）。
 * @param[in]  addr    该扇区起始地址（0x08000000 基址）。
 * @param[in]  len     本扇区计划写入的字节数。
 * @note   掉电后可从串口最后一行定位卡在哪个扇区（S5/S6/S7），是 T027-STC-01 的
 *         复现手段：擦除前先打印，扇区号写错会立刻与预期地址对不上。
 *         只做展示，不做任何判断；不写寄存器、不阻塞。
 */
static void Boot_Iap_LogSector(uint32_t sector, uint32_t addr, uint32_t len)
{
    char  buf[72];
    char *p = buf;
    const char *s;

    s = " 安装：擦除 S";  while (*s != '\0') { *p++ = *s++; }
    p = Boot_Iap_PutU32(p, sector, 10U, 1U);
    s = " (0x";           while (*s != '\0') { *p++ = *s++; }
    p = Boot_Iap_PutU32(p, addr, 16U, 8U);
    s = ") 写 ";          while (*s != '\0') { *p++ = *s++; }
    p = Boot_Iap_PutU32(p, len, 10U, 1U);
    s = " 字节";          while (*s != '\0') { *p++ = *s++; }
    *p = '\0';

    Boot_Iap_Log(buf);
}

/**
 * @brief  注入日志出口（函数指针，签名 void (*)(const char *)）。
 *
 * @param[in]  fn  日志回调，原型 void (*fn)(const char *text)；
 *                 传 NULL 表示此后所有安装日志静默。
 * @note   Boot_Main 在串口初始化完成后调一次，把 Boot_Log 接进来。
 *         本模块自己不依赖串口，便于在其它宿主（测试桩）里复用。
 */
void Boot_Iap_SetLogger(void (*fn)(const char *text))
{
    s_iap_log = fn;
}

/**
 * @brief  取两个无符号数中的较小者。
 *
 * @param[in]  a  参与比较的数。
 * @param[in]  b  参与比较的数。
 * @return 较小者；相等时返回 a。
 */
static uint32_t Boot_Iap_Min(uint32_t a, uint32_t b)
{
    return (a < b) ? a : b;
}

/**
 * @brief  比较两段内存/Flash 是否逐字节相同。
 *
 * @param[in]  a    地址 A。
 * @param[in]  b    地址 B。
 * @param[in]  len  比较字节数。
 * @return 1 完全相同；0 存在不同字节。
 * @note   两端都按 volatile 读，避免编译器把 Flash 读优化掉。
 */
static uint8_t Boot_Iap_RegionEqual(uint32_t a, uint32_t b, uint32_t len)
{
    volatile const uint8_t *pa = (volatile const uint8_t *)a;
    volatile const uint8_t *pb = (volatile const uint8_t *)b;
    uint32_t i;

    for (i = 0U; i < len; i++)
    {
        if (pa[i] != pb[i])
        {
            return 0U;
        }
    }

    return 1U;
}

/**
 * @brief  把 src 起的 len 字节按字编程到 dst（尾部不足 4 字节按字节写）。
 *
 * @param[in]  dst  目标地址（运行区 Flash）。
 * @param[in]  src  源地址（候选区 Flash）。
 * @param[in]  len  字节数。
 * @return 1 全部写入成功；0 中途出错（FLASH_Status 非 COMPLETE）。
 * @note   调用前目标扇区必须已擦除；函数内部自行 Unlock/Lock 并清错误标志。
 */
static uint8_t Boot_Iap_ProgramRange(uint32_t dst, uint32_t src, uint32_t len)
{
    uint32_t done = 0U;
    uint32_t word;
    FLASH_Status st = FLASH_COMPLETE;

    FLASH_Unlock();
    FLASH_ClearFlag(BOOT_IAP_FLAGS_CLEAR);

    while ((len - done) >= 4U)
    {
        word = *(volatile const uint32_t *)(src + done);
        st = FLASH_ProgramWord(dst + done, word);
        if (st != FLASH_COMPLETE)
        {
            break;
        }
        done += 4U;
    }

    while ((st == FLASH_COMPLETE) && (done < len))
    {
        st = FLASH_ProgramByte(dst + done, *(volatile const uint8_t *)(src + done));
        done++;
    }

    FLASH_Lock();
    __DSB();

    return (st == FLASH_COMPLETE) ? 1U : 0U;
}

/**
 * @brief  擦除运行 APP 区第 index 个 128 KiB 扇区。
 *
 * @param[in]  index  扇区下标，0 ~ IAP_APP_SECTOR_COUNT-1。
 * @return 1 擦除成功；0 FLASH_Status 非 COMPLETE。
 * @note   入参必须左移 3 位再传给 FLASH_EraseSector（见函数内注释与 T027-STC-01），
 *         误传裸编号会把 bit0/bit1/bit2 同时置起，等于整片擦除。
 */
static uint8_t Boot_Iap_EraseAppSector(uint32_t index)
{
    FLASH_Status st;

    FLASH_Unlock();
    FLASH_ClearFlag(BOOT_IAP_FLAGS_CLEAR);
    /* 注意：本工程的 SPL（stm32f4xx_flash.h:129）扇区常量是**预移位**的
     * （FLASH_Sector_5 = 0x28 = 5<<3），而 FLASH_EraseSector 是把入参直接
     * `CR |= SER | FLASH_Sector`（stm32f4xx_flash.c:502）交给 SNB 位域。
     * 因此这里必须传 (编号 << 3)。若误传裸编号 5：bit0(PG)、bit1(SER)、
     * bit2(MER) 会同时被置起且 SNB=0 —— 等于“整片擦除”，会把 Boot 自己也擦掉。
     * 台账 T027-STC-01。 */
    st = FLASH_EraseSector((uint32_t)(((uint32_t)(IAP_APP_SECTOR_FIRST + index)) << 3U), BOOT_IAP_VOLTAGE);
    FLASH_Lock();
    __DSB();

    return (st == FLASH_COMPLETE) ? 1U : 0U;
}

/**
 * @brief  计算一段 Flash 内容的 SHA-256。
 *
 * @param[in]  addr  起始地址（Flash 映射地址，可直接按字节读）。
 * @param[in]  len   字节数。
 * @param[out] out   输出 32 字节摘要缓冲。
 * @note   按 4 KB 分块喂入，栈上只占一个分块缓冲，不整体搬进 RAM。
 *         运行区上限 384 KiB，因此最坏 96 次分块。
 */
void Boot_Iap_HashRegion(uint32_t addr, uint32_t len, uint8_t out[32])
{
    Iap_Sha256_Ctx_t ctx;
    uint32_t offset = 0U;
    uint32_t chunk;

    Iap_Sha256_Init(&ctx);
    while (offset < len)
    {
        chunk = Boot_Iap_Min(len - offset, 4096U);
        Iap_Sha256_Update(&ctx, (const void *)(addr + offset), chunk);
        offset += chunk;
    }
    Iap_Sha256_Final(&ctx, out);
}

/**
 * @brief  从运行区尾部向前扫描，推断运行区实际写入长度。
 *
 * @param[in]  base     区起始地址。
 * @param[in]  max_len  区容量。
 * @return 推断长度（4 的倍数）；全区为 0xFF 时返回 0。
 * @note   用途：元数据只保留一条记录，PENDING/REJECTED/FAILED 时 image_len 描述的是
 *         “候选镜像”，此时它不能代表运行区。运行区复核必须能独立判断，
 *         否则候选被拒会连带把完好的旧 APP 判成不可用（台账 T027-STC-02）。
 *         扫描只读 flash，不改变任何状态；最后一个非 0xFF word 之后的 0xFF 视为未写入。
 */
static uint32_t Boot_Iap_ScanLength(uint32_t base, uint32_t max_len)
{
    uint32_t addr;

    for (addr = base + max_len - 4U; addr > base; addr -= 4U)
    {
        if (*(volatile const uint32_t *)addr != 0xFFFFFFFFUL)
        {
            return (addr + 4U - base);
        }
    }
    if (*(volatile const uint32_t *)base != 0xFFFFFFFFUL)
    {
        return 4U;
    }
    return 0U;
}

/**
 * @brief  校验镜像向量表（初始 SP 与复位入口）。
 *
 * @param[in]  base    镜像起始地址（候选区或运行区）。
 * @param[in]  len     镜像长度；0 = 长度未知，只查分区范围。
 * @param[out] reason  失败原因（静态字符串），可为 NULL。
 * @return BOOT_IAP_OK 向量有效；BOOT_IAP_ERR_VECTOR 任一项判据不通过。
 * @note   判据：SP 8 字节对齐、落在主 SRAM 且排除 CCM；复位入口 bit0 = 1（Thumb）
 *         且落在 [IAP_APP_START, IAP_APP_START + len) 内。
 *         这条检查挡的是“候选区是空白 / 半截镜像 / 按错地址链接的镜像”。
 */
Boot_Iap_Status_t Boot_Iap_CheckVectors(uint32_t base, uint32_t len, const char **reason)
{
    uint32_t sp;
    uint32_t reset;
    uint32_t entry;

    sp    = *(volatile const uint32_t *)(base);
    reset = *(volatile const uint32_t *)(base + 4U);

    if ((sp == 0xFFFFFFFFUL) || (reset == 0xFFFFFFFFUL))
    {
        if (reason != 0) { *reason = "全擦除或未写入"; }
        return BOOT_IAP_ERR_VECTOR;
    }

    if ((sp & IAP_STACK_ALIGN_MASK) != 0UL)
    {
        if (reason != 0) { *reason = "栈顶未 8 字节对齐"; }
        return BOOT_IAP_ERR_VECTOR;
    }
    if ((sp <= IAP_RAM_BASE) || (sp > IAP_RAM_END))
    {
        if (reason != 0) { *reason = "栈顶不在主 SRAM"; }
        return BOOT_IAP_ERR_VECTOR;
    }
    if ((sp >= IAP_CCM_BASE) && (sp <= IAP_CCM_END))
    {
        if (reason != 0) { *reason = "栈顶落在 CCM"; }
        return BOOT_IAP_ERR_VECTOR;
    }

    if ((reset & 1UL) == 0UL)
    {
        if (reason != 0) { *reason = "入口缺 Thumb 位"; }
        return BOOT_IAP_ERR_VECTOR;
    }

    entry = reset & ~1UL;
    if ((entry < IAP_APP_START) || (entry >= IAP_APP_END))
    {
        if (reason != 0) { *reason = "入口不在 APP 区"; }
        return BOOT_IAP_ERR_VECTOR;
    }
    /* 镜像长度已知时，入口必须落在镜像范围内：防止“向量表像样但镜像被截断” */
    if ((len != 0U) && (entry >= (IAP_APP_START + len)))
    {
        if (reason != 0) { *reason = "入口超出镜像长度"; }
        return BOOT_IAP_ERR_VECTOR;
    }

    if (reason != 0) { *reason = "向量有效"; }
    return BOOT_IAP_OK;
}

/**
 * @brief  安装前的完整校验：地址、长度、向量表、SHA-256。
 *
 * @param[in]  meta    升级元数据（image_addr / source_addr / image_len / sha256）。
 * @param[out] reason  失败原因（静态字符串），可为 NULL。
 * @return BOOT_IAP_OK；或 ERR_PARAM / ERR_ADDR / ERR_LEN / ERR_VECTOR / ERR_SHA。
 * @note   全程只读，不碰运行区：校验不过时运行区里仍是原来的 APP。
 *         SHA-256 覆盖候选区 [IAP_CAND_START, +image_len) 的整段字节。
 */
Boot_Iap_Status_t Boot_Iap_ValidateCandidate(const Iap_Meta_Record_t *meta, const char **reason)
{
    uint8_t sha[32];

    if (meta == 0)
    {
        if (reason != 0) { *reason = "元数据为空"; }
        return BOOT_IAP_ERR_PARAM;
    }

    if (meta->image_addr != IAP_APP_START)
    {
        if (reason != 0) { *reason = "链接地址不是 0x08020000"; }
        return BOOT_IAP_ERR_ADDR;
    }
    if (meta->source_addr != IAP_CAND_START)
    {
        if (reason != 0) { *reason = "候选地址不是 0x08080000"; }
        return BOOT_IAP_ERR_ADDR;
    }

    /* 超长 / 空镜像：候选区 512 KiB，但镜像上限是运行区 384 KiB */
    if ((meta->image_len == 0U) || (meta->image_len > IAP_IMAGE_MAX_LEN))
    {
        if (reason != 0) { *reason = "镜像长度超出 384 KiB 或为 0"; }
        return BOOT_IAP_ERR_LEN;
    }

    if (Boot_Iap_CheckVectors(IAP_CAND_START, meta->image_len, reason) != BOOT_IAP_OK)
    {
        return BOOT_IAP_ERR_VECTOR;
    }

    Boot_Iap_HashRegion(IAP_CAND_START, meta->image_len, sha);
    if (Iap_Sha256_Equal(sha, meta->sha256) == 0U)
    {
        if (reason != 0) { *reason = "候选镜像 SHA-256 不符"; }
        return BOOT_IAP_ERR_SHA;
    }

    if (reason != 0) { *reason = "候选镜像有效"; }
    return BOOT_IAP_OK;
}

/**
 * @brief  把候选镜像装进运行区（支持掉电续装）。
 *
 * @param[in,out]  meta   升级元数据；state/progress 会被就地更新为安装进度。
 * @param[out]     reason 失败原因（静态字符串），可为 NULL。
 * @return BOOT_IAP_OK；或 ERR_PARAM / ERR_LEN / ERR_ERASE / ERR_WRITE / ERR_META / ERR_SHA。
 * @note   逐扇区推进（S5/S6/S7 各 128 KiB），每个扇区四步：
 *         1) 擦除前先 Iap_Meta_Save(INSTALLING, progress) —— 掉电后知道“要重装”；
 *         2) 擦除该扇区；
 *         3) 从候选区按字编程，尾部不足 4 字节按字节写；
 *         4) 逐字节回读比对，通过后才把 progress 前移到扇区边界并再存一次。
 *         续装时 progress 只信扇区边界；对已写过的那部分会逐扇区复核，
 *         发现不一致就重擦该扇区，所以“写一半掉电”不会留下前后拼接的混合镜像。
 *         全部写完后再对运行区整段重算 SHA-256，一致才写 INSTALLED + VERIFY_ON_BOOT。
 *         任一步失败都写 FAILED 并返回；候选区始终不动，可以重试。
 */
Boot_Iap_Status_t Boot_Iap_Install(Iap_Meta_Record_t *meta, const char **reason)
{
    Iap_Meta_Record_t work;
    uint32_t len;
    uint32_t sectors;
    uint32_t done_sectors;
    uint32_t i;
    uint32_t sec_base;
    uint32_t sec_len;
    uint32_t progress;
    uint8_t  sha[32];

    if (meta == 0)
    {
        if (reason != 0) { *reason = "元数据为空"; }
        return BOOT_IAP_ERR_PARAM;
    }

    work = *meta;
    len  = work.image_len;

    if ((len == 0U) || (len > IAP_IMAGE_MAX_LEN))
    {
        if (reason != 0) { *reason = "镜像长度非法"; }
        return BOOT_IAP_ERR_LEN;
    }

    sectors = (len + IAP_APP_SECTOR_SIZE - 1U) / IAP_APP_SECTOR_SIZE;

    /* 续装起点：只信扇区边界；越界或状态不是 INSTALLING 就从头开始 */
    progress = 0U;
    if (work.state == (uint8_t)IAP_META_STATE_INSTALLING)
    {
        progress = work.progress;
        if (progress > len)
        {
            progress = 0U;
        }
        progress = (progress / IAP_APP_SECTOR_SIZE) * IAP_APP_SECTOR_SIZE;
    }
    done_sectors = progress / IAP_APP_SECTOR_SIZE;

    /* 前缀复核：已经记账的扇区必须真的等于候选内容，否则从第一处不一致的扇区重来。
     * 这一步只在续装时起作用，正常首次安装 done_sectors = 0，不进入循环。 */
    for (i = 0U; i < done_sectors; i++)
    {
        sec_base = i * IAP_APP_SECTOR_SIZE;
        sec_len  = Boot_Iap_Min(IAP_APP_SECTOR_SIZE, len - sec_base);
        if (Boot_Iap_RegionEqual(IAP_CAND_START + sec_base, IAP_APP_START + sec_base, sec_len) == 0U)
        {
            Boot_Iap_Log(" 续装：已记账扇区与候选不一致，从该扇区重写");
            done_sectors = i;
            break;
        }
    }

    /* 擦除前先落盘 INSTALLING + 起点：这一步是“掉电可恢复”的关键，
     * 之后任何时刻掉电，下次启动都能凭这条记录知道“安装未完成”。 */
    work.state    = (uint8_t)IAP_META_STATE_INSTALLING;
    work.progress = done_sectors * IAP_APP_SECTOR_SIZE;
    if (Iap_Meta_Save(&work) != IAP_META_OK)
    {
        if (reason != 0) { *reason = "安装状态写入失败（擦除前）"; }
        return BOOT_IAP_ERR_META;
    }

    for (i = done_sectors; i < sectors; i++)
    {
        sec_base = i * IAP_APP_SECTOR_SIZE;
        sec_len  = Boot_Iap_Min(IAP_APP_SECTOR_SIZE, len - sec_base);

        Boot_Iap_LogSector((uint32_t)(IAP_APP_SECTOR_FIRST + i),
                           (uint32_t)(IAP_APP_START + sec_base),
                           sec_len);
        if (Boot_Iap_EraseAppSector(i) == 0U)
        {
            work.state = (uint8_t)IAP_META_STATE_FAILED;
            (void)Iap_Meta_Save(&work);
            if (reason != 0) { *reason = "扇区擦除失败"; }
            return BOOT_IAP_ERR_ERASE;
        }

        if (Boot_Iap_ProgramRange(IAP_APP_START + sec_base, IAP_CAND_START + sec_base, sec_len) == 0U)
        {
            work.state = (uint8_t)IAP_META_STATE_FAILED;
            (void)Iap_Meta_Save(&work);
            if (reason != 0) { *reason = "编程失败"; }
            return BOOT_IAP_ERR_WRITE;
        }

        /* 回读校验：整段逐字节比对，通过才推进 progress */
        if (Boot_Iap_RegionEqual(IAP_CAND_START + sec_base, IAP_APP_START + sec_base, sec_len) == 0U)
        {
            work.state = (uint8_t)IAP_META_STATE_FAILED;
            (void)Iap_Meta_Save(&work);
            if (reason != 0) { *reason = "回读校验失败"; }
            return BOOT_IAP_ERR_WRITE;
        }

        work.progress = Boot_Iap_Min((i + 1U) * IAP_APP_SECTOR_SIZE, len);
        if (Iap_Meta_Save(&work) != IAP_META_OK)
        {
            if (reason != 0) { *reason = "安装进度写入失败"; }
            return BOOT_IAP_ERR_META;
        }
    }

    /* 整镜像复核：运行区读回算 SHA-256，与元数据记录的值比对 */
    Boot_Iap_HashRegion(IAP_APP_START, len, sha);
    if (Iap_Sha256_Equal(sha, work.sha256) == 0U)
    {
        work.state = (uint8_t)IAP_META_STATE_FAILED;
        (void)Iap_Meta_Save(&work);
        if (reason != 0) { *reason = "运行区整镜像 SHA-256 不符"; }
        return BOOT_IAP_ERR_SHA;
    }

    work.state    = (uint8_t)IAP_META_STATE_INSTALLED;
    work.progress = len;
    work.flags    = (uint8_t)(work.flags | IAP_META_FLAG_VERIFY_ON_BOOT);
    if (Iap_Meta_Save(&work) != IAP_META_OK)
    {
        if (reason != 0) { *reason = "安装完成状态写入失败"; }
        return BOOT_IAP_ERR_META;
    }

    *meta = work;
    if (reason != 0) { *reason = "安装完成"; }
    return BOOT_IAP_OK;
}

/**
 * @brief  启动前的运行区复核。
 *
 * @param[in]  meta       元数据，提供 image_len 与 sha256。
 * @param[in]  check_sha  1 = 连 SHA-256 一起核；0 = 只核长度与向量表。
 * @param[out] reason     失败原因（静态字符串），可为 NULL。
 * @return BOOT_IAP_OK；或 ERR_PARAM / ERR_VECTOR / ERR_SHA。
 * @note   check_sha = 0 是“已拒装的镜像仍想试着启动”的降级路径：
 *         只保证向量表能跳，代价是可能跳进内容已损坏的 APP。
 *         真正决定跳不跳的是调用方 Boot_TryStartApp()，本函数只给结论。
 */
Boot_Iap_Status_t Boot_Iap_VerifyApp(const Iap_Meta_Record_t *meta, uint8_t check_sha, const char **reason)
{
    uint8_t  sha[32];
    uint32_t len;

    if (meta == 0)
    {
        if (reason != 0) { *reason = "元数据为空"; }
        return BOOT_IAP_ERR_PARAM;
    }
    /* 记录里的 image_len 只在“它就是运行区长度”时才可信：安装完成记录如此，
       而 PENDING / REJECTED / FAILED 记录里它是候选长度，直接当运行区长度用
       会把完好的旧 APP 判成非法。因此记录非法时退回扫描推断（T027-STC-02）。 */
    if ((meta->image_len == 0U) || (meta->image_len > IAP_IMAGE_MAX_LEN))
    {
        len = Boot_Iap_ScanLength(IAP_APP_START, IAP_IMAGE_MAX_LEN);
        if (len == 0U)
        {
            if (reason != 0) { *reason = "运行区全擦除，未写入镜像"; }
            return BOOT_IAP_ERR_VECTOR;
        }
        if (reason != 0) { *reason = "运行区镜像长度按扫描推断"; }
    }
    else
    {
        len = meta->image_len;
    }
    if (Boot_Iap_CheckVectors(IAP_APP_START, len, reason) != BOOT_IAP_OK)
    {
        return BOOT_IAP_ERR_VECTOR;
    }
    if (check_sha != 0U)
    {
        Boot_Iap_HashRegion(IAP_APP_START, len, sha);
        if (Iap_Sha256_Equal(sha, meta->sha256) == 0U)
        {
            if (reason != 0) { *reason = "运行区 SHA-256 与元数据不符"; }
            return BOOT_IAP_ERR_SHA;
        }
    }

    if (reason != 0) { *reason = "运行区镜像有效"; }
    return BOOT_IAP_OK;
}

/************************ (C) COPYRIGHT *****END OF FILE****/

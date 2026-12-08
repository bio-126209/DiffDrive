/**
  ******************************************************************************
  * @file    w25q128.h
  * @brief   板载 25Q128（16 MB SPI NOR Flash）驱动接口，T028/V1。
  * @author  DSH
  * @date    2026-12-08
  *
  * 硬件依据：Agent/PROJECT.md D.5.12 与引脚表。
  *     SPI1 主机：PB3 = SCK、PB4 = MISO、PB5 = MOSI，AF5
  *     PB14 = F_CS（片选，推挽输出，空闲为高）
  * 前置条件：
  *     PB4 复位后是 JTAG 的 NJTRST、PB3 是 JTDO，靠 SWJ_CFG=010（关 JTAG-DP、留 SW-DP）
  *     把它们交还 GPIO；这一步由 W25Q128_Init() 完成，因此调用前不要假设 PB3/PB4 可用。
  * 互斥关系：
  *     与 NRF24L01 共用 SPI1（NRF_CS = PG7，现被电机 B 的 IN2 占用），不能同时使用。
  *     C 路编码器自 T028 起已移到 PA6/PA7，与本驱动不冲突。
  ******************************************************************************
  */

#ifndef __W25Q128_H
#define __W25Q128_H

#include "stm32f4xx.h"

/* 容量与粒度（W25Q128 的固定参数，不随型号变） */
#define W25Q128_TOTAL_SIZE        (16UL * 1024UL * 1024UL)  /* 16 MB，0x000000 ~ 0xFFFFFF */
#define W25Q128_PAGE_SIZE         256UL                     /* 页编程单位 */
#define W25Q128_SECTOR_SIZE       4096UL                    /* 最小擦除单位 4 KB */
#define W25Q128_BLOCK_SIZE        65536UL                   /* 块擦除单位 64 KB */

/* 驱动返回码：0 为成功，便于 if (st != W25Q_OK) 统一判断 */
typedef enum
{
    W25Q_OK = 0,            /* 操作成功且回读一致 */
    W25Q_ERR_PARAM = 1,     /* 地址越界、指针为空、长度不合规 */
    W25Q_ERR_ID = 2,        /* JEDEC ID 不是 16 MB 容量，芯片不在位或型号不符 */
    W25Q_ERR_TIMEOUT = 3,   /* SPI 标志或芯片 BUSY 位超时 */
    W25Q_ERR_VERIFY = 4     /* 写后回读不一致 */
} W25Q_Status_t;

/**
  * @brief  初始化 SPI1 与片选，并读一次 JEDEC ID 判断芯片是否在位。
  * @param  无
  * @retval 无；结果用 W25Q128_IsPresent() 查询
  * @note   内部会关闭 JTAG-DP（保留 SW-DP），并配置 PB3/PB4/PB5/PB14。
  */
void W25Q128_Init(void);

/**
  * @brief  读 JEDEC ID（命令 0x9F），用于判断型号与容量。
  * @param  无
  * @retval 24 位 ID：高字节厂商、中字节存储类型、低字节容量（0x18 = 16 MB）
  */
uint32_t W25Q128_ReadJedecId(void);

/**
  * @brief  查询最近一次 W25Q128_Init() 是否识别到 16 MB 芯片。
  * @param  无
  * @retval 1 = 在位；0 = 不在位（ID 不符或通信超时）
  */
uint8_t W25Q128_IsPresent(void);

/**
  * @brief  连续读数据（命令 0x03）。
  * @param  addr 起始地址，0 ~ 16 MB-1
  * @param  buf  接收缓冲区，长度至少 len 字节
  * @param  len  读取字节数，无页边界限制
  * @retval W25Q_OK / W25Q_ERR_PARAM / W25Q_ERR_TIMEOUT
  */
W25Q_Status_t W25Q128_Read(uint32_t addr, uint8_t *buf, uint32_t len);

/**
  * @brief  页内编程（命令 0x02）：单次最多 256 字节，且不得跨页。
  * @param  addr 起始地址
  * @param  buf  待写数据
  * @param  len  1 ~ 256，且 addr % 256 + len <= 256
  * @retval W25Q_OK / W25Q_ERR_PARAM / W25Q_ERR_TIMEOUT / W25Q_ERR_VERIFY
  * @note   目标区域必须是已擦除态，否则 NOR 只能把 1 写成 0。
  */
W25Q_Status_t W25Q128_PageProgram(uint32_t addr, const uint8_t *buf, uint16_t len);

/**
  * @brief  自动分页写：按需切成多次页编程。
  * @param  addr 起始地址
  * @param  buf  待写数据
  * @param  len  任意长度（不越界即可）
  * @retval W25Q_OK 或首个失败页的返回码
  */
W25Q_Status_t W25Q128_Write(uint32_t addr, const uint8_t *buf, uint32_t len);

/**
  * @brief  擦除 4 KB 扇区（命令 0x20），addr 所在扇区整体变 0xFF。
  * @param  addr 扇区内任意地址
  * @retval W25Q_OK / W25Q_ERR_PARAM / W25Q_ERR_TIMEOUT
  */
W25Q_Status_t W25Q128_EraseSector(uint32_t addr);

/**
  * @brief  擦除 64 KB 块（命令 0xD8）。
  * @param  addr 块内任意地址
  * @retval W25Q_OK / W25Q_ERR_PARAM / W25Q_ERR_TIMEOUT
  */
W25Q_Status_t W25Q128_EraseBlock64K(uint32_t addr);

/**
  * @brief  整片擦除（命令 0xC7）。
  * @param  无
  * @retval W25Q_OK / W25Q_ERR_TIMEOUT
  * @note   耗时可达数十秒，调用期间不要有实时性要求。
  */
W25Q_Status_t W25Q128_EraseChip(void);

/**
  * @brief  把返回码翻译成可打印字符串，用于日志。
  * @param  st W25Q_Status_t 值
  * @retval 常量字符串，调用方不释放
  */
const char *W25Q128_StatusName(W25Q_Status_t st);

#endif /* __W25Q128_H */

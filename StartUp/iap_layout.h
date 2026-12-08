/**
  ******************************************************************************
  * @file    iap_layout.h
  * @brief   T013/T027：Flash 分区与向量表偏移的公共常量（Boot 与 APP 共用）
  *
  * 只放地址常量与纯宏，不含代码、不依赖任何模块；Boot 工程与 APP 工程都以
  * Include Path 引用本文件，避免两边各写一份魔数。Demo/StartUp 与
  * Demo/Boot/StartUp 两份必须逐字节一致（修改后两边同步）。
  *
  * 本任务的布局（F407ZG，片内 1 MiB，S0~S3 各 16 KB、S4 64 KB、S5~S11 各 128 KB）：
  *   S0~S3  Bootloader   0x08000000 ~ 0x0800FFFF   64 KiB  安装流程不得擦写
  *   S4     升级元数据   0x08010000 ~ 0x0801FFFF   64 KiB  追加式记录，见 Iap_Meta.h
  *   S5~S7  运行 APP     0x08020000 ~ 0x0807FFFF  384 KiB  向量表从区首开始
  *   S8~S11 候选固件     0x08080000 ~ 0x080FFFFF  512 KiB  镜像按 0x08020000 链接
  *
  * 候选镜像虽然按运行地址（0x08020000）链接，但被预置在候选区；Boot 安装时按
  * 字节原样搬运到运行 APP 区，因此候选区内的字节与 APP 区内应完全一致（整片可比）。
  * 镜像上限 = 运行 APP 区大小 = 384 KiB，超出即拒绝安装。
  *
  * 注意：地址都是“含末地址”的区间按“起址 + 长度”表达，END 一律是开区间上界，
  * 判断越界时用 (addr < END)，不要写成 (addr <= END)。
  ******************************************************************************
  */

#ifndef __IAP_LAYOUT_H
#define __IAP_LAYOUT_H

/* 片内 Flash 基址（F407ZG 为 1 MiB） */
#define IAP_FLASH_BASE              0x08000000UL
#define IAP_FLASH_SIZE              0x00100000UL   /* 1 MiB，S0~S11 */

/* 分区 */
#define IAP_BOOT_START              0x08000000UL
#define IAP_BOOT_SIZE               0x00010000UL   /* 64 KiB，S0~S3 */
#define IAP_BOOT_END                (IAP_BOOT_START + IAP_BOOT_SIZE)

#define IAP_META_START              0x08010000UL
#define IAP_META_SIZE               0x00010000UL   /* 64 KiB，S4（单个 64 KB 扇区） */
#define IAP_META_END                (IAP_META_START + IAP_META_SIZE)

#define IAP_APP_START               0x08020000UL
#define IAP_APP_SIZE                0x00060000UL   /* 384 KiB，S5~S7 */
#define IAP_APP_END                 (IAP_APP_START + IAP_APP_SIZE)

#define IAP_CAND_START              0x08080000UL
#define IAP_CAND_SIZE               0x00080000UL   /* 512 KiB，S8~S11 */
#define IAP_CAND_END                (IAP_CAND_START + IAP_CAND_SIZE)

/* 扇区几何：S5 起均为 128 KiB。Boot 擦除/编程按扇区推进，进度也按扇区落盘，
 * 所以这三组常量是安装引擎与离线工具的共同依据，改动必须两边同步。 */
#define IAP_APP_SECTOR_FIRST        5U                          /* S5 = 0x08020000 */
#define IAP_APP_SECTOR_SIZE         0x00020000UL                /* 128 KiB */
#define IAP_APP_SECTOR_COUNT        (IAP_APP_SIZE / IAP_APP_SECTOR_SIZE)   /* 3 */

#define IAP_CAND_SECTOR_FIRST       8U                          /* S8 = 0x08080000 */
#define IAP_CAND_SECTOR_SIZE        0x00020000UL                /* 128 KiB */
#define IAP_CAND_SECTOR_COUNT       (IAP_CAND_SIZE / IAP_CAND_SECTOR_SIZE) /* 4 */

/* 第 i 个运行 APP 扇区的起始地址（i = 0..IAP_APP_SECTOR_COUNT-1） */
#define IAP_APP_SECTOR_BASE(i)      (IAP_APP_START + ((i) * IAP_APP_SECTOR_SIZE))

/* 镜像上限：候选 BIN 按 0x08020000 链接，长度不得超过运行 APP 区 */
#define IAP_IMAGE_MAX_LEN           IAP_APP_SIZE

/* APP 向量表相对片内 Flash 基址的偏移，用于 SystemInit 的 VECT_TAB_OFFSET
 * 与 SCB->VTOR 设置；Keil 里 APP target 的 IROM1 起点必须与之相符。 */
#define IAP_APP_VECT_OFFSET         (IAP_APP_START - IAP_FLASH_BASE)   /* 0x20000 */

/* RAM 布局：主 SRAM 与 CCM 是两段不连续空间，判栈顶时不得当成一段 */
#define IAP_RAM_BASE                0x20000000UL
#define IAP_RAM_SIZE                0x00020000UL   /* 128 KiB 主 SRAM */
#define IAP_RAM_END                 (IAP_RAM_BASE + IAP_RAM_SIZE)

#define IAP_CCM_BASE                0x10000000UL
#define IAP_CCM_SIZE                0x00010000UL   /* 64 KiB CCM */
#define IAP_CCM_END                 (IAP_CCM_BASE + IAP_CCM_SIZE)

/* 栈顶 8 字节对齐要求（Cortex-M 要求异常入口 MSP 8 字节对齐） */
#define IAP_STACK_ALIGN_MASK        0x00000007UL

#endif /* __IAP_LAYOUT_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

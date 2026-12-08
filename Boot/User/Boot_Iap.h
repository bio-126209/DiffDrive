/**
  ******************************************************************************
  * @file    Boot_Iap.h
  * @brief   Boot 侧离线 IAP：候选镜像校验、安装（擦-写-回读校验）、运行区复核
  * @author  DSH
  * @date    2026-12-08
  *
  * 只服务 Boot，不依赖 RTOS 与 APP 的任何模块；元数据格式来自 Iap_Meta.h，
  * 分区地址来自 iap_layout.h。日志通过 Boot_Iap_SetLogger() 注入，本模块不直接
  * 调用 printf，便于单独复用与测试。
  *
  * 安装语义（本轮定稿，与联调 D-043 及后续 OTA 一致）：
  *   - 候选区 S8~S11 保存“按 0x08020000 链接”的完整镜像，长度 ≤ 384 KiB；
  *   - Boot 只做字节原样搬运：候选区前 len 字节 → 运行区 0x08020000 起；
  *   - 擦除前先落盘 INSTALLING + progress，每写完并校验一个 128 KiB 扇区再推进
  *     progress，掉电后按 progress 续装（前缀不一致自动从该扇区重来）；
  *   - 整镜像 SHA-256 复核通过后才提交 INSTALLED，之后才允许跳转。
  ******************************************************************************
  */

#ifndef __BOOT_IAP_H
#define __BOOT_IAP_H

#include <stdint.h>
#include "iap_layout.h"
#include "Iap_Meta.h"

/** @brief 安装/校验结果码 */
typedef enum
{
    BOOT_IAP_OK          = 0U,  /* 通过 */
    BOOT_IAP_ERR_PARAM   = 1U,  /* 入参非法 */
    BOOT_IAP_ERR_LEN     = 2U,  /* 长度非法（0 或超过 384 KiB） */
    BOOT_IAP_ERR_VECTOR  = 3U,  /* 向量表非法（栈顶/入口） */
    BOOT_IAP_ERR_SHA     = 4U,  /* SHA-256 不符 */
    BOOT_IAP_ERR_ERASE   = 5U,  /* 扇区擦除失败 */
    BOOT_IAP_ERR_WRITE   = 6U,  /* 编程或回读校验失败 */
    BOOT_IAP_ERR_META    = 7U,  /* 元数据写入失败 */
    BOOT_IAP_ERR_ADDR    = 8U   /* 元数据里的链接地址/候选地址与本机布局不符 */
} Boot_Iap_Status_t;

/**
  * @brief  注入日志函数
  * @param[in] fn 形如 printf 的单行输出函数，传 NULL 关闭日志
  */
void Boot_Iap_SetLogger(void (*fn)(const char *text));

/**
  * @brief  校验某地址处的 Cortex-M 向量表（栈顶 + 入口）
  * @param[in] base   向量表所在地址（APP 区首或候选区首）
  * @param[in] len    该镜像可用长度，用于限制入口偏移（0 = 不检查入口范围）
  * @param[in] reason 失败原因（静态字符串），可为 NULL
  * @retval BOOT_IAP_OK / BOOT_IAP_ERR_VECTOR
  */
Boot_Iap_Status_t Boot_Iap_CheckVectors(uint32_t base, uint32_t len, const char **reason);

/**
  * @brief  安装前校验候选镜像：链接地址、长度、向量表、SHA-256
  * @param[in] meta   元数据（提供 image_len / image_addr / sha256）
  * @param[in] reason 失败原因，可为 NULL
  * @retval Boot_Iap_Status_t
  * @note   只读候选区，不改 Flash
  */
Boot_Iap_Status_t Boot_Iap_ValidateCandidate(const Iap_Meta_Record_t *meta, const char **reason);

/**
  * @brief  把候选镜像安装到运行 APP 区（擦除 → 写入 → 回读 → SHA 复核 → 提交）
  * @param[out] meta   输入当前记录，输出推进后的记录（state/progress/flags 已更新）
  * @param[in] reason 失败原因，可为 NULL
  * @retval Boot_Iap_Status_t
  * @note   内部按扇区落盘 progress；返回 BOOT_IAP_ERR_META 时 Flash 内容可能已改变，
  *         但候选区始终只读，下一次启动可凭候选区继续安装。
  */
Boot_Iap_Status_t Boot_Iap_Install(Iap_Meta_Record_t *meta, const char **reason);

/**
  * @brief  启动前复核运行区镜像
  * @param[in] meta      元数据（image_len / sha256 / flags）
  * @param[in] check_sha 1 = 连同 SHA-256 一起复核，0 = 只校验长度与向量表
  * @param[in] reason    失败原因，可为 NULL
  * @retval Boot_Iap_Status_t
  */
Boot_Iap_Status_t Boot_Iap_VerifyApp(const Iap_Meta_Record_t *meta, uint8_t check_sha, const char **reason);

/**
  * @brief  计算一段 Flash/RAM 的 SHA-256
  * @param[in] addr 起始地址
  * @param[in] len  字节数
  * @param[out] out  32 字节输出
  */
void Boot_Iap_HashRegion(uint32_t addr, uint32_t len, uint8_t out[32]);

#endif /* __BOOT_IAP_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

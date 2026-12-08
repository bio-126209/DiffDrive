/**
  ******************************************************************************
  * @file    Iap_Sha256.h
  * @brief   SHA-256（FIPS 180-4）最小实现，Boot 与 APP 共用的镜像指纹
  * @author  DSH
  * @date    2026-12-08
  *
  * 只依赖标准 C，不依赖外设与 RTOS；Boot 用它校验候选镜像与运行区内容，
  * 离线工具（Boot/Tools/iap_meta_gen.py）用 Python hashlib 算出同一个值。
  *
  * 32 位小端 Cortex-M4 上按字节喂数据，实测约 20~30 周期/字节：
  * 一次 384 KiB 镜像约 50~80 ms（168 MHz），可在 Boot 启动路径直接调用。
  ******************************************************************************
  */

#ifndef __IAP_SHA256_H
#define __IAP_SHA256_H

#include <stdint.h>

/** @brief 摘要字节数 */
#define IAP_SHA256_DIGEST_SIZE   32U

/** @brief 分块长度：64 字节 */
#define IAP_SHA256_BLOCK_SIZE    64U

/** @brief 流式计算上下文（结构体大小固定，可放栈上） */
typedef struct
{
    uint32_t state[8];              /* 中间哈希 H0~H7 */
    uint64_t total_bits;            /* 已喂入总位数（支持任意长度） */
    uint8_t  buf[IAP_SHA256_BLOCK_SIZE]; /* 未满一块的尾巴 */
    uint32_t buf_len;               /* buf 中已有字节数 0~63 */
} Iap_Sha256_Ctx_t;

/**
  * @brief  复位上下文，准备一次新摘要
  * @param  ctx 上下文
  * @retval 无
  */
void Iap_Sha256_Init(Iap_Sha256_Ctx_t *ctx);

/**
  * @brief  追加数据（可分多次调用，内部按 64 字节分块）
  * @param  ctx  上下文
  * @param  data 数据首地址
  * @param  len  字节数
  * @retval 无
  */
void Iap_Sha256_Update(Iap_Sha256_Ctx_t *ctx, const void *data, uint32_t len);

/**
  * @brief  收尾并把 32 字节摘要写到 out
  * @param  ctx 上下文
  * @param  out 32 字节输出缓冲
  * @retval 无
  * @note   调用后 ctx 处于已收尾状态，需要重新 Init 才能再用
  */
void Iap_Sha256_Final(Iap_Sha256_Ctx_t *ctx, uint8_t out[IAP_SHA256_DIGEST_SIZE]);

/**
  * @brief  一次性计算一段数据的 SHA-256
  * @param  data 数据首地址
  * @param  len  字节数
  * @param  out  32 字节输出缓冲
  * @retval 无
  */
void Iap_Sha256_Calc(const void *data, uint32_t len, uint8_t out[IAP_SHA256_DIGEST_SIZE]);

/**
  * @brief  比较两个摘要（定长 32 字节，固定次数比较，不做提前返回）
  * @param  a 摘要 A
  * @param  b 摘要 B
  * @retval 1 相同，0 不同
  */
uint8_t Iap_Sha256_Equal(const uint8_t *a, const uint8_t *b);

#endif /* __IAP_SHA256_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

/**
  ******************************************************************************
  * @file    Iap_Sha256.c
  * @brief   SHA-256（FIPS 180-4）最小实现
  * @author  DSH
  * @date    2026-12-08
  *
  * 实现要点：
  *   - 纯 C、无查表以外的全局状态，可在 Boot 与 APP 两处同时链接；
  *   - 输入按字节读，不要求调用方 4 字节对齐（候选区、APP 区本身是对齐的）；
  *   - 只做摘要，不做 HMAC/签名：SHA-256 在此处只证明“字节没有被改坏”，
  *     不证明“镜像来自谁”，身份认证留到后续 OTA 签名阶段。
  ******************************************************************************
  */

#include "Iap_Sha256.h"

/** @brief 前 64 个素数立方根小数部分的前 32 位（FIPS 180-4 §4.2.2） */
static const uint32_t IAP_SHA256_K[64] =
{
    0x428A2F98UL, 0x71374491UL, 0xB5C0FBCFUL, 0xE9B5DBA5UL,
    0x3956C25BUL, 0x59F111F1UL, 0x923F82A4UL, 0xAB1C5ED5UL,
    0xD807AA98UL, 0x12835B01UL, 0x243185BEUL, 0x550C7DC3UL,
    0x72BE5D74UL, 0x80DEB1FEUL, 0x9BDC06A7UL, 0xC19BF174UL,
    0xE49B69C1UL, 0xEFBE4786UL, 0x0FC19DC6UL, 0x240CA1CCUL,
    0x2DE92C6FUL, 0x4A7484AAUL, 0x5CB0A9DCUL, 0x76F988DAUL,
    0x983E5152UL, 0xA831C66DUL, 0xB00327C8UL, 0xBF597FC7UL,
    0xC6E00BF3UL, 0xD5A79147UL, 0x06CA6351UL, 0x14292967UL,
    0x27B70A85UL, 0x2E1B2138UL, 0x4D2C6DFCUL, 0x53380D13UL,
    0x650A7354UL, 0x766A0ABBUL, 0x81C2C92EUL, 0x92722C85UL,
    0xA2BFE8A1UL, 0xA81A664BUL, 0xC24B8B70UL, 0xC76C51A3UL,
    0xD192E819UL, 0xD6990624UL, 0xF40E3585UL, 0x106AA070UL,
    0x19A4C116UL, 0x1E376C08UL, 0x2748774CUL, 0x34B0BCB5UL,
    0x391C0CB3UL, 0x4ED8AA4AUL, 0x5B9CCA4FUL, 0x682E6FF3UL,
    0x748F82EEUL, 0x78A5636FUL, 0x84C87814UL, 0x8CC70208UL,
    0x90BEFFFAUL, 0xA4506CEBUL, 0xBEF9A3F7UL, 0xC67178F2UL
};

/** @brief 32 位循环右移 */
#define IAP_ROR32(x, n)   (((x) >> (n)) | ((x) << (32U - (n))))

/**
  * @brief  处理一个 64 字节块，更新 8 个中间字
  * @param[in,out] state H0~H7
  * @param[in] block 64 字节数据（大端解释）
  */
static void Iap_Sha256_Block(uint32_t state[8], const uint8_t block[IAP_SHA256_BLOCK_SIZE])
{
    uint32_t w[64];  /* 消息扩展：16 个原始字 + 48 个导出字 */
    uint32_t a, b, c, d, e, f, g, h;
    uint32_t t1, t2, s0, s1;
    uint32_t i;

    for (i = 0U; i < 16U; i++)
    {
        w[i] = (((uint32_t)block[i * 4U + 0U]) << 24) |
               (((uint32_t)block[i * 4U + 1U]) << 16) |
               (((uint32_t)block[i * 4U + 2U]) << 8)  |
               (((uint32_t)block[i * 4U + 3U]));
    }
    for (i = 16U; i < 64U; i++)
    {
        s0 = IAP_ROR32(w[i - 15U], 7U) ^ IAP_ROR32(w[i - 15U], 18U) ^ (w[i - 15U] >> 3);
        s1 = IAP_ROR32(w[i - 2U], 17U) ^ IAP_ROR32(w[i - 2U], 19U) ^ (w[i - 2U] >> 10);
        w[i] = w[i - 16U] + s0 + w[i - 7U] + s1;
    }

    a = state[0]; b = state[1]; c = state[2]; d = state[3];
    e = state[4]; f = state[5]; g = state[6]; h = state[7];

    for (i = 0U; i < 64U; i++)
    {
        s1 = IAP_ROR32(e, 6U) ^ IAP_ROR32(e, 11U) ^ IAP_ROR32(e, 25U);
        t1 = h + s1 + ((e & f) ^ ((~e) & g)) + IAP_SHA256_K[i] + w[i];
        s0 = IAP_ROR32(a, 2U) ^ IAP_ROR32(a, 13U) ^ IAP_ROR32(a, 22U);
        t2 = s0 + ((a & b) ^ (a & c) ^ (b & c));

        h = g; g = f; f = e;
        e = d + t1;
        d = c; c = b; b = a;
        a = t1 + t2;
    }

    state[0] += a; state[1] += b; state[2] += c; state[3] += d;
    state[4] += e; state[5] += f; state[6] += g; state[7] += h;
}

/**
  * @brief  初始化上下文（写入 FIPS 180-4 的 H0..H7 初值）
  * @param[in,out] ctx 上下文；调用前无需清零
  */
void Iap_Sha256_Init(Iap_Sha256_Ctx_t *ctx)
{
    if (ctx == 0)
    {
        return;
    }

    ctx->state[0] = 0x6A09E667UL;
    ctx->state[1] = 0xBB67AE85UL;
    ctx->state[2] = 0x3C6EF372UL;
    ctx->state[3] = 0xA54FF53AUL;
    ctx->state[4] = 0x510E527FUL;
    ctx->state[5] = 0x9B05688CUL;
    ctx->state[6] = 0x1F83D9ABUL;
    ctx->state[7] = 0x5BE0CD19UL;
    ctx->total_bits = 0U;
    ctx->buf_len = 0U;
}

/**
  * @brief  把数据追加到哈希流
  * @param[in,out] ctx  上下文
  * @param[in] data 数据首地址
  * @param[in] len  字节数；0 时直接返回
  * @note   内部带 64 字节缓冲，允许任意长度、任意次分批喂入
  *         （Flash 侧就是按 4 KB 分块调用的，避免占用大块 RAM）。
  */
void Iap_Sha256_Update(Iap_Sha256_Ctx_t *ctx, const void *data, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t take;

    if ((ctx == 0) || ((data == 0) && (len != 0U)))
    {
        return;
    }

    ctx->total_bits += ((uint64_t)len) * 8U;

    while (len > 0U)
    {
        take = IAP_SHA256_BLOCK_SIZE - ctx->buf_len;
        if (take > len)
        {
            take = len;
        }

        /* 逐字节拷贝：不假设 src 对齐，也避免未对齐的 32 位访问 */
        {
            uint32_t i;
            for (i = 0U; i < take; i++)
            {
                ctx->buf[ctx->buf_len + i] = p[i];
            }
        }
        ctx->buf_len += take;
        p += take;
        len -= take;

        if (ctx->buf_len == IAP_SHA256_BLOCK_SIZE)
        {
            Iap_Sha256_Block(ctx->state, ctx->buf);
            ctx->buf_len = 0U;
        }
    }
}

/**
  * @brief  收尾：补位、写长度、输出 32 字节摘要
  * @param[in,out] ctx 上下文（内容会被改写，之后不可再 Update）
  * @param[out] out 32 字节输出
  * @note   补位规则按 FIPS 180-4：先补 0x80，再补 0 到 56 mod 64，
  *         最后 8 字节大端比特长度。
  */
void Iap_Sha256_Final(Iap_Sha256_Ctx_t *ctx, uint8_t out[IAP_SHA256_DIGEST_SIZE])
{
    uint32_t i;
    uint64_t bits;

    if ((ctx == 0) || (out == 0))
    {
        return;
    }

    bits = ctx->total_bits;

    /* 填充：0x80 后补 0，直到 56 字节处，再写 8 字节大端长度 */
    ctx->buf[ctx->buf_len] = 0x80U;
    ctx->buf_len++;

    if (ctx->buf_len > 56U)
    {
        while (ctx->buf_len < IAP_SHA256_BLOCK_SIZE)
        {
            ctx->buf[ctx->buf_len] = 0x00U;
            ctx->buf_len++;
        }
        Iap_Sha256_Block(ctx->state, ctx->buf);
        ctx->buf_len = 0U;
    }
    while (ctx->buf_len < 56U)
    {
        ctx->buf[ctx->buf_len] = 0x00U;
        ctx->buf_len++;
    }

    for (i = 0U; i < 8U; i++)
    {
        ctx->buf[56U + i] = (uint8_t)((bits >> (56U - (i * 8U))) & 0xFFU);
    }
    Iap_Sha256_Block(ctx->state, ctx->buf);

    for (i = 0U; i < 8U; i++)
    {
        out[i * 4U + 0U] = (uint8_t)((ctx->state[i] >> 24) & 0xFFU);
        out[i * 4U + 1U] = (uint8_t)((ctx->state[i] >> 16) & 0xFFU);
        out[i * 4U + 2U] = (uint8_t)((ctx->state[i] >> 8)  & 0xFFU);
        out[i * 4U + 3U] = (uint8_t)((ctx->state[i])       & 0xFFU);
    }

    ctx->buf_len = 0U;
}

/**
  * @brief  一次性计算一段数据的 SHA-256
  * @param[in] data 数据首地址
  * @param[in] len  字节数
  * @param[out] out  32 字节输出
  * @note   内部用栈上上下文，等价于 Init + Update + Final。
  */
void Iap_Sha256_Calc(const void *data, uint32_t len, uint8_t out[IAP_SHA256_DIGEST_SIZE])
{
    Iap_Sha256_Ctx_t ctx;

    Iap_Sha256_Init(&ctx);
    Iap_Sha256_Update(&ctx, data, len);
    Iap_Sha256_Final(&ctx, out);
}

/**
  * @brief  比较两个摘要是否相同
  * @param[in] a 32 字节摘要
  * @param[in] b 32 字节摘要
  * @retval 1 = 相同，0 = 不同
  * @note   定长 32 字节全比、不提前返回；习惯与安全代码保持一致，
  *         也便于用眼睛在日志里对照。
  */
uint8_t Iap_Sha256_Equal(const uint8_t *a, const uint8_t *b)
{
    uint8_t diff = 0U;
    uint32_t i;

    if ((a == 0) || (b == 0))
    {
        return 0U;
    }

    for (i = 0U; i < IAP_SHA256_DIGEST_SIZE; i++)
    {
        diff |= (uint8_t)(a[i] ^ b[i]);
    }

    return (diff == 0U) ? 1U : 0U;
}

/************************ (C) COPYRIGHT *****END OF FILE****/

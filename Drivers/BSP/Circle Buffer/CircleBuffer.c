/**
  ******************************************************************************
  * @file    CircleBuffer.c
  * @brief   纯软件字节环形缓冲区（FIFO）实现（接口契约见 CircleBuffer.h）
  * @author  DSH
  * @date    2026-12-08
  *
  * 实现要点
  * --------
  *  1. 只依赖标准 C（stdint.h / string.h），不含任何 STM32 头文件，也不碰
  *     GPIO、外设、中断、OS，便于单独阅读和搬迁。
  *  2. 容量模型：N 字节存储，预留 1 个槽区分满/空，有效容量 N-1。
  *     满判据是本模块唯一的隐含约定，接口说明与实现必须一致。
  *  3. 索引算术不用「head + len 再取模」这种在 32 位边界上易溢出的写法，
  *     而是先算「到数组尾部还剩多少连续空间」，分段处理：
  *         first  = min(size - head, n)      -> 写到数组尾部为止
  *         second = n - first                -> 回到数组头部继续
  *     两段之后 head/tail 仍在 [0, size) 内。
  *  4. 满时不覆盖旧数据：Write 只在 GetFree 范围内写，多余部分直接不写并
  *     返回实际写入量；需要整帧写入的调用方自己查询 GetFree 后处理。
  *  5. Reset 只清索引，不清零存储（清整块缓冲没有意义且浪费时间）。
  *
  * 有意不做的事
  * ------------
  *  不加锁、不关中断、不用 volatile 伪装线程安全；不实现 DMA 传输、
  *  不追踪 DMA 状态、不做 CRC/分隔符/拆帧等协议语义。
  ******************************************************************************
  */

#include "CircleBuffer.h"

#include <string.h>

/* ---------------------------------------------------------------------------
 * 内部：实例是否可用
 *   ready 由 Init 成功时置 1；Init 失败时置 0，因此「初始化失败后不可用」
 *   是显式状态，而不是靠 size/指针的偶然取值判断。
 * ------------------------------------------------------------------------- */
/**
  * @brief  内部有效性判据：对象非空、已完成初始化、存储区有效且容量不小于 2。
  *  
  * @param[in] cb  环形缓冲对象
  *   
  * @retval 1 = 对象可用；0 = 参数为空或未初始化
  */
static uint8_t cb_is_ready(const CircleBuffer_t *cb)
{
    if ((cb == NULL) || (cb->ready == 0U) || (cb->buf == NULL) || (cb->size < 2U))
    {
        return 0U;
    }
    return 1U;
}

/* ---------------------------------------------------------------------------
 * 初始化
 * ------------------------------------------------------------------------- */
/**
  * @brief  绑定存储区并初始化读写位置，容量小于 2 时拒绝初始化。
  *  
  * @param[in,out] cb  环形缓冲对象
  * @param[in,out] storage  外部提供的存储区
  * @param[in] size  存储区字节数，须大于等于 2
  *   
  * @retval 1 = 初始化成功；0 = 参数非法
  */
uint8_t CircleBuffer_Init(CircleBuffer_t *cb, uint8_t *storage, uint32_t size)
{
    if (cb == NULL)
    {
        return 0U;
    }

    /* 先统一置为「不可用」：任何失败路径都不会留下半初始化的状态 */
    cb->buf   = NULL;
    cb->size  = 0U;
    cb->head  = 0U;
    cb->tail  = 0U;
    cb->ready = 0U;

    if ((storage == NULL) || (size < 2U))
    {
        return 0U;
    }

    cb->buf   = storage;
    cb->size  = size;
    cb->ready = 1U;
    return 1U;
}

/* ---------------------------------------------------------------------------
 * 清空索引
 * ------------------------------------------------------------------------- */
/**
  * @brief  清空环形缓冲的读写位置，保留存储区。
  *  
  * @param[in,out] cb  环形缓冲对象
  *   
  */
void CircleBuffer_Reset(CircleBuffer_t *cb)
{
    if (cb_is_ready(cb) == 0U)
    {
        return;
    }

    cb->head = 0U;
    cb->tail = 0U;
}

/* ---------------------------------------------------------------------------
 * 用量查询
 * ------------------------------------------------------------------------- */
/**
  * @brief  查询已用字节数。
  *  
  * @param[in] cb  环形缓冲对象
  *   
  * @retval 当前已写入未读出的字节数
  */
uint32_t CircleBuffer_GetUsed(const CircleBuffer_t *cb)
{
    if (cb_is_ready(cb) == 0U)
    {
        return 0U;
    }

    if (cb->head >= cb->tail)
    {
        return cb->head - cb->tail;
    }

    /* 已环绕：尾部剩余 + 头部已用 */
    return (cb->size - cb->tail) + cb->head;
}

/**
  * @brief  查询剩余可写字节数。
  *  
  * @param[in] cb  环形缓冲对象
  *   
  * @retval 当前还能写入的字节数
  */
uint32_t CircleBuffer_GetFree(const CircleBuffer_t *cb)
{
    if (cb_is_ready(cb) == 0U)
    {
        return 0U;
    }

    /* GetUsed() 最大为 size-1，故此处不会下溢 */
    return (cb->size - 1U) - CircleBuffer_GetUsed(cb);
}

/* ---------------------------------------------------------------------------
 * 写入
 * ------------------------------------------------------------------------- */
/**
  * @brief  把数据写入环形缓冲，空间不足时只写入能容纳的部分。
  *  
  * @param[in,out] cb  环形缓冲对象
  * @param[in] src  待写入数据
  * @param[in] len  待写入字节数
  *   
  * @retval 实际写入的字节数，可能小于 len
  */
uint32_t CircleBuffer_Write(CircleBuffer_t *cb, const uint8_t *src, uint32_t len)
{
    uint32_t free_bytes;  /* 写入前剩余空间（决定本次最多能写多少） */
    uint32_t n;  /* 实际可写字节数（超出剩余空间的尾部被截断） */
    uint32_t first;  /* 从写指针到缓冲末尾的连续段长度 */
    uint32_t second;  /* 回绕到缓冲开头之后的剩余段长度 */

    if ((cb_is_ready(cb) == 0U) || (src == NULL) || (len == 0U))
    {
        return 0U;
    }

    free_bytes = (cb->size - 1U) - CircleBuffer_GetUsed(cb);
    if (free_bytes == 0U)
    {
        return 0U;                      /* 满：返回 0，不覆盖旧数据 */
    }

    n = (len > free_bytes) ? free_bytes : len;   /* 允许部分完成 */

    first = cb->size - cb->head;        /* 头部到数组尾部的连续空间 */
    if (first > n)
    {
        first = n;
    }

    (void)memcpy(&cb->buf[cb->head], src, first);

    cb->head += first;
    if (cb->head >= cb->size)
    {
        cb->head = 0U;                  /* 正好写到尾部：回到 0 */
    }

    if (n > first)
    {
        /* 能走到这里说明 head >= 1，故 second = n-(size-head) <= head-1 < size */
        second = n - first;
        (void)memcpy(&cb->buf[0], src + first, second);
        cb->head = second;
    }

    return n;
}

/* ---------------------------------------------------------------------------
 * 读取
 * ------------------------------------------------------------------------- */
/**
  * @brief  从环形缓冲取出数据，数据不足时只取出已有部分。
  *  
  * @param[in,out] cb  环形缓冲对象
  * @param[out] dst  接收数据的目标缓冲区
  * @param[in] cap  目标缓冲区容量
  *   
  * @retval 实际读出的字节数
  */
uint32_t CircleBuffer_Read(CircleBuffer_t *cb, uint8_t *dst, uint32_t cap)
{
    uint32_t used;  /* 当前已缓存字节数 */
    uint32_t n;  /* 实际可读字节数（不超过 cap） */
    uint32_t first;  /* 从读指针到缓冲末尾的连续段长度 */
    uint32_t second;  /* 回绕段的长度 */

    if ((cb_is_ready(cb) == 0U) || (dst == NULL) || (cap == 0U))
    {
        return 0U;
    }

    used = CircleBuffer_GetUsed(cb);
    if (used == 0U)
    {
        return 0U;                      /* 空：返回 0 */
    }

    n = (cap > used) ? used : cap;      /* 允许部分读取 */

    first = cb->size - cb->tail;
    if (first > n)
    {
        first = n;
    }

    (void)memcpy(dst, &cb->buf[cb->tail], first);

    cb->tail += first;
    if (cb->tail >= cb->size)
    {
        cb->tail = 0U;
    }

    if (n > first)
    {
        second = n - first;
        (void)memcpy(dst + first, &cb->buf[0], second);
        cb->tail = second;
    }

    return n;
}

/* ---------------------------------------------------------------------------
 * 连续可写区域（为后续 DMA 接收预留；本轮不接硬件）
 * ------------------------------------------------------------------------- */
/**
  * @brief  取出一段连续可写区间，供调用方直接写入以避免二次拷贝。
  *  
  * @param[in,out] cb  环形缓冲对象
  * @param[out] span_len  输出参数，回填这段连续区间的可用长度
  *   
  * @retval 连续可写区间的起址；无空间时返回 NULL
  */
uint8_t *CircleBuffer_GetWriteSpan(CircleBuffer_t *cb, uint32_t *span_len)
{
    uint32_t free_bytes;  /* 剩余空间，决定返回的连续可写跨度 */
    uint32_t span;  /* 从写指针到缓冲末尾的连续可写字节数 */

    if (span_len != NULL)
    {
        *span_len = 0U;
    }

    if ((cb_is_ready(cb) == 0U) || (span_len == NULL))
    {
        return NULL;                    /* 无法报告长度时不返回指针，避免误用 */
    }

    free_bytes = (cb->size - 1U) - CircleBuffer_GetUsed(cb);
    if (free_bytes == 0U)
    {
        return NULL;                    /* 满 */
    }

    span = cb->size - cb->head;
    if (span > free_bytes)
    {
        span = free_bytes;
    }

    *span_len = span;
    return &cb->buf[cb->head];          /* 不移动写索引 */
}

/* ---------------------------------------------------------------------------
 * 提交 GetWriteSpan 已写入的字节
 * ------------------------------------------------------------------------- */
/**
  * @brief  在直接写入连续区间后推进写指针。
  *  
  * @param[in,out] cb  环形缓冲对象
  * @param[in] len  本次实际写入并需要提交的字节数
  *   
  * @retval 1 = 提交成功；0 = 参数非法或长度越界
  */
uint8_t CircleBuffer_CommitWrite(CircleBuffer_t *cb, uint32_t len)
{
    uint32_t free_bytes;  /* 提交前的剩余空间校验 */
    uint32_t span;  /* 本次提交的长度是否越过缓冲末尾（越界则拒绝） */

    if (cb_is_ready(cb) == 0U)
    {
        return 0U;
    }

    if (len == 0U)
    {
        return 1U;                      /* 空提交：成功且不做任何改动 */
    }

    free_bytes = (cb->size - 1U) - CircleBuffer_GetUsed(cb);
    if (free_bytes == 0U)
    {
        return 0U;
    }

    span = cb->size - cb->head;
    if (span > free_bytes)
    {
        span = free_bytes;
    }

    if (len > span)
    {
        return 0U;                      /* 超出连续可写范围：拒绝，索引不变 */
    }

    cb->head += len;
    if (cb->head >= cb->size)
    {
        cb->head = 0U;
    }

    return 1U;
}

/************************ (C) COPYRIGHT *****END OF FILE****/

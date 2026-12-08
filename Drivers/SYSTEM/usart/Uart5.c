/**
  ******************************************************************************
  * @file    Uart5.c
  * @brief   UART5 接收驱动：中断 + 环形 FIFO + 统计（仅接收）
  * @author  DSH
  * @date    2026-12-08
  *
  * 引脚（探索者 V3）：
  *   PD2  = UART5_RX  <- 外部模块 TX          （AF8）
  *   PC12 = UART5_TX  -> 预留用途，本版本不启用
  *   串口参数：9600 - 8 - N - 1
  *   T012/V1：引脚、串口参数、中断优先级、FIFO 与统计都在本文件内，
  *   不再经过引脚描述层与串口操作表分派。
  *
  * 设计要点：
  *   1. 只在中断里读 DR，一次性把 SR 里的错误标志处理后清掉；错误分支也要读 DR，
  *      否则 ORE 会一直挂着，后续字节全被当成错误。
  *   2. FIFO 满时丢新保旧（drop_full 累加），不覆盖未读数据。
  *   3. 读取在临界区内完成拷贝，与中断写入互斥；临界区保存/恢复 PRIMASK，
  *      可以安全地在任务里调用，也不会误开本已关闭的中断。
  *   4. 中断优先级 1，高于 FreeRTOS 的 configMAX_SYSCALL_INTERRUPT_PRIORITY
  *      之外由用户按工程约定设置；本文件只做 NVIC_Init。
  ******************************************************************************
  */

#include "Uart5.h"

#include "stm32f4xx.h"
#include "CircleBuffer.h"

#include <stddef.h>

/* ==========================================================================
 * 引脚、串口与中断参数（唯一出现端口/脚号的地方）
 * ========================================================================== */
#define UART5_GPIO_PORT         GPIOD
#define UART5_GPIO_CLK          RCC_AHB1Periph_GPIOD
#define UART5_RX_PIN            GPIO_Pin_2
#define UART5_RX_PINSRC         GPIO_PinSource2

#define UART5_TX_GPIO_PORT      GPIOC
#define UART5_TX_GPIO_CLK       RCC_AHB1Periph_GPIOC
#define UART5_TX_PIN            GPIO_Pin_12
#define UART5_TX_PINSRC         GPIO_PinSource12

#define UART5_GPIO_AF           GPIO_AF_UART5
#define UART5_PERIPH_CLK        RCC_APB1Periph_UART5

#define UART5_IRQ_PREEMPT_PRIO  1U
#define UART5_IRQ_SUB_PRIO      0U

/* 一次中断最多处理的字节轮数：防止中断内长时间占 CPU */
#define UART5_ISR_LOOP_MAX      8U

/* 需要处理的错误标志 */
#define UART5_SR_ERR_MASK       (USART_FLAG_ORE | USART_FLAG_FE | USART_FLAG_NE | USART_FLAG_PE)

/* ==========================================================================
 * 文件内私有状态
 * ========================================================================== */
static uint8_t       s_uart5_fifo_storage[UART5_FIFO_SIZE];  /* 接收 FIFO 的存储区（UART5_FIFO_SIZE = 1024 字节） */
static CircleBuffer_t s_uart5_fifo;  /* 接收环形缓冲本身：中断里写、任务里读 */
static Uart5_Stats_t  s_uart5_stats;  /* 接收统计与错误计数：中断累加，读取时在临界区整体拷贝 */

/* ==========================================================================
 * 私有工具
 * ========================================================================== */

/* 进入临界区：保存 PRIMASK 后关中断；返回原 PRIMASK 供恢复 */
/**
  * @brief  进入临界区：保存 PRIMASK 后关中断。
  *  
  * @param  无
  *   
  * @retval 进入前的 PRIMASK，供退出时恢复
  */
static uint32_t Uart5_EnterCritical(void)
{
    uint32_t primask = __get_PRIMASK();  /* 进入临界区前的 PRIMASK，退出时原样恢复 */

    __disable_irq();
    return primask;
}

/* 退出临界区：按保存值恢复（原为 0 才重新开中断） */
/**
  * @brief  退出临界区并恢复进入前的中断状态。
  *  
  * @param  primask  Uart5_EnterCritical 的返回值
  *   
  * @retval 无
  */
static void Uart5_ExitCritical(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/* 清空统计（初始化时用，避免上一次运行的残留） */
/**
  * @brief  清零全部统计计数。
  *  
  * @param  无
  *   
  * @retval 无
  */
static void Uart5_ClearStats(void)
{
    s_uart5_stats.rx_bytes    = 0U;
    s_uart5_stats.rx_buffered = 0U;
    s_uart5_stats.drop_full   = 0U;
    s_uart5_stats.err_ore     = 0U;
    s_uart5_stats.err_fe      = 0U;
    s_uart5_stats.err_ne      = 0U;
    s_uart5_stats.err_pe      = 0U;
    s_uart5_stats.err_bytes   = 0U;
    s_uart5_stats.irq_count   = 0U;
    s_uart5_stats.buffered    = 0U;
}

/* ==========================================================================
 * 公开接口
 * ========================================================================== */

/**
  * @brief  配置 UART5（PC12/PD2）为接收中断方式并建立软件 FIFO。
  *  
  * @param  baudrate  波特率，传 0 使用默认值
  *   
  * @retval 无
  */
void Uart5_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef  gpio;  /* PD2/PC12 复用配置结构（上拉、推挽、50MHz） */
    USART_InitTypeDef usart;  /* 串口参数结构：9600 / 8N1 / 只开接收 */
    NVIC_InitTypeDef  nvic;  /* UART5 中断配置：抢占优先 1、子优先级 0 */
    uint16_t          sr;  /* 读一次 SR 再读 DR，清掉上电残留的 ORE/FE/NE/PE */

    if (baudrate == 0U)
    {
        baudrate = UART5_BAUDRATE;
    }

    /* 0. 先停中断与接收，避免重新配置期间进中断 */
    NVIC_DisableIRQ(UART5_IRQn);
    USART_ITConfig(UART5, USART_IT_RXNE, DISABLE);
    USART_Cmd(UART5, DISABLE);

    /* 1. FIFO 与统计归零 */
    CircleBuffer_Init(&s_uart5_fifo, s_uart5_fifo_storage, UART5_FIFO_SIZE);
    Uart5_ClearStats();

    /* 2. 时钟：GPIO + UART5 */
    RCC_AHB1PeriphClockCmd(UART5_GPIO_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(UART5_TX_GPIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(UART5_PERIPH_CLK, ENABLE);

    /* 3. PD2 复用为 UART5_RX（AF8）；PC12 按原预留用途配为 UART5_TX 复用，
     *    但本版本不开启发送功能（USART_Mode 只开 Rx）。 */
    gpio.GPIO_Pin   = UART5_RX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(UART5_GPIO_PORT, &gpio);
    GPIO_PinAFConfig(UART5_GPIO_PORT, UART5_RX_PINSRC, UART5_GPIO_AF);

    gpio.GPIO_Pin = UART5_TX_PIN;
    GPIO_Init(UART5_TX_GPIO_PORT, &gpio);
    GPIO_PinAFConfig(UART5_TX_GPIO_PORT, UART5_TX_PINSRC, UART5_GPIO_AF);

    /* 4. UART5 参数：8 数据位、1 停止位、无校验、只开接收 */
    usart.USART_BaudRate            = baudrate;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Rx;
    USART_Init(UART5, &usart);
    USART_Cmd(UART5, ENABLE);

    /* 5. 清掉上电/残留标志：先读 SR 再读 DR */
    sr = UART5->SR;
    (void)USART_ReceiveData(UART5);
    (void)sr;

    /* 6. NVIC：清悬挂标志后按优先级使能 */
    NVIC_ClearPendingIRQ(UART5_IRQn);
    nvic.NVIC_IRQChannel                   = UART5_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = UART5_IRQ_PREEMPT_PRIO;
    nvic.NVIC_IRQChannelSubPriority        = UART5_IRQ_SUB_PRIO;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    /* 7. 最后开 RXNE 中断 */
    USART_ITConfig(UART5, USART_IT_RXNE, ENABLE);
}

/**
  * @brief  从软件 FIFO 取出接收数据。
  *  
  * @param  dst  接收缓冲区
  * @param  cap  缓冲区容量
  *   
  * @retval 实际读出的字节数
  */
uint16_t Uart5_Read(uint8_t *dst, uint16_t cap)
{
    uint32_t primask;  /* 读之前取 PRIMASK 快照，退出时恢复 */
    uint16_t count = 0U;  /* 本次最多读取的字节数 */
    uint16_t limit;  /* 读取上限 = min(cap, 已缓存字节)，且不超过 64 字节 */
    uint8_t  byte;  /* 从 FIFO 弹出的一个字节 */

    if ((dst == NULL) || (cap == 0U))
    {
        return 0U;
    }

    limit = (cap > UART5_READ_MAX) ? (uint16_t)UART5_READ_MAX : cap;

    primask = Uart5_EnterCritical();

    while (count < limit)
    {
        if (CircleBuffer_Read(&s_uart5_fifo, &byte, 1U) != 1U)
        {
            break;
        }
        dst[count] = byte;
        count++;
    }

    Uart5_ExitCritical(primask);

    return count;
}

/**
  * @brief  读取接收统计与 FIFO 占用量。
  *  
  * @param  stats  输出结构，回填统计副本
  *   
  * @retval 无
  */
void Uart5_GetStats(Uart5_Stats_t *stats)
{
    uint32_t primask;  /* 取统计时同样进临界区，保证 buffered 与计数一致 */

    if (stats == NULL)
    {
        return;
    }

    primask = Uart5_EnterCritical();
    *stats = s_uart5_stats;
    stats->buffered = (uint32_t)CircleBuffer_GetUsed(&s_uart5_fifo);
    Uart5_ExitCritical(primask);
}

/* 接收中断：一次最多处理 UART5_ISR_LOOP_MAX 轮
 * 错误分支：读 DR 清标志并分别计数；正常分支：读字节写 FIFO，满了丢新。 */
/**
  * @brief  UART5 中断服务：收字节入 FIFO，处理溢出与错误标志。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Uart5_IrqHandler(void)
{
    uint8_t  byte;  /* 中断里读到的字节，写进 FIFO */
    uint8_t  loop;  /* 本轮中断已处理的字符轮次，超过 8 轮先退出，避免长时间占用中断 */
    uint16_t sr;  /* 本次读到的状态寄存器值，用于判断 RXNE 与各错误标志 */

    s_uart5_stats.irq_count++;

    for (loop = 0U; loop < UART5_ISR_LOOP_MAX; loop++)
    {
        sr = UART5->SR;

        if ((sr & (uint16_t)UART5_SR_ERR_MASK) != 0U)
        {
            /* 任何错误都要读一次 DR，否则 ORE 锁死 */
            byte = (uint8_t)(USART_ReceiveData(UART5) & 0xFF);

            if ((sr & (uint16_t)USART_FLAG_ORE) != 0U)
            {
                s_uart5_stats.err_ore++;
            }
            if ((sr & (uint16_t)USART_FLAG_FE) != 0U)
            {
                s_uart5_stats.err_fe++;
            }
            if ((sr & (uint16_t)USART_FLAG_NE) != 0U)
            {
                s_uart5_stats.err_ne++;
            }
            if ((sr & (uint16_t)USART_FLAG_PE) != 0U)
            {
                s_uart5_stats.err_pe++;
            }
            s_uart5_stats.err_bytes++;
            continue;
        }

        if ((sr & (uint16_t)USART_FLAG_RXNE) != 0U)
        {
            byte = (uint8_t)(USART_ReceiveData(UART5) & 0xFF);
            s_uart5_stats.rx_bytes++;

            if (CircleBuffer_Write(&s_uart5_fifo, &byte, 1U) == 1U)
            {
                s_uart5_stats.rx_buffered++;
            }
            else
            {
                s_uart5_stats.drop_full++;
            }
            continue;
        }

        break;      /* 既无错误也无数据：退出循环 */
    }
}

/************************ (C) COPYRIGHT *****END OF FILE****/

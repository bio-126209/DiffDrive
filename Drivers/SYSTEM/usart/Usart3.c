/**
  ******************************************************************************
  * @file    Usart3.c
  * @brief   USART3 收发驱动实现：RX 循环 DMA + 软件 FIFO，TX 非阻塞 TXE 中断（T021/V1）
  * @author  DSH
  * @date    2026-12-08
  *
  * 接收链路
  * --------
  *   DMA 把 USART3->DR 逐个搬进 s_rx_dma_buf（512 B，循环模式，永远不主动停）。
  *   USART3->NDTR 从 512 递减到 0 再回 512，因此"已经写到哪里"只能算出来：
  *       写位置 = (512 - NDTR) % 512
  *   两个中断（DMA1_Stream1 的 HT/TC，以及 USART3 的 IDLE）都调用同一个搬运函数，
  *   用 s_rx_pos 记录"上一次已经搬走的写位置"，本次新增区间就是 [旧位置, 新位置)。
  *   新位置 < 旧位置说明跨过了数组尾部，要分两段搬（先搬到尾部，再从 0 开始）。
  *
  *   为什么必须"两个中断都搬数据"而不只靠 TC：
  *     - 数据断续到达时不跨过 512 B 边界就永远不会有 TC，只能靠 IDLE 触发搬运；
  *       实测 ESP-01S 的应答是一行一行零散到达的，只有 IDLE+HT 才能及时取走。
  *     - IDLE 不能当作报文边界：它只代表"这一串字节暂时停了"，AT 解析层必须自己
  *       按行拼包（见 app_Net.c），驱动不承诺任何帧语义。
  *
  *   为什么 s_rx_pos 不需要临界区：
  *     DMA1_Stream1 与 USART3 两个中断的抢占优先级都是 6、子优先级都是 0，
  *     硬件不会让它们互相嵌套；任务侧则完全不读 s_rx_pos。唯一并发点是
  *     FIFO 的写入（中断）与读取（任务），那一层由 PRIMASK 短临界区保护。
  *
  * 发送链路
  * --------
  *   任务侧 Usart3_Write() 把数据拷进 s_tx_buf（512 B 环缓冲），然后打开 TXEIE；
  *   USART3 中断每进一次搬一个字节进 DR，缓冲空了就关掉 TXEIE，
  *   因此空闲时不会产生"DR 空 -> 中断 -> 没数据 -> 中断"的空转中断风暴。
  *   这里用的是 TXE（发送寄存器空）而不是 TC：TXE 允许提前把下一个字节准备好，
  *   连续字节之间没有间隙；需要"最后一字节真正移出"时用 USART_FLAG_TC 判断。
  *   本层不实现"同一时刻只能有一条命令在途"，那是 ESP01S 事务层的约定。
  *
  * 错误处理（与 Usart6 的差异，T021 明确要求）
  * ------------------------------------------
  *   STM32F407 没有 USART ICR 寄存器：USART_BASE + 0x20 是保留地址，
  *   往那里写不会清任何标志（Usart6.c 里的伪 ICR 写法在本文件不复制）。
  *   F4 的清除方式只有一处：先读 USART_SR，再读 USART_DR；
  *   ORE / FE / NE / PE 与 IDLECF 都在这个序列里被清掉，其中 ORE 必须先读 SR 再读 DR。
  *   代价是读 DR 会把该字节一起取走（丢一个字节）。DMA 已把字节搬进内存的情况下
  *   出错时，这个字节本来也会被当作损坏字节处理，所以统一按"丢弃并计数"对待。
  *
  * 已知限制
  * --------
  *   - NDTR 只反映当前写指针：若一整圈（512 B @115200 8N1 约 44.4 ms）内两个中断
  *     都没被服务，中间数据会被覆盖且无法检测。正常 20 ms 轮询 + 2048 B FIFO
  *     （约 177 ms 余量）不会发生。
  *   - FIFO 溢出时丢弃新字节并计数（drop_full），不阻塞中断。
  ******************************************************************************
  */

#include "stm32f4xx.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_usart.h"
#include "stm32f4xx_dma.h"
#include "misc.h"

#include "Usart3.h"
#include "CircleBuffer.h"

/* 硬件绑定：改引脚/通道只动这一段 ---------------------------------------- */
#define USART3_GPIO_PORT              GPIOB
#define USART3_GPIO_CLK               RCC_AHB1Periph_GPIOB
#define USART3_GPIO_AF                GPIO_AF_USART3
#define USART3_TX_PIN                 GPIO_Pin_10
#define USART3_TX_PIN_SOURCE          GPIO_PinSource10
#define USART3_RX_PIN                 GPIO_Pin_11
#define USART3_RX_PIN_SOURCE          GPIO_PinSource11

#define USART3_PERIPH_CLK             RCC_APB1Periph_USART3
#define USART3_IRQn_VEC               USART3_IRQn

#define USART3_DMA_CLK                RCC_AHB1Periph_DMA1
#define USART3_DMA_STREAM             DMA1_Stream1
#define USART3_DMA_CHANNEL            DMA_Channel_4
#define USART3_DMA_IRQn_VEC           DMA1_Stream1_IRQn

#define USART3_IRQ_PRIO               6U   /* 抢占优先级：同 Usart6，低于 LwIP/系统节拍无关 */
#define USART3_IRQ_SUB_PRIO           0U   /* 子优先级：两向量相同，保证不互相嵌套 */

/* 错误标志掩码：ORE 必须先读 SR 再读 DR 才能清 */
#define USART3_ERR_MASK               (USART_FLAG_ORE | USART_FLAG_FE | USART_FLAG_NE | USART_FLAG_PE)

/* 私有状态 --------------------------------------------------------------- */
static uint8_t s_rx_dma_buf[USART3_DMA_BUF_SIZE] __attribute__((aligned(4))); /* DMA 循环缓冲 */
static volatile uint16_t s_rx_pos = 0;      /* 上一次已搬走的 DMA 写位置 */
static uint8_t s_fifo_storage[USART3_FIFO_SIZE];
static CircleBuffer_t s_fifo;
static uint8_t s_ready = 0;

static uint8_t s_tx_buf[USART3_TX_BUF_SIZE]; /* 发送环缓冲（任务写、中断读） */
static volatile uint16_t s_tx_head = 0;      /* 写入位置 */
static volatile uint16_t s_tx_tail = 0;      /* 读出位置 */
static volatile uint16_t s_tx_used = 0;      /* 已占字节数：恒等于 (head + N - tail) % N */

Usart3_Stats_t g_usart3_stats;

/* 私有函数原型 ----------------------------------------------------------- */
static uint32_t Usart3_EnterCritical(void);
static void     Usart3_ExitCritical(uint32_t primask);
static void     Usart3_ClearStats(void);
static uint16_t Usart3_DmaWritePos(void);
static uint8_t  Usart3_MoveNewData(void);
static void     Usart3_DmaRestart(void);

/* 临界区：保存/恢复 PRIMASK，不无条件开中断（允许嵌套在上级临界区内） ---- */
/**
  * @brief  进入临界区：保存 PRIMASK 后关中断。
  *  
  * @param  无
  *   
  * @retval 进入前的 PRIMASK，供退出时恢复
  */
static uint32_t Usart3_EnterCritical(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

/**
  * @brief  退出临界区并恢复进入前的中断状态。
  *  
  * @param  primask  Usart3_EnterCritical 的返回值
  *   
  * @retval 无
  */
static void Usart3_ExitCritical(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/**
  * @brief  清零全部统计计数。
  *  
  * @param  无
  *   
  * @retval 无
  */
static void Usart3_ClearStats(void)
{
    uint8_t *p = (uint8_t *)&g_usart3_stats;
    uint32_t i;

    for (i = 0U; i < sizeof(Usart3_Stats_t); i++)
    {
        p[i] = 0U;
    }
}

/* 当前 DMA 写位置（0 ~ USART3_DMA_BUF_SIZE-1）
 * NDTR 理论上不会超过缓冲大小，越界时按 0 处理，宁可少搬也不越界。 */
/**
  * @brief  由 DMA 剩余计数反算本项目前写入位置。
  *  
  * @param  无
  *   
  * @retval 已写入的字节位置，异常时按 0 处理
  */
static uint16_t Usart3_DmaWritePos(void)
{
    uint16_t ndtr = (uint16_t)DMA_GetCurrDataCounter(USART3_DMA_STREAM);
    uint16_t pos;

    if (ndtr > USART3_DMA_BUF_SIZE)
    {
        pos = 0U;
    }
    else
    {
        pos = (uint16_t)(USART3_DMA_BUF_SIZE - ndtr);
        if (pos >= USART3_DMA_BUF_SIZE)
        {
            pos = 0U;
        }
    }
    return pos;
}

/* 把 DMA 缓冲里新增的字节搬进 FIFO；返回 1 表示确实写入了新数据 */
/**
  * @brief  把 DMA 缓冲区中新增的字节搬进软件 FIFO，处理回绕与溢出。
  *  
  * @param  无
  *   
  * @retval 1 = 本次有新数据；0 = 无新数据
  */
static uint8_t Usart3_MoveNewData(void)
{
    uint16_t pos = Usart3_DmaWritePos();
    uint16_t last = s_rx_pos;
    uint16_t n;
    uint32_t written;

    if (pos == last)
    {
        return 0U;                            /* 没有新字节（IDLE 空触发/重复中断） */
    }

    if (pos > last)
    {
        n = (uint16_t)(pos - last);
        written = CircleBuffer_Write(&s_fifo, &s_rx_dma_buf[last], n);
        g_usart3_stats.dma_bytes += n;
        g_usart3_stats.fifo_bytes += written;
        if (written < n)
        {
            g_usart3_stats.drop_full += (n - written);   /* FIFO 满：丢新字节，不阻塞 */
        }
    }
    else
    {
        /* 跨过数组尾部：先搬 [last, SIZE)，再搬 [0, pos)。
         * 只有第一段整段写进去才搬第二段，避免 FIFO 满时新旧数据顺序错乱。 */
        n = (uint16_t)(USART3_DMA_BUF_SIZE - last);
        written = CircleBuffer_Write(&s_fifo, &s_rx_dma_buf[last], n);
        g_usart3_stats.dma_bytes += n;
        g_usart3_stats.fifo_bytes += written;
        if (written < n)
        {
            g_usart3_stats.drop_full += (n - written);
        }
        else if (pos > 0U)
        {
            written = CircleBuffer_Write(&s_fifo, &s_rx_dma_buf[0], pos);
            g_usart3_stats.dma_bytes += pos;
            g_usart3_stats.fifo_bytes += written;
            if (written < pos)
            {
                g_usart3_stats.drop_full += (pos - written);
            }
        }
        else
        {
            /* pos == 0：第二段为空，无需搬运 */
        }
    }

    s_rx_pos = pos;
    return 1U;
}

/* DMA 出错后重建接收链路：清零全部标志、重置计数器、重开循环接收 */
/**
  * @brief  清标志并重新装载 DMA，使接收从缓冲区头部继续。
  *  
  * @param  无
  *   
  * @retval 无
  */
static void Usart3_DmaRestart(void)
{
    DMA_Cmd(USART3_DMA_STREAM, DISABLE);
    while (DMA_GetCmdStatus(USART3_DMA_STREAM) != DISABLE)
    {
        /* 等硬件真正停下（最多几个 AHB 周期） */
    }

    DMA1->LIFCR = DMA_LIFCR_CTCIF1 | DMA_LIFCR_CHTIF1 | DMA_LIFCR_CTEIF1 |
                  DMA_LIFCR_CDMEIF1 | DMA_LIFCR_CFEIF1;
    DMA_SetCurrDataCounter(USART3_DMA_STREAM, USART3_DMA_BUF_SIZE);
    s_rx_pos = 0U;
    DMA_Cmd(USART3_DMA_STREAM, ENABLE);

    g_usart3_stats.dma_restart++;
}

/**
  * @brief  配置 USART3（PB10/PB11）循环 DMA 接收与 TXE 中断发送。
  *  
  * @param  baudrate  波特率，传 0 使用默认值
  *   
  * @retval 无
  */
void Usart3_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef usart;
    DMA_InitTypeDef   dma;
    NVIC_InitTypeDef  nvic;

    if (baudrate == 0U)
    {
        baudrate = USART3_BAUDRATE;
    }

    /* 1. 先把外设与中断全部关掉，避免重入初始化时残留状态 */
    s_ready = 0U;
    NVIC_DisableIRQ(USART3_IRQn_VEC);
    NVIC_DisableIRQ(USART3_DMA_IRQn_VEC);

    USART_ITConfig(USART3, USART_IT_IDLE, DISABLE);
    USART_ITConfig(USART3, USART_IT_TXE, DISABLE);
    USART_ITConfig(USART3, USART_IT_ERR, DISABLE);
    USART_DMACmd(USART3, USART_DMAReq_Rx, DISABLE);
    USART_Cmd(USART3, DISABLE);

    DMA_Cmd(USART3_DMA_STREAM, DISABLE);
    while (DMA_GetCmdStatus(USART3_DMA_STREAM) != DISABLE)
    {
    }

    /* 2. 清软件状态 */
    (void)CircleBuffer_Init(&s_fifo, s_fifo_storage, USART3_FIFO_SIZE);
    s_rx_pos = 0U;
    s_tx_head = 0U;
    s_tx_tail = 0U;
    s_tx_used = 0U;
    Usart3_ClearStats();

    /* 3. 时钟 */
    RCC_AHB1PeriphClockCmd(USART3_GPIO_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(USART3_DMA_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(USART3_PERIPH_CLK, ENABLE);

    /* 4. GPIO：PB10=TX(AF 推挽)，PB11=RX(AF 上拉，模块没上电时不会悬空乱收) */
    GPIO_PinAFConfig(USART3_GPIO_PORT, USART3_TX_PIN_SOURCE, USART3_GPIO_AF);
    GPIO_PinAFConfig(USART3_GPIO_PORT, USART3_RX_PIN_SOURCE, USART3_GPIO_AF);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = USART3_TX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(USART3_GPIO_PORT, &gpio);

    gpio.GPIO_Pin   = USART3_RX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(USART3_GPIO_PORT, &gpio);

    /* 5. USART：115200 8N1，只开接收（发送由本驱动按需写 DR） */
    USART_StructInit(&usart);
    usart.USART_BaudRate            = baudrate;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART3, &usart);

    /* 6. DMA：USART3_DR -> 内存，字节、内存自增、循环模式、高优先级 */
    DMA_DeInit(USART3_DMA_STREAM);
    DMA_StructInit(&dma);
    dma.DMA_Channel            = USART3_DMA_CHANNEL;
    dma.DMA_PeripheralBaseAddr = (uint32_t)&USART3->DR;
    dma.DMA_Memory0BaseAddr    = (uint32_t)s_rx_dma_buf;
    dma.DMA_DIR                = DMA_DIR_PeripheralToMemory;
    dma.DMA_BufferSize         = USART3_DMA_BUF_SIZE;
    dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte;
    dma.DMA_Mode               = DMA_Mode_Circular;
    dma.DMA_Priority           = DMA_Priority_High;
    dma.DMA_FIFOMode           = DMA_FIFOMode_Disable;
    dma.DMA_FIFOThreshold      = DMA_FIFOThreshold_1QuarterFull;
    dma.DMA_MemoryBurst        = DMA_MemoryBurst_Single;
    dma.DMA_PeripheralBurst    = DMA_PeripheralBurst_Single;
    DMA_Init(USART3_DMA_STREAM, &dma);

    /* 7. 清一次残留错误标志（读 SR 再读 DR），否则 ORE 会阻止后续接收 */
    (void)USART3->SR;
    (void)USART3->DR;

    /* 8. NVIC：两个向量同抢占/同子优先级 */
    nvic.NVIC_IRQChannel                   = USART3_DMA_IRQn_VEC;
    nvic.NVIC_IRQChannelPreemptionPriority = USART3_IRQ_PRIO;
    nvic.NVIC_IRQChannelSubPriority        = USART3_IRQ_SUB_PRIO;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    nvic.NVIC_IRQChannel = USART3_IRQn_VEC;
    NVIC_Init(&nvic);

    /* 9. 使能顺序：DMA 中断 -> USART 的 DMA 请求 -> DMA 通道 -> USART -> 最后开 IDLE/EIE */
    DMA_ITConfig(USART3_DMA_STREAM, DMA_IT_HT | DMA_IT_TC | DMA_IT_TE | DMA_IT_DME | DMA_IT_FE, ENABLE);
    USART_DMACmd(USART3, USART_DMAReq_Rx, ENABLE);
    DMA_Cmd(USART3_DMA_STREAM, ENABLE);
    USART_Cmd(USART3, ENABLE);

    USART_ITConfig(USART3, USART_IT_ERR, ENABLE);
    USART_ITConfig(USART3, USART_IT_IDLE, ENABLE);

    s_ready = 1U;
}

/**
  * @brief  查询串口是否已完成初始化。
  *  
  * @param  无
  *   
  * @retval 1 = 已就绪；0 = 未初始化
  */
uint8_t Usart3_IsReady(void)
{
    return s_ready;
}

/**
  * @brief  从软件 FIFO 取出接收数据，单次最多 USART3_READ_MAX 字节。
  *  
  * @param  dst  接收缓冲区
  * @param  cap  缓冲区容量
  *   
  * @retval 实际读出的字节数
  */
uint16_t Usart3_Read(uint8_t *dst, uint16_t cap)
{
    uint32_t primask;
    uint32_t n;
    uint16_t limit;

    if ((s_ready == 0U) || (dst == 0) || (cap == 0U))
    {
        return 0U;
    }

    limit = (cap > USART3_READ_MAX) ? (uint16_t)USART3_READ_MAX : cap;

    primask = Usart3_EnterCritical();
    n = CircleBuffer_Read(&s_fifo, dst, (uint32_t)limit);
    Usart3_ExitCritical(primask);

    return (uint16_t)n;
}

/**
  * @brief  把数据放入发送环并启动 TXE 中断发送，不阻塞。
  *  
  * @param  src  待发送数据
  * @param  len  待发送字节数
  *   
  * @retval 实际放入发送环的字节数，小于 len 表示空间不足
  */
uint16_t Usart3_Write(const uint8_t *src, uint16_t len)
{
    uint32_t primask;
    uint16_t space;
    uint16_t n;
    uint16_t i;

    if ((s_ready == 0U) || (src == 0) || (len == 0U))
    {
        return 0U;
    }

    primask = Usart3_EnterCritical();
    space = (uint16_t)(USART3_TX_BUF_SIZE - s_tx_used);
    n = (len < space) ? len : space;
    for (i = 0U; i < n; i++)
    {
        s_tx_buf[s_tx_head] = src[i];
        s_tx_head = (uint16_t)((s_tx_head + 1U) % USART3_TX_BUF_SIZE);
    }
    s_tx_used = (uint16_t)(s_tx_used + n);
    Usart3_ExitCritical(primask);

    if (n < len)
    {
        g_usart3_stats.tx_drop += (uint32_t)(len - n);
    }

    if (n > 0U)
    {
        /* 打开 TXE 中断；若 DR 已经空，会立即进中断开始搬字节 */
        USART_ITConfig(USART3, USART_IT_TXE, ENABLE);
    }

    return n;
}

/**
  * @brief  查询发送环中尚未发完的字节数。
  *  
  * @param  无
  *   
  * @retval 待发送字节数
  */
uint16_t Usart3_TxPending(void)
{
    return s_tx_used;
}

/**
  * @brief  读取接收/发送统计与当前 FIFO 占用量。
  *  
  * @param  stats  输出结构，回填统计副本
  *   
  * @retval 无
  */
void Usart3_GetStats(Usart3_Stats_t *stats)
{
    uint32_t primask;

    if (stats == 0)
    {
        return;
    }

    primask = Usart3_EnterCritical();
    *stats = g_usart3_stats;
    stats->buffered   = CircleBuffer_GetUsed(&s_fifo);
    stats->tx_pending = s_tx_used;
    Usart3_ExitCritical(primask);
}

/**
  * @brief  在临界区内清零全部接收/发送统计。
  *  
  * @param  无
  *   
  * @retval  无
  */
void Usart3_ResetStats(void)
{
    uint32_t primask;

    primask = Usart3_EnterCritical();
    Usart3_ClearStats();
    Usart3_ExitCritical(primask);
}

/**
  * @brief  USART3 与 DMA1_Stream1 共用的中断处理：搬数据、清标志、维护发送环。
  *  
  * @param  无
  *   
  * @retval  1 = 收到新数据（需要唤醒任务）；0 = 无新数据。
  */
uint32_t Usart3_IrqHandler(void)
{
    uint8_t new_data = 0U;
    uint16_t sr;

    /* ---------------- DMA1_Stream1：半满 / 全满 / 传输错误 ---------------- */
    if (DMA_GetFlagStatus(USART3_DMA_STREAM, DMA_FLAG_HTIF1) != RESET)
    {
        DMA_ClearFlag(USART3_DMA_STREAM, DMA_FLAG_HTIF1);
        g_usart3_stats.ev_ht++;
        new_data |= Usart3_MoveNewData();
    }

    if (DMA_GetFlagStatus(USART3_DMA_STREAM, DMA_FLAG_TCIF1) != RESET)
    {
        DMA_ClearFlag(USART3_DMA_STREAM, DMA_FLAG_TCIF1);
        g_usart3_stats.ev_tc++;
        new_data |= Usart3_MoveNewData();
    }

    if (DMA_GetFlagStatus(USART3_DMA_STREAM, DMA_FLAG_TEIF1) != RESET)
    {
        DMA_ClearFlag(USART3_DMA_STREAM, DMA_FLAG_TEIF1);
        g_usart3_stats.dma_te++;
        Usart3_DmaRestart();                 /* 传输错误后必须重建，否则再也不会收 */
    }

    if (DMA_GetFlagStatus(USART3_DMA_STREAM, DMA_FLAG_DMEIF1) != RESET)
    {
        DMA_ClearFlag(USART3_DMA_STREAM, DMA_FLAG_DMEIF1);
        g_usart3_stats.dma_dme++;
    }

    if (DMA_GetFlagStatus(USART3_DMA_STREAM, DMA_FLAG_FEIF1) != RESET)
    {
        DMA_ClearFlag(USART3_DMA_STREAM, DMA_FLAG_FEIF1);
        g_usart3_stats.dma_fe++;
    }

    /* ---------------- USART3：错误 / 空闲 / 发送 ---------------- */
    sr = USART3->SR;

    if ((sr & USART3_ERR_MASK) != 0U)
    {
        /* 错误位只能靠"读 SR 再读 DR"清除；读 DR 会顺带取走当前字节，
         * DMA 已搬走的那一字节按损坏丢弃，这里只做计数。 */
        if ((sr & USART_FLAG_ORE) != 0U)
        {
            g_usart3_stats.err_ore++;
        }
        if ((sr & USART_FLAG_FE) != 0U)
        {
            g_usart3_stats.err_fe++;
        }
        if ((sr & USART_FLAG_NE) != 0U)
        {
            g_usart3_stats.err_ne++;
        }
        if ((sr & USART_FLAG_PE) != 0U)
        {
            g_usart3_stats.err_pe++;
        }
        (void)USART3->DR;
    }

    if ((sr & USART_FLAG_IDLE) != 0U)
    {
        g_usart3_stats.ev_idle++;

        /* 清 IDLECF 的唯一办法也是读 SR 再读 DR。
         * 若此刻有字节正躺在 DR（RXNE=1）而 DMA 仍在工作，读 DR 会从 DMA 手里
         * 抢走一个字节；这种情况下故意不读，让标志把中断再触发一次，
         * 等 DMA 取走字节（RXNE 清）后再清。DMA 已停时则必须读，否则中断会锁死。 */
        if (((USART3->SR & USART_FLAG_RXNE) == 0U) ||
            ((USART3_DMA_STREAM->CR & DMA_SxCR_EN) == 0U))
        {
            (void)USART3->DR;
        }
        else
        {
            g_usart3_stats.ev_idle_busy++;
        }

        new_data |= Usart3_MoveNewData();    /* IDLE 不代表报文边界，只是"该搬一次" */
    }

    if (USART_GetITStatus(USART3, USART_IT_TXE) != RESET)
    {
        g_usart3_stats.tx_irq++;

        if (s_tx_used == 0U)
        {
            USART_ITConfig(USART3, USART_IT_TXE, DISABLE);   /* 没数据就关中断，避免空转 */
        }
        else
        {
            USART3->DR = s_tx_buf[s_tx_tail];
            s_tx_tail = (uint16_t)((s_tx_tail + 1U) % USART3_TX_BUF_SIZE);
            s_tx_used--;
            g_usart3_stats.tx_bytes++;
        }
    }

    return (uint32_t)new_data;
}

/* 向量入口不在这里：USART3_IRQHandler / DMA1_Stream1_IRQHandler 集中放在
 * User/stm32f4xx_it.c（与 UART5 / USART6 的既有分工一致），
 * 那里调用 Usart3_IrqHandler() 拿到"是否有新字节"，并负责唤醒网络任务。 */

/************************ (C) COPYRIGHT *****END OF FILE****/

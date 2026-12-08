/**
  ******************************************************************************
  * @file    Usart6.c
  * @brief   USART6 循环 DMA 接收驱动实现（IMU / YIS 私有协议，T019/V1）
  * @author  DSH
  * @date    2026-12-08
  *
  * 接收链路：
  *   USART6_RX(PC7) -> DMA2_Stream1/Ch5 循环模式 -> s_rx_dma_buf[512]
  *   -> HT/TC/IDLE/错误中断里按 NDTR 计算"新增跨度" -> CircleBuffer[2048]
  *   -> 任务侧 Usart6_Read() 每次最多取 128 字节 -> Imu_Feed() 解析
  *
  * 为什么 DMA 与 USART 两个中断都要取数据：
  *   HT/TC 只在半满/全满时来，最新的几个字节可能还没等到下一个事件；
  *   IDLE 在总线空闲时来，能把尾部零散字节及时搬走。
  *   两者共用同一个"已消费位置" s_rx_pos，重复进入不会重复搬运。
  *
  * 为什么 s_rx_pos 不需要临界区：
  *   USART6 与 DMA2_Stream1 在 NVIC 中同抢占优先级(6)且同子优先级(0)，
  *   同一时刻只有一个 ISR 在跑，不会互相嵌套；任务侧从不读写 s_rx_pos。
  *
  * 已知限制（AP.3 要求写明）：
  *   NDTR 只能反映"当前写指针"。若两次服务之间 DMA 恰好转满一整圈
  *   （512 B @460800 8N1 约 11.1 ms），写指针绕回与上次相同的值，
  *   本驱动按"无新数据"处理，那一段被新数据覆盖且无法检测。
  *   正常调度下 FIFO 空->满需约 44.4 ms，远大于 11.1 ms，因此该窗口只在
  *   长时间关中断/关调度时才会出现；一旦出现，由协议层校验失败自行重同步。
  *
  * 寄存器直写的两处说明：
  *   1) 本工程的 stm32f4xx.h（ST F4 SPL V1.8.1）沿用了 F1 的 USART_TypeDef，
  *      没有声明 ICR。F4 的 IDLE/ORE 等标志只能通过 ICR 清除（RM0090 §30.6.7），
  *      故按偏移 0x20 直接访问，见 USART6_ICR_REG。
  *   2) USART_ITConfig() 对 IDLE/ERR 选择 CR1/CR3 的实现随库版本而异，
  *      这里直接写 CR1.IDLEIE 与 CR3.EIE，避免依赖该行为。
  ******************************************************************************
  */

#include "Usart6.h"

#include "stm32f4xx.h"
#include "CircleBuffer.h"

#include <stddef.h>
#include <string.h>

/* ==========================================================================
 * 引脚、DMA 与中断参数（唯一出现端口/脚号/通道号的地方）
 * ========================================================================== */
#define USART6_GPIO_PORT        GPIOC
#define USART6_GPIO_CLK         RCC_AHB1Periph_GPIOC
#define USART6_RX_PIN           GPIO_Pin_7
#define USART6_RX_PINSRC        GPIO_PinSource7
#define USART6_GPIO_AF          GPIO_AF_USART6

#define USART6_PERIPH_CLK       RCC_APB2Periph_USART6

#define USART6_DMA_STREAM       DMA2_Stream1
#define USART6_DMA_CHANNEL      DMA_Channel_5
#define USART6_DMA_CLK          RCC_AHB1Periph_DMA2

/* 中断优先级：与 UART5(1) 不同，取 6/0；>= configMAX_SYSCALL_INTERRUPT_PRIORITY(5)，
 * 因此这两个 ISR 里可以调用 xTaskNotifyFromISR 一类的 FromISR 接口。 */
#define USART6_IRQ_PREEMPT_PRIO 6U
#define USART6_IRQ_SUB_PRIO     0U

/* USART6 需要处理的错误标志 */
#define USART6_SR_ERR_MASK      (USART_FLAG_ORE | USART_FLAG_FE | USART_FLAG_NE | USART_FLAG_PE)

/* USART ICR（offset 0x20）：本工程头文件未声明该成员，按 RM0090 直接访问 ----- */
#define USART6_ICR_REG          (*(volatile uint32_t *)(USART6_BASE + 0x20U))
#define USART6_ICR_PECF         (1UL << 0)
#define USART6_ICR_FECF         (1UL << 1)
#define USART6_ICR_NCF          (1UL << 2)
#define USART6_ICR_ORECF        (1UL << 3)
#define USART6_ICR_IDLECF       (1UL << 4)

/* DMA2_Stream1 在 LISR 中的标志位（RM0090 §10.5.1，每个 stream 占 6 位）：
 *   bit6 FEIF1、bit8 DMEIF1、bit9 TEIF1、bit10 HTIF1、bit11 TCIF1
 * LIFCR 用相同位位置写 1 清除。 */
#define USART6_DMA_FEIF         (1UL << 6)
#define USART6_DMA_DMEIF        (1UL << 8)
#define USART6_DMA_TEIF         (1UL << 9)
#define USART6_DMA_HTIF         (1UL << 10)
#define USART6_DMA_TCIF         (1UL << 11)
#define USART6_DMA_LIFCR_ALL    (USART6_DMA_FEIF | USART6_DMA_DMEIF | USART6_DMA_TEIF | \
                                 USART6_DMA_HTIF | USART6_DMA_TCIF)

/* ==========================================================================
 * 文件内私有状态
 * ========================================================================== */
/* DMA 循环缓冲：必须放在主 SRAM（0x2000_0000），不能放 CCM（0x1000_0000），
 * 否则 DMA 访问不到。4 字节对齐满足 DMA 内存传输要求。 */
static uint8_t        s_rx_dma_buf[USART6_DMA_BUF_SIZE] __attribute__((aligned(4)));

/* 已消费到的写指针位置 [0, USART6_DMA_BUF_SIZE)，只由中断写 */
static volatile uint16_t s_rx_pos = 0U;

/* 软件 FIFO：中断写、任务读；CircleBuffer 自身不带锁，互斥由本文件负责 */
static uint8_t        s_fifo_storage[USART6_FIFO_SIZE];
static CircleBuffer_t s_fifo;

/* 统计快照（非 static，Watch 可直接展开） */
Usart6_Stats_t g_usart6_stats;

static uint8_t s_ready = 0U;  /* Init 完成后置 1；Usart6_Read 仅在此时工作 */

/* ==========================================================================
 * 私有工具
 * ========================================================================== */

/* 进入临界区：保存 PRIMASK 后关中断；返回原值供恢复（与 Uart5.c 同一约定） */
/**
  * @brief  进入临界区：保存 PRIMASK 后关中断。
  *  
  * @param  无
  *   
  * @retval 进入前的 PRIMASK，供退出时恢复
  */
static uint32_t Usart6_EnterCritical(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    return primask;
}

/* 退出临界区：按保存值恢复（原为 0 才重新开中断） */
/**
  * @brief  退出临界区并恢复进入前的中断状态。
  *  
  * @param  primask  Usart6_EnterCritical 的返回值
  *   
  * @retval 无
  */
static void Usart6_ExitCritical(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/* 统计清零：调用方负责临界区（ResetStats 会加锁，Init 阶段无并发） */
/**
  * @brief  清零全部统计计数。
  *  
  * @param  无
  *   
  * @retval 无
  */
static void Usart6_ClearStats(void)
{
    memset(&g_usart6_stats, 0, sizeof(g_usart6_stats));
    g_usart6_stats.buffered = CircleBuffer_GetUsed(&s_fifo);
}

/* 当前 DMA 写指针：NDTR 从 SIZE 递减到 0，0 表示刚好重装 */
/**
  * @brief  由 DMA 剩余计数反算本项目前写入位置。
  *  
  * @param  无
  *   
  * @retval 已写入的字节位置，异常时按 0 处理
  */
static uint16_t Usart6_DmaWritePos(void)
{
    uint32_t ndtr = DMA_GetCurrDataCounter(USART6_DMA_STREAM);
    uint16_t pos;

    if (ndtr > (uint32_t)USART6_DMA_BUF_SIZE)
    {
        pos = 0U;  /* 异常值按 0 处理，宁可少搬也不越界 */
    }
    else
    {
        pos = (uint16_t)((uint32_t)USART6_DMA_BUF_SIZE - ndtr);
        if (pos >= (uint16_t)USART6_DMA_BUF_SIZE)
        {
            pos = 0U;
        }
    }

    return pos;
}

/**
  * @brief  把 DMA 缓冲区中新增的字节搬进软件 FIFO，处理回绕与溢出。
  *  
  * @param  无
  *   
  * @retval 1 = 本次有新数据；0 = 无新数据
  */
static uint8_t Usart6_MoveNewData(void)
{
    uint16_t last = s_rx_pos;
    uint16_t pos  = Usart6_DmaWritePos();
    uint32_t want = 0U;
    uint32_t got  = 0U;

    if (pos == last)
    {
        /* 无新数据；也可能是 DMA 恰好绕满一圈（见文件头的已知限制） */
        return 0U;
    }

    if (pos > last)
    {
        want = (uint32_t)(pos - last);
        got  = CircleBuffer_Write(&s_fifo, &s_rx_dma_buf[last], want);
    }
    else
    {
        uint32_t first  = (uint32_t)(USART6_DMA_BUF_SIZE - last);
        uint32_t second = (uint32_t)pos;
        uint32_t got2;

        got = CircleBuffer_Write(&s_fifo, &s_rx_dma_buf[last], first);
        want = first + second;

        if (got == first)
        {
            /* 前半段写满才写第二段，避免第二段插到前半段之前 */
            got2 = CircleBuffer_Write(&s_fifo, &s_rx_dma_buf[0], second);
            got += got2;
        }
        /* 前半段未写完时，后半段一并丢弃（want 已含两段，差额计入 drop_full） */
    }

    s_rx_pos = pos;
    g_usart6_stats.dma_bytes += want;
    g_usart6_stats.fifo_bytes += got;
    if (got < want)
    {
        g_usart6_stats.drop_full += (want - got);
    }

    return (got != 0U) ? 1U : 0U;
}

/**
  * @brief  清标志并重新装载 DMA，使接收从缓冲区头部继续。
  *  
  * @param  无
  *   
  * @retval  无
  */
static void Usart6_DmaRestart(void)
{
    DMA_Cmd(USART6_DMA_STREAM, DISABLE);
    while (DMA_GetCmdStatus(USART6_DMA_STREAM) != DISABLE)
    {
        /* 等待 EN 真正清零（正在传输的最后一个字节结束后才会生效） */
    }

    DMA2->LIFCR = USART6_DMA_LIFCR_ALL;
    DMA_SetCurrDataCounter(USART6_DMA_STREAM, USART6_DMA_BUF_SIZE);
    s_rx_pos = 0U;
    DMA_Cmd(USART6_DMA_STREAM, ENABLE);

    g_usart6_stats.dma_restart++;
}

/* ==========================================================================
 * 公开接口
 * ========================================================================== */

/**
  * @brief  配置 USART6 循环 DMA 接收（IMU 专用）。
  *  
  * @param  baudrate  波特率，传 0 使用默认值
  *   
  * @retval 无
  */
void Usart6_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef  gpio;   /* PC7 复用配置：AF8、上拉、推挽、50 MHz */
    USART_InitTypeDef usart;  /* 串口参数：460800 / 8N1 / 只开接收 */
    DMA_InitTypeDef   dma;    /* DMA2_Stream1/Ch5：外设->内存、字节、循环 */
    NVIC_InitTypeDef  nvic;   /* 两个中断：抢占 6、子优先级 0 */

    if (baudrate == 0U)
    {
        baudrate = USART6_BAUDRATE;
    }

    s_ready = 0U;

    /* 0. 先停中断、DMA 与串口，避免重新配置期间进中断 */
    NVIC_DisableIRQ(USART6_IRQn);
    NVIC_DisableIRQ(DMA2_Stream1_IRQn);
    USART6->CR1 &= (uint16_t)~USART_CR1_IDLEIE;
    USART6->CR3 &= (uint16_t)~USART_CR3_EIE;
    USART_DMACmd(USART6, USART_DMAReq_Rx, DISABLE);
    DMA_Cmd(USART6_DMA_STREAM, DISABLE);
    while (DMA_GetCmdStatus(USART6_DMA_STREAM) != DISABLE)
    {
        /* 等 DMA 真正停下，否则后面的 DMA_DeInit 可能被拒绝 */
    }
    USART_Cmd(USART6, DISABLE);

    /* 1. FIFO、写指针与统计归零 */
    CircleBuffer_Init(&s_fifo, s_fifo_storage, USART6_FIFO_SIZE);
    s_rx_pos = 0U;
    Usart6_ClearStats();

    /* 2. 时钟：GPIO / USART6(APB2) / DMA2(AHB1) */
    RCC_AHB1PeriphClockCmd(USART6_GPIO_CLK, ENABLE);
    RCC_APB2PeriphClockCmd(USART6_PERIPH_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(USART6_DMA_CLK, ENABLE);

    /* 3. RX 引脚 PC7 -> AF8（TX PC6 预留，本版本不配置） */
    GPIO_PinAFConfig(USART6_GPIO_PORT, USART6_RX_PINSRC, USART6_GPIO_AF);
    gpio.GPIO_Pin   = USART6_RX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(USART6_GPIO_PORT, &gpio);

    /* 4. USART6：8N1、只开接收 */
    USART_StructInit(&usart);
    usart.USART_BaudRate            = baudrate;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_Mode                = USART_Mode_Rx;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_Init(USART6, &usart);

    /* 5. DMA2_Stream1/Ch5：USART6_RX 的固定映射，循环模式 */
    DMA_DeInit(USART6_DMA_STREAM);
    DMA_StructInit(&dma);
    dma.DMA_Channel            = USART6_DMA_CHANNEL;
    dma.DMA_PeripheralBaseAddr = (uint32_t)&USART6->DR;
    dma.DMA_Memory0BaseAddr    = (uint32_t)s_rx_dma_buf;
    dma.DMA_DIR                = DMA_DIR_PeripheralToMemory;
    dma.DMA_BufferSize         = USART6_DMA_BUF_SIZE;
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
    DMA_Init(USART6_DMA_STREAM, &dma);

    /* 6. 清上电残留：读 SR 再读 DR（清 ORE/RXNE），ICR 清错误，LIFCR 清 DMA 标志 */
    (void)USART6->SR;
    (void)USART6->DR;
    USART6_ICR_REG = (USART6_ICR_PECF | USART6_ICR_FECF | USART6_ICR_NCF |
                      USART6_ICR_ORECF | USART6_ICR_IDLECF);
    DMA2->LIFCR = USART6_DMA_LIFCR_ALL;

    /* 7. NVIC：两个中断同级（6/0），可调用 FromISR 接口 */
    nvic.NVIC_IRQChannel                   = USART6_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = USART6_IRQ_PREEMPT_PRIO;
    nvic.NVIC_IRQChannelSubPriority        = USART6_IRQ_SUB_PRIO;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    nvic.NVIC_IRQChannel                   = DMA2_Stream1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = USART6_IRQ_PREEMPT_PRIO;
    nvic.NVIC_IRQChannelSubPriority        = USART6_IRQ_SUB_PRIO;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    /* 8. 使能顺序：先 DMA 事件与请求，再开串口，最后开 UART 中断。
     *    这样第一个字节到达时 DMA 已经就绪，不会落进 RDR 触发 ORE。 */
    DMA_ITConfig(USART6_DMA_STREAM,
                 DMA_IT_HT | DMA_IT_TC | DMA_IT_TE | DMA_IT_DME | DMA_IT_FE,
                 ENABLE);
    USART_DMACmd(USART6, USART_DMAReq_Rx, ENABLE);
    DMA_Cmd(USART6_DMA_STREAM, ENABLE);
    USART_Cmd(USART6, ENABLE);

    USART6->CR1 |= (uint16_t)USART_CR1_IDLEIE;
    USART6->CR3 |= (uint16_t)USART_CR3_EIE;

    s_ready = 1U;
}

/**
  * @brief  查询串口是否已完成初始化。
  *  
  * @param  无
  *   
  * @retval 1 = 已就绪；0 = 未初始化
  */
uint8_t Usart6_IsReady(void)
{
    return s_ready;
}

/**
  * @brief  关闭 USART6 的错误中断（FE/NE/ORE），保留 DMA 事件与 IDLE 中断。
  *  
  * @param  无
  *   
  * @retval 无
  *
  * @note   只清 CR3.EIE，不动 DMA 的 HT/TC/TE/DME/FE 事件中断，也不关 USART6 本身，
  *         因此 DMA 接收链路与 IDLE 断帧检测照常工作，只是不再因线路噪声/帧错
  *         反复进中断。清完 EIE 后顺手把已挂起的错误标志清掉，避免第一次进中断
  *         又读到残留标志。
  */
void Usart6_ErrorIrqDisable(void)
{
    USART6->CR3 &= (uint16_t)~USART_CR3_EIE;
    USART6_ICR_REG = (USART6_ICR_PECF | USART6_ICR_FECF | USART6_ICR_NCF |
                      USART6_ICR_ORECF);
}

/**
  * @brief  把 USART6 接收链路的全部中断关死（外设与 DMA 仍保持配置与运行）。
  *  
  * @param  无
  *   
  * @retval 无
  *
  * @note   依次关掉 IDLEIE、EIE、DMA 的 HT/TC/TE/DME/FE 事件中断，并在 NVIC 里
  *         屏蔽 USART6 与 DMA2_Stream1 两个向量。串口照旧接收、DMA 照旧搬数据，
  *         只是不再进任何接收中断——用来判定"tick 丢失是否来自这两个中断向量"。
  *         仅供 T024 阶段 9 的隔离实验使用。
  */
void Usart6_RxIrqDisableAll(void)
{
    USART6->CR1 &= (uint16_t)~USART_CR1_IDLEIE;
    USART6->CR3 &= (uint16_t)~USART_CR3_EIE;
    USART6_ICR_REG = (USART6_ICR_PECF | USART6_ICR_FECF | USART6_ICR_NCF |
                      USART6_ICR_ORECF | USART6_ICR_IDLECF);
    DMA_ITConfig(USART6_DMA_STREAM,
                 DMA_IT_HT | DMA_IT_TC | DMA_IT_TE | DMA_IT_DME | DMA_IT_FE,
                 DISABLE);
    NVIC_DisableIRQ(USART6_IRQn);
    NVIC_DisableIRQ(DMA2_Stream1_IRQn);
}

/**
  * @brief  只放开 DMA2_Stream1 的事件中断（HT/TC/TE/DME/FE），USART6 向量保持屏蔽。
  *  
  * @param  无
  *   
  * @retval 无
  *
  * @note   配合 Usart6_RxIrqDisableAll() 做二分：若只开这一路就复现 tick 丢失，
  *         说明风暴来自 DMA 事件（最可能是 TEIF 反复触发导致的重启循环）；
  *         若波形仍干净，则元凶在 USART6 向量的 IDLE/EIE 上。仅供 T024 实验使用。
  */
void Usart6_RxIrqEnableDmaOnly(void)
{
    USART6->CR1 &= (uint16_t)~USART_CR1_IDLEIE;
    USART6->CR3 &= (uint16_t)~USART_CR3_EIE;
    DMA_ITConfig(USART6_DMA_STREAM,
                 DMA_IT_HT | DMA_IT_TC | DMA_IT_TE | DMA_IT_DME | DMA_IT_FE,
                 ENABLE);
    NVIC_EnableIRQ(DMA2_Stream1_IRQn);
}

/**
  * @brief  只放开 USART6 向量（IDLEIE + EIE），DMA 事件中断与向量保持屏蔽。
  *  
  * @param  无
  *   
  * @retval 无
  *
  * @note   与 Usart6_RxIrqEnableDmaOnly() 互补的二分实验。仅供 T024 使用。
  */
void Usart6_RxIrqEnableUsartOnly(void)
{
    DMA_ITConfig(USART6_DMA_STREAM,
                 DMA_IT_HT | DMA_IT_TC | DMA_IT_TE | DMA_IT_DME | DMA_IT_FE,
                 DISABLE);
    NVIC_DisableIRQ(DMA2_Stream1_IRQn);
    USART6->CR1 |= (uint16_t)USART_CR1_IDLEIE;
    USART6->CR3 |= (uint16_t)USART_CR3_EIE;
    NVIC_EnableIRQ(USART6_IRQn);
}

/**
  * @brief  从软件 FIFO 取出接收数据，单次最多 USART6_READ_MAX 字节。
  *  
  * @param  dst  接收缓冲区
  * @param  cap  缓冲区容量
  *   
  * @retval 实际读出的字节数
  */
uint16_t Usart6_Read(uint8_t *dst, uint16_t cap)
{
    uint32_t primask;
    uint32_t got;
    uint16_t limit;

    if ((s_ready == 0U) || (dst == NULL) || (cap == 0U))
    {
        return 0U;
    }

    limit = (cap > (uint16_t)USART6_READ_MAX) ? (uint16_t)USART6_READ_MAX : cap;

    primask = Usart6_EnterCritical();
    got = CircleBuffer_Read(&s_fifo, dst, (uint32_t)limit);
    Usart6_ExitCritical(primask);

    return (uint16_t)got;
}

/**
  * @brief  读取实时统计（DMA 事件、错误与 FIFO 占用量）。
  *  
  * @param  stats  输出结构，回填统计副本
  *   
  * @retval 无
  */
void Usart6_GetStats(Usart6_Stats_t *stats)
{
    uint32_t primask;

    if (stats == NULL)
    {
        return;
    }

    primask = Usart6_EnterCritical();
    *stats = g_usart6_stats;
    stats->buffered = CircleBuffer_GetUsed(&s_fifo);
    Usart6_ExitCritical(primask);
}

/**
  * @brief  在临界区内清零统计。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Usart6_ResetStats(void)
{
    uint32_t primask;

    primask = Usart6_EnterCritical();
    Usart6_ClearStats();
    Usart6_ExitCritical(primask);
}

/**
  * @brief  USART6 与 DMA2_Stream1 共用的中断处理：搬数据、清标志、必要时重启 DMA。
  *  
  * @param  无
  *   
  * @retval 1 = 本次收到了新字节；0 = 无新数据
  */
uint32_t Usart6_IrqHandler(void)
{
    uint32_t flags;
    uint16_t sr;

    /* ---- DMA2_Stream1：先清事件再搬数据，避免同一事件被重复计数 ---- */
    flags = DMA2->LISR;

    if ((flags & USART6_DMA_HTIF) != 0U)
    {
        g_usart6_stats.ev_ht++;
        DMA2->LIFCR = USART6_DMA_HTIF;
    }

    if ((flags & USART6_DMA_TCIF) != 0U)
    {
        g_usart6_stats.ev_tc++;
        DMA2->LIFCR = USART6_DMA_TCIF;
    }

    if ((flags & USART6_DMA_TEIF) != 0U)
    {
        g_usart6_stats.dma_te++;
        DMA2->LIFCR = USART6_DMA_TEIF;
    }

    if ((flags & USART6_DMA_DMEIF) != 0U)
    {
        g_usart6_stats.dma_dme++;
        DMA2->LIFCR = USART6_DMA_DMEIF;
    }

    if ((flags & USART6_DMA_FEIF) != 0U)
    {
        g_usart6_stats.dma_fe++;
        DMA2->LIFCR = USART6_DMA_FEIF;
    }

    /* ---- USART6：错误优先处理 ---- */
    sr = USART6->SR;

    if ((sr & USART6_SR_ERR_MASK) != 0U)
    {
        if ((sr & USART_FLAG_ORE) != 0U)
        {
            g_usart6_stats.err_ore++;
        }
        if ((sr & USART_FLAG_FE) != 0U)
        {
            g_usart6_stats.err_fe++;
        }
        if ((sr & USART_FLAG_NE) != 0U)
        {
            g_usart6_stats.err_ne++;
        }
        if ((sr & USART_FLAG_PE) != 0U)
        {
            g_usart6_stats.err_pe++;
        }

        /* 读 DR 取走引起 ORE 的那一字节，再写 ICR 清标志；
         * 只写 ICR 不清 DR 的话，ORE 会在下一个字节立刻重现。 */
        (void)USART6->DR;
        USART6_ICR_REG = (USART6_ICR_PECF | USART6_ICR_FECF |
                          USART6_ICR_NCF | USART6_ICR_ORECF);
    }
    else if ((sr & USART_FLAG_RXNE) != 0U)
    {
        /* DMA 模式下 RXNE 中断并未使能；若命中说明 DMA 通道配置异常。
         * 读走字节避免 ORE 连锁，并计数暴露问题。 */
        (void)USART6->DR;
        g_usart6_stats.err_rxne++;
    }

    if ((sr & USART_FLAG_IDLE) != 0U)
    {
        g_usart6_stats.ev_idle++;
        USART6_ICR_REG = USART6_ICR_IDLECF;
    }

    /* ---- 统一搬运：无论哪个事件醒来，都按当前写指针补齐 ---- */
    {
        uint8_t new_data = Usart6_MoveNewData();

        if ((flags & USART6_DMA_TEIF) != 0U)
        {
            /* TE 时 DMA 已自动关闭：搬完可搬的数据后重启，恢复接收 */
            Usart6_DmaRestart();
        }

        return (new_data != 0U) ? 1U : 0U;
    }
}

/************************ (C) COPYRIGHT *****END OF FILE****/

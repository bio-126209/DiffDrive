/**
  ******************************************************************************
  * @file    Usart2.c
  * @brief   USART2 驱动层：RK3588 上位机底盘控制链路（PA2=TX / PA3=RX）
  * @author  DSH
  * @date    2026-12-08
  *
  * @note    与 Usart6.c 同一框架、同一临界区约定（PRIMASK 保存/恢复），
  *          差别只在方向与时间戳：
  *          1) USART6 是 DMA 循环接收、块级搬运；本链路要求"每个字节的到达
  *             时刻"，DMA 循环缓冲只能给出块时间，故接收改走 RXNE 字节中断，
  *             在中断里取 DWT->CYCCNT 与字节一起压进 FIFO（硬约束 3）。
  *          2) 发送必须用 DMA（硬约束 4）：DMA1 Stream6 / Channel4 是
  *             USART2_TX 的固定映射。80 B 在 115200 下要 6.9 ms，阻塞发送会
  *             吃掉 10 ms 控制拍。
  *          3) 中断里只搬字节：读 SR/DR、取 CYCCNT、写 5 字节记录、计数。
  *             不解析帧、不组包、不 printf。
  *
  *          本文件不依赖任何协议常量，帧格式在 app_Link.c。
  ******************************************************************************
  */

#include "Usart2.h"

#include "stm32f4xx.h"
#include "CircleBuffer.h"

#include <stddef.h>
#include <string.h>

/* ==========================================================================
 * 引脚、DMA 与中断参数（唯一出现端口/脚号/通道号的地方）
 * ========================================================================== */
#define USART2_GPIO_PORT        GPIOA
#define USART2_GPIO_CLK         RCC_AHB1Periph_GPIOA
#define USART2_TX_PIN           GPIO_Pin_2
#define USART2_TX_PINSRC        GPIO_PinSource2
#define USART2_RX_PIN           GPIO_Pin_3
#define USART2_RX_PINSRC        GPIO_PinSource3
#define USART2_GPIO_AF          GPIO_AF_USART2

#define USART2_PERIPH_CLK       RCC_APB1Periph_USART2

#define USART2_DMA_STREAM       DMA1_Stream6
#define USART2_DMA_CHANNEL      DMA_Channel_4
#define USART2_DMA_CLK          RCC_AHB1Periph_DMA1

/* 中断优先级：与 USART3/USART6 一致取 6/0，
 * >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY(5)，所以这两个 ISR 里
 * 可以调用 xTaskNotifyFromISR 一类接口（本版不需要，留作扩展）。 */
#define USART2_IRQ_PREEMPT_PRIO 6U
#define USART2_IRQ_SUB_PRIO     0U

/* USART2 需要处理的错误标志 */
#define USART2_SR_ERR_MASK      (USART_FLAG_ORE | USART_FLAG_FE | USART_FLAG_NE | USART_FLAG_PE)

/* USART ICR（offset 0x20）：本工程头文件（SPL V1.8.1，沿用 F1 的 USART_TypeDef）
 * 未声明该成员，按 RM0090 §30.6.7 直接访问，与 Usart6.c 同一处理。 */
#define USART2_ICR_REG          (*(volatile uint32_t *)(USART2_BASE + 0x20U))
#define USART2_ICR_PECF         (1UL << 0)
#define USART2_ICR_FECF         (1UL << 1)
#define USART2_ICR_NCF          (1UL << 2)
#define USART2_ICR_ORECF        (1UL << 3)
#define USART2_ICR_IDLECF       (1UL << 4)
#define USART2_ICR_TCCF         (1UL << 6)   /* 传输完成清标志 */

/* DMA1_Stream6 的标志位在 HIFCR（不是 LIFCR！RM0090 §10.5.2）：
 *   LIFCR 管 stream0~3，HIFCR 管 stream4~7；两个寄存器里每个 stream 占 6 位，
 *   组内偏移与 HISR 完全一致：
 *     stream4 -> bit0  起    stream5 -> bit6  起
 *     stream6 -> bit16 起    stream7 -> bit22 起
 *   即 stream6 的 TCIF6 在 bit21，不是 bit17。写错位会让 TC 标志永远清不掉，
 *   DMA 中断反复重入形成中断风暴，任务全饿死，约 2 s 后被 IWDG 复位。
 *   HIFCR 写 1 清除对应标志。
 * 注意不能用 1UL << 36：ARMCC 在 ARM 模式下 unsigned long 是 32 位，
 * 移位超过 31 位是未定义行为（实测会得到 0，标志永远清不掉、中断反复进）。 */
#define USART2_DMA_FEIF6        (1UL << 16)
#define USART2_DMA_DMEIF6       (1UL << 18)
#define USART2_DMA_TEIF6        (1UL << 19)
#define USART2_DMA_HTIF6        (1UL << 20)
#define USART2_DMA_TCIF6        (1UL << 21)
#define USART2_DMA_FLAGS_ALL    (USART2_DMA_FEIF6 | USART2_DMA_DMEIF6 | USART2_DMA_TEIF6 | \
                                 USART2_DMA_HTIF6 | USART2_DMA_TCIF6)

/* 记录 = 1 字节数据 + 4 字节 CYCCNT（小端）。用 CircleBuffer 存记录，
 * 写之前先确认空余 >= 5 字节，保证记录不会被拆到环的两端之外。 */
#define USART2_REC_BYTES        5U

/* 关流等待的上限（纯空转次数，不是时间）。168 MHz 下 10 万次 ≈ 几毫秒，
 * 正常关流只需要几十个周期，这个上限只在硬件异常时才会用到。 */
#define USART2_DMA_WAIT_LOOPS   100000U

/* TX 槽状态 */
#define USART2_SLOT_FREE        0U
#define USART2_SLOT_FILLING     1U   /* 已划给某个调用者，正在拷贝数据 */
#define USART2_SLOT_QUEUED      2U   /* 数据就绪，等 DMA 取 */
#define USART2_SLOT_INFLIGHT    3U   /* DMA 正在发 */

/* ==========================================================================
 * 文件内私有状态
 * ========================================================================== */

/* 接收 FIFO：中断写、任务读。CircleBuffer 自身不带锁，互斥由本文件负责。 */
static uint8_t        s_fifo_storage[USART2_FIFO_STORAGE]; /**< 接收 FIFO 的存储区 */
static CircleBuffer_t s_fifo; /**< 接收环形缓冲实例：中断写、任务读，互斥由本文件负责 */

/* 发送帧槽：DMA 的起始地址必须固定不变，所以不让调用者传缓冲进来，
 * 而是拷进这些槽。槽必须在主 SRAM（DMA 访问不到 CCM）。 */
static uint8_t        s_tx_data[USART2_TX_SLOT_NUM][USART2_TX_SLOT_BYTES] __attribute__((aligned(4)));
static uint16_t       s_tx_len[USART2_TX_SLOT_NUM];     /**< 每槽有效字节数，0 表示空槽 */
static uint8_t        s_tx_state[USART2_TX_SLOT_NUM];   /* USART2_SLOT_* */
static uint8_t        s_tx_hi[USART2_TX_SLOT_NUM];      /* 1 = 高优先级（ACK） */

static uint8_t        s_tx_inflight = 0xFFU;            /* 0xFF = 无 */

static uint8_t        s_tx_busy     = 0U;               /* 1 = DMA 正在发 */

/* 统计快照（非 static，Watch 可直接展开） */
Usart2_Stats_t g_usart2_stats;

static uint8_t s_ready = 0U; /**< Init 完成后置 1；未初始化时收发接口直接返回失败 */

/* ==========================================================================
 * 私有工具
 * ========================================================================== */

/**
  * @brief  进入临界区：保存 PRIMASK 后关中断。
  * @retval 进入前的 PRIMASK，供退出时恢复
  */
static uint32_t Usart2_EnterCritical(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    return primask;
}

/**
  * @brief  退出临界区并恢复进入前的中断状态。
  * @param[in] primask  Usart2_EnterCritical 的返回值
  */
static void Usart2_ExitCritical(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/**
  * @brief  清零全部统计计数（调用方负责临界区）。
  */
static void Usart2_ClearStats(void)
{
    memset(&g_usart2_stats, 0, sizeof(g_usart2_stats));
    g_usart2_stats.buffered = CircleBuffer_GetUsed(&s_fifo) / USART2_REC_BYTES;
}

/**
  * @brief  把 4 个 TX 槽全部置空闲（调用方负责临界区）。
  */
static void Usart2_TxSlotsReset(void)
{
    uint8_t i;

    for (i = 0U; i < USART2_TX_SLOT_NUM; i++)
    {
        s_tx_state[i] = USART2_SLOT_FREE;
        s_tx_len[i]   = 0U;
        s_tx_hi[i]    = 0U;
    }
    s_tx_inflight = 0xFFU;
    s_tx_busy     = 0U;
}

/**
  * @brief  关掉 TX 流并等它真的停下来（有界等待）。
  * @param[in] loops  最多空转多少次
  * @retval 1 = 已停止；0 = 超时仍在使能状态
  * @note   必须在改 M0AR/NDTR 之前调用，否则硬件忽略新长度。
  *         等待必须有界：本函数的调用点可能在 PRIMASK 临界区里，也可能在
  *         DMA ISR 里，无界自旋会把调度器和看门狗一起冻死——表现就是
  *         日志停在半行、约 2 s 后被 IWDG 复位、然后反复重启。
  */
static uint8_t Usart2_DmaWaitStop(uint32_t loops)
{
    while (DMA_GetCmdStatus(USART2_DMA_STREAM) != DISABLE)
    {
        if (loops == 0U)
        {
            return 0U;
        }
        loops--;
    }
    return 1U;
}

/**
  * @brief  从队列里挑一帧启动 DMA（高优先级先出队）。
  * @note   调用方必须保证互斥：任务侧持 PRIMASK 临界区，或本身就在 DMA ISR 里。
  *         DMA 正在发时不抢；一个在飞的帧不会被新帧打断（协议要求帧完整）。
  *         只分两档：先扫高优先级（ACK），没有再扫低优先级（FEEDBACK）。
  */
static void Usart2_TxKick(void)
{
    uint8_t idx;
    uint8_t pick;
    uint8_t pass;
    uint8_t want_hi;

    if ((s_ready == 0U) || (s_tx_busy != 0U))
    {
        return;
    }

    pick = 0xFFU;

    /* 两遍扫描：pass0 只找高优先级（ACK），pass1 才找低优先级（FEEDBACK）。
     * 注意不能写成 "for (want_hi = 1; want_hi > 0; want_hi--)"——那样 want_hi
     * 减到 0 时条件已为假，低优先级一帧都发不出去，槽会被 QUEUED 占满，
     * 表现为 tx=0、tx_drop 每拍增长、上位机永远收不到反馈。 */
    for (pass = 0U; (pass < 2U) && (pick == 0xFFU); pass++)
    {
        want_hi = (pass == 0U) ? 1U : 0U;

        for (idx = 0U; idx < USART2_TX_SLOT_NUM; idx++)
        {
            if ((s_tx_state[idx] == USART2_SLOT_QUEUED) &&
                (s_tx_len[idx] > 0U) &&
                (s_tx_hi[idx] == want_hi))
            {
                pick = idx;
                break;
            }
        }
    }

    if (pick == 0xFFU)
    {
        return;
    }

    s_tx_state[pick] = USART2_SLOT_INFLIGHT;
    s_tx_inflight    = pick;
    s_tx_busy        = 1U;
    g_usart2_stats.tx_busy = 1U;

    /* 重新装填：先停流、等它真的停下，再改地址/长度，否则被硬件忽略 */
    DMA_Cmd(USART2_DMA_STREAM, DISABLE);

    if (Usart2_DmaWaitStop(USART2_DMA_WAIT_LOOPS) == 0U)
    {
        /* 停不下来（硬件异常）：把槽退回 QUEUED，下一拍再试。绝不死等。 */
        g_usart2_stats.tx_dma_stuck++;
        s_tx_state[pick] = USART2_SLOT_QUEUED;
        s_tx_inflight    = 0xFFU;
        s_tx_busy        = 0U;
        g_usart2_stats.tx_busy = 0U;
        return;
    }

    DMA1->HIFCR = USART2_DMA_FLAGS_ALL;

    /* M0AR 直接写：不走 DMA_MemoryTargetConfig，避免依赖该 API 在不同
     * SPL 版本里的参数含义（我们只用 memory0，不做双缓冲切换）。 */
    DMA1_Stream6->M0AR = (uint32_t)&s_tx_data[pick][0];
    DMA1_Stream6->NDTR = (uint16_t)s_tx_len[pick];

    DMA_Cmd(USART2_DMA_STREAM, ENABLE);
    g_usart2_stats.tx_frames++;
}

/* ==========================================================================
 * 初始化
 * ========================================================================== */

/**
  * @brief  初始化 USART2：PA2/PA3、8N1、RXNE 中断、TX DMA1 Stream6/Ch4。
  * @param[in] baud  波特率，0 表示用默认 115200
  * @note   必须在 Dwt_Init() 之后调用：中断里要读 DWT->CYCCNT 打时间戳。
  */
void Usart2_Init(uint32_t baud)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef usart;
    DMA_InitTypeDef   dma;
    NVIC_InitTypeDef  nvic;
    uint32_t          baudrate;

    baudrate = (baud == 0U) ? (uint32_t)USART2_BAUDRATE : baud;

    s_ready = 0U;

    /* 0. 先停中断、DMA 与串口，避免重新配置期间进中断 */
    NVIC_DisableIRQ(USART2_IRQn);
    NVIC_DisableIRQ(DMA1_Stream6_IRQn);
    USART2->CR1 &= (uint16_t)~USART_CR1_RXNEIE;
    USART2->CR3 &= (uint16_t)~USART_CR3_EIE;
    USART_DMACmd(USART2, USART_DMAReq_Tx, DISABLE);
    DMA_Cmd(USART2_DMA_STREAM, DISABLE);
    while (DMA_GetCmdStatus(USART2_DMA_STREAM) != DISABLE)
    {
        /* 等 DMA 真正停下，否则后面的 DMA_DeInit 可能被拒绝 */
    }
    USART_Cmd(USART2, DISABLE);

    /* 1. FIFO、TX 槽与统计归零（Init 阶段无并发，不需要临界区） */
    CircleBuffer_Init(&s_fifo, s_fifo_storage, USART2_FIFO_STORAGE);
    Usart2_TxSlotsReset();
    Usart2_ClearStats();

    /* 2. 时钟：GPIOA / USART2(APB1) / DMA1(AHB1) */
    RCC_AHB1PeriphClockCmd(USART2_GPIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(USART2_PERIPH_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(USART2_DMA_CLK, ENABLE);

    /* 3. PA2=TX、PA3=RX -> AF7（USART2）。RX 上拉：上位机未上电时不悬空。 */
    GPIO_PinAFConfig(USART2_GPIO_PORT, USART2_TX_PINSRC, USART2_GPIO_AF);
    GPIO_PinAFConfig(USART2_GPIO_PORT, USART2_RX_PINSRC, USART2_GPIO_AF);

    gpio.GPIO_Pin   = USART2_TX_PIN | USART2_RX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(USART2_GPIO_PORT, &gpio);

    /* 4. USART2：8N1、无流控、收发都开 */
    USART_StructInit(&usart);
    usart.USART_BaudRate            = baudrate;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_Init(USART2, &usart);

    /* 5. DMA1_Stream6 / Channel4：USART2_TX 的固定映射，普通（非循环）模式。
     *    每帧单独重装 NDTR，长度各不相同，用循环模式反而会增加重同步风险。 */
    DMA_DeInit(USART2_DMA_STREAM);
    DMA_StructInit(&dma);
    dma.DMA_Channel            = USART2_DMA_CHANNEL;
    dma.DMA_PeripheralBaseAddr = (uint32_t)&USART2->DR;
    dma.DMA_Memory0BaseAddr    = (uint32_t)&s_tx_data[0][0];
    dma.DMA_DIR                = DMA_DIR_MemoryToPeripheral;
    dma.DMA_BufferSize         = 1U;
    dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte;
    dma.DMA_Mode               = DMA_Mode_Normal;
    dma.DMA_Priority           = DMA_Priority_VeryHigh;
    dma.DMA_FIFOMode           = DMA_FIFOMode_Disable;
    dma.DMA_FIFOThreshold      = DMA_FIFOThreshold_1QuarterFull;
    dma.DMA_MemoryBurst        = DMA_MemoryBurst_Single;
    dma.DMA_PeripheralBurst    = DMA_PeripheralBurst_Single;
    DMA_Init(USART2_DMA_STREAM, &dma);

    /* 6. 清上电残留：读 SR 再读 DR（清 ORE/RXNE/TC），ICR 清错误，HIFCR 清 DMA 标志 */
    (void)USART2->SR;
    (void)USART2->DR;
    USART2_ICR_REG = (USART2_ICR_PECF | USART2_ICR_FECF | USART2_ICR_NCF |
                      USART2_ICR_ORECF | USART2_ICR_IDLECF | USART2_ICR_TCCF);
    DMA1->HIFCR = USART2_DMA_FLAGS_ALL;

    /* 7. NVIC：两个向量同级（6/0），互不嵌套 */
    nvic.NVIC_IRQChannel                   = USART2_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = USART2_IRQ_PREEMPT_PRIO;
    nvic.NVIC_IRQChannelSubPriority        = USART2_IRQ_SUB_PRIO;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    nvic.NVIC_IRQChannel                   = DMA1_Stream6_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = USART2_IRQ_PREEMPT_PRIO;
    nvic.NVIC_IRQChannelSubPriority        = USART2_IRQ_SUB_PRIO;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    /* 8. 使能顺序：先 DMA 事件与 TX 请求，再开串口，最后开接收中断。
     *    这样第一个字节到达时中断已经就绪，不会落进 RDR 触发 ORE。 */
    DMA_ITConfig(USART2_DMA_STREAM,
                 DMA_IT_TC | DMA_IT_TE | DMA_IT_DME | DMA_IT_FE,
                 ENABLE);
    USART_DMACmd(USART2, USART_DMAReq_Tx, ENABLE);
    USART_Cmd(USART2, ENABLE);

    USART2->CR1 |= (uint16_t)USART_CR1_RXNEIE;
    USART2->CR3 |= (uint16_t)USART_CR3_EIE;

    s_ready = 1U;
}

/**
  * @brief  查询串口是否已完成初始化。
  * @retval 1 = 已就绪；0 = 未初始化
  */
uint8_t Usart2_IsReady(void)
{
    return s_ready;
}

/* ==========================================================================
 * 发送
 * ========================================================================== */

/**
  * @brief  带优先级的非阻塞发送：拷进空槽后排给 DMA，立刻返回。
  * @param[in] buf   帧首地址
  * @param[in] len   帧长（1..USART2_TX_SLOT_BYTES）
  * @param[in] prio  USART2_TX_PRIO_HIGH / USART2_TX_PRIO_LOW
  * @retval 1 = 已入队；0 = 拒绝
  * @note   拷贝放在临界区外，槽在拷贝期间被标记 FILLING，别的调用者看不到它。
  */
uint8_t Usart2_SendAsyncEx(const uint8_t *buf, uint16_t len, uint8_t prio)
{
    uint32_t primask;
    uint8_t  idx;
    uint8_t  slot;

    if ((s_ready == 0U) || (buf == NULL) || (len == 0U) || (len > (uint16_t)USART2_TX_SLOT_BYTES))
    {
        return 0U;
    }

    /* 1) 选一个空槽并占住 */
    slot = 0xFFU;
    primask = Usart2_EnterCritical();
    for (idx = 0U; idx < USART2_TX_SLOT_NUM; idx++)
    {
        if (s_tx_state[idx] == USART2_SLOT_FREE)
        {
            s_tx_state[idx] = USART2_SLOT_FILLING;
            slot = idx;
            break;
        }
    }
    Usart2_ExitCritical(primask);

    if (slot == 0xFFU)
    {
        g_usart2_stats.tx_reject_full++;
        return 0U;
    }

    /* 2) 拷贝（此时该槽只有本调用者可见） */
    memcpy(&s_tx_data[slot][0], buf, (size_t)len);
    s_tx_len[slot] = len;

    /* 3) 打优先级标记、入队并尝试启动 DMA。优先级只在这一刻起作用：
     *    DMA 正在发的帧不会被打断（协议要求帧完整），只决定下一帧谁先出队，
     *    所以低速反馈不会把 ACK 挡在后面等一整个 82 B 帧的时间。 */
    s_tx_hi[slot] = (prio == USART2_TX_PRIO_HIGH) ? 1U : 0U;

    primask = Usart2_EnterCritical();
    s_tx_state[slot] = USART2_SLOT_QUEUED;
    Usart2_TxKick();
    Usart2_ExitCritical(primask);

    return 1U;
}

/**
  * @brief  非阻塞发送（默认低优先级，用于反馈）。
  * @param[in] buf  帧首地址
  * @param[in] len  帧长
  * @retval 1 = 已入队；0 = 拒绝
  */
uint8_t Usart2_SendAsync(const uint8_t *buf, uint16_t len)
{
    return Usart2_SendAsyncEx(buf, len, USART2_TX_PRIO_LOW);
}

/* ==========================================================================
 * 接收
 * ========================================================================== */

/**
  * @brief  从 FIFO 取一个字节及其到达时刻。
  * @param[out] b           输出：字节；可为 NULL
  * @param[out] arrive_cyc  输出：到达瞬间的 DWT->CYCCNT；可为 NULL
  * @retval 1 = 取到；0 = FIFO 空或未就绪
  */
uint16_t Usart2_ReadByte(uint8_t *b, uint32_t *arrive_cyc)
{
    uint32_t primask;
    uint8_t  rec[USART2_REC_BYTES];
    uint32_t got;

    if (s_ready == 0U)
    {
        return 0U;
    }

    primask = Usart2_EnterCritical();
    got = CircleBuffer_GetUsed(&s_fifo);
    if (got >= (uint32_t)USART2_REC_BYTES)
    {
        got = CircleBuffer_Read(&s_fifo, rec, (uint32_t)USART2_REC_BYTES);
        g_usart2_stats.buffered = CircleBuffer_GetUsed(&s_fifo) / USART2_REC_BYTES;
    }
    else
    {
        got = 0U;
    }
    Usart2_ExitCritical(primask);

    if (got != (uint32_t)USART2_REC_BYTES)
    {
        return 0U;
    }

    if (b != NULL)
    {
        *b = rec[0];
    }
    if (arrive_cyc != NULL)
    {
        /* 逐字节拼，不做指针强转：记录不保证 4 字节对齐 */
        *arrive_cyc = ((uint32_t)rec[1]) |
                      ((uint32_t)rec[2] << 8) |
                      ((uint32_t)rec[3] << 16) |
                      ((uint32_t)rec[4] << 24);
    }

    return 1U;
}

/* ==========================================================================
 * 统计
 * ========================================================================== */

/**
  * @brief  读统计副本。
  * @param[out] stats  输出；NULL 时为空操作
  */
void Usart2_GetStats(Usart2_Stats_t *stats)
{
    uint32_t primask;

    if (stats == NULL)
    {
        return;
    }

    primask = Usart2_EnterCritical();
    *stats = g_usart2_stats;
    stats->buffered = CircleBuffer_GetUsed(&s_fifo) / USART2_REC_BYTES;
    Usart2_ExitCritical(primask);
}

/**
  * @brief  清统计（不清 FIFO）。
  */
void Usart2_ResetStats(void)
{
    uint32_t primask;

    primask = Usart2_EnterCritical();
    Usart2_ClearStats();
    Usart2_ExitCritical(primask);
}

/* ==========================================================================
 * 中断
 * ========================================================================== */

/**
  * @brief  USART2 中断服务：取字节、打时间戳、入 FIFO、清错误。
  * @retval 1 = 本次取到新字节；0 = 无新字节
  * @note   中断里只搬字节，不解析帧、不组包、不 printf（硬约束 4）。
  */
uint32_t Usart2_IrqHandler(void)
{
    uint8_t  byte;
    uint32_t cyc;
    uint8_t  rec[USART2_REC_BYTES];
    uint16_t sr;

    sr = USART2->SR;

    /* 错误优先：F4 上读 SR 再读 DR 会同时清 ORE 与 RXNE，
     * 脏字节直接丢弃，不进 FIFO（协议对错帧的处理在 app_Link.c）。 */
    if ((sr & USART2_SR_ERR_MASK) != 0U)
    {
        if ((sr & USART_FLAG_ORE) != 0U)
        {
            g_usart2_stats.err_ore++;
        }
        if ((sr & USART_FLAG_FE) != 0U)
        {
            g_usart2_stats.err_fe++;
        }
        if ((sr & USART_FLAG_NE) != 0U)
        {
            g_usart2_stats.err_ne++;
        }
        if ((sr & USART_FLAG_PE) != 0U)
        {
            g_usart2_stats.err_pe++;
        }

        USART2_ICR_REG = (USART2_ICR_PECF | USART2_ICR_FECF | USART2_ICR_NCF |
                          USART2_ICR_ORECF);
        (void)USART2->DR;              /* 清 RXNE/ORE，丢弃该字节 */
        return 0U;
    }

    if ((sr & USART_FLAG_RXNE) == 0U)
    {
        return 0U;
    }

    byte = (uint8_t)USART2->DR;

    /* 到达时刻：越早读越准。取完 DR 立刻取 CYCCNT，
     * 与字节一起进 FIFO，任务侧据此算 500 ms，不受任务调度延迟影响。 */
    cyc = DWT->CYCCNT;

    if (CircleBuffer_GetFree(&s_fifo) < (uint32_t)USART2_REC_BYTES)
    {
        g_usart2_stats.rx_drop_full++;
        return 0U;
    }

    rec[0] = byte;
    rec[1] = (uint8_t)(cyc & 0xFFU);
    rec[2] = (uint8_t)((cyc >> 8) & 0xFFU);
    rec[3] = (uint8_t)((cyc >> 16) & 0xFFU);
    rec[4] = (uint8_t)((cyc >> 24) & 0xFFU);

    (void)CircleBuffer_Write(&s_fifo, rec, (uint32_t)USART2_REC_BYTES);

    g_usart2_stats.rx_bytes++;

    return 1U;
}

/**
  * @brief  DMA1 Stream6（TX）中断：释放已完成的槽并启动下一帧。
  * @note   只释放槽、启动下一帧、计数；不做任何协议相关的事。
  */
void Usart2_TxDmaIrqHandler(void)
{
    uint32_t flags;

    /* 一次读全、一次清全。
     * 以前 TC 分支只清 TCIF6，若同时挂着 TE/DME/FE 标志，清完立刻又进中断（电平型），
     * 错误分支会把刚被 TxKick() 重新使能的流马上关掉 —— 表现就是"每帧只发出 1 字节"。 */
    flags = DMA1->HISR & USART2_DMA_FLAGS_ALL;

    DMA1->HIFCR = USART2_DMA_FLAGS_ALL;

    if ((flags & USART2_DMA_TCIF6) != 0U)
    {
        if (s_tx_inflight < USART2_TX_SLOT_NUM)
        {
            s_tx_state[s_tx_inflight] = USART2_SLOT_FREE;
            s_tx_len[s_tx_inflight]   = 0U;
            s_tx_hi[s_tx_inflight]    = 0U;
        }
        s_tx_inflight = 0xFFU;
        s_tx_busy     = 0U;
        g_usart2_stats.tx_busy = 0U;

        Usart2_TxKick();
        return;
    }

    /* FEIF 在直连（FIFO）关闭时没有实际意义，不能当成传输失败 */
    if ((flags & (USART2_DMA_TEIF6 | USART2_DMA_DMEIF6)) != 0U)
    {
        g_usart2_stats.tx_dma_te++;

        /* 出错即复位这一帧：停流、释放槽，让后续帧重新开始（有界等待） */
        DMA_Cmd(USART2_DMA_STREAM, DISABLE);
        if (Usart2_DmaWaitStop(USART2_DMA_WAIT_LOOPS) == 0U)
        {
            g_usart2_stats.tx_dma_stuck++;
        }

        if (s_tx_inflight < USART2_TX_SLOT_NUM)
        {
            s_tx_state[s_tx_inflight] = USART2_SLOT_FREE;
            s_tx_len[s_tx_inflight]   = 0U;
            s_tx_hi[s_tx_inflight]    = 0U;
        }
        s_tx_inflight = 0xFFU;
        s_tx_busy     = 0U;
        g_usart2_stats.tx_busy = 0U;

        Usart2_TxKick();
    }
}

/************************ (C) COPYRIGHT *****END OF FILE****/

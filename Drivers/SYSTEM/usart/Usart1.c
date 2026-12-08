/**
  ******************************************************************************
  * @file    Usart1.c
  * @brief   USART1 驱动（阻塞发送 + 轮询接收）
  * @author  DSH
  * @date    2026-12-08
  *
  * 引脚（探索者 V3，需 P10 跳线帽接通 CH340C）：
  *   PA9  = USART1_TX  -> CH340C RXD
  *   PA10 = USART1_RX  <- CH340C TXD
  *   串口参数：115200 - 8 - N - 1
  *   T012/V1：端口/脚号/复用编号与串口配置全部在本文件内，
  *   不再经过引脚描述层（Gpio/BoardPins）与串口操作表分派。
  *
  * 说明：
  *   - 发送为阻塞式（等 TXE 后写 DR），单字节约 87 us@115200，够用且最稳
  *   - 接收为非阻塞轮询，读不到直接返回 0，不占用 CPU
  *   - 未开接收中断；若以后要用中断/DMA 收，在本文件里加并从
  *     User/stm32f4xx_it.c 的 USART1_IRQHandler 转进来（不要在别处重复定义）
  ******************************************************************************
  */

#include "Usart1.h"

#include <stddef.h>

#if (USART1_RTOS_LOG_LOCK != 0)
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#endif

/* ==========================================================================
 * 引脚与参数（唯一出现端口/脚号的地方）
 * ========================================================================== */
#define USART1_GPIO_PORT    GPIOA
#define USART1_GPIO_CLK     RCC_AHB1Periph_GPIOA
#define USART1_TX_PIN       GPIO_Pin_9
#define USART1_TX_PINSRC    GPIO_PinSource9
#define USART1_RX_PIN       GPIO_Pin_10
#define USART1_RX_PINSRC    GPIO_PinSource10
#define USART1_GPIO_AF      GPIO_AF_USART1
#define USART1_PERIPH_CLK   RCC_APB2Periph_USART1

/* 文件内私有状态：回显开关与“上次回显的是不是 '\r'” */
static volatile uint8_t s_usart1_echo       = (uint8_t)USART1_SCANF_ECHO;  /* 回显开关：1 = 收到字符回显（上电默认取 USART1_SCANF_ECHO） */
static uint8_t          s_usart1_echo_last_cr = 0U;  /* 上一次是否已发过 '\r'，用于把 CRLF 只回显一次 */

/* ==========================================================================
 * printf / scanf 重定向
 *   本工程当前 **已开 MicroLIB**（Demo.uvprojx: <useUlib>1</useUlib>）：
 *     标准库整套 I/O 换成了 MicroLIB 的精简实现，不走半主机，
 *     只需要 fputc（printf）和 fgetc（scanf）两个钩子。
 *   若以后关掉 MicroLIB，下面的 #if 分支会自动补上禁用半主机的声明。
 *
 *   注意：MicroLIB 不会把 '\n' 自动转成 "\r\n"，printf 里要自己写 "\r\n"。
 * ========================================================================== */
#if !defined(__MICROLIB)
#pragma import(__use_no_semihosting)

struct __FILE
{
    int handle;
};

FILE __stdout;

/**
  * @brief  半主机退出桩：断开半主机并原地等待，避免未实现时挂起。
  *  
  * @param  x  退出码，未使用
  *   
  * @retval 无（不返回）
  */
void _sys_exit(int x)
{
    (void)x;
}

/**
  * @brief  半主机字符输出桩：把字符转到调试串口。
  *  
  * @param  ch  要输出的字符
  *   
  * @retval 无
  */
void _ttywrch(int ch)
{
    (void)ch;
}
#endif

/* ==========================================================================
 * 日志互斥（USART1_RTOS_LOG_LOCK）
 *   printf 每输出一个字符就调用一次 fputc，而 fputc 内部是逐字节写 DR 的。
 *   IMU(10 Hz) / MOTOR(10 Hz) / NET(2 s) / TLM(1 s) 四个任务同时打印时，
 *   字节级交错会把行切成 [N【IMU】在线=1 … 这样的碎片。
 *   做法：行首取互斥量，fputc 遇到 '\n' 才释放 —— 一整行作为一个原子单位发出。
 *   取锁最多等 500 ms，超时则放弃加锁直接发（宁可偶尔交错，也不把任务卡死）。
 * ========================================================================== */
#if (USART1_RTOS_LOG_LOCK != 0)
static SemaphoreHandle_t s_log_lock      = NULL;  /* 日志行互斥量：NULL = 尚未创建 */
static TaskHandle_t      s_log_owner     = NULL;  /* 当前持锁任务句柄：用于识别同任务重入 */
static volatile uint32_t s_log_timeouts  = 0U;    /* 取锁超时次数：持续增长说明有 printf 缺 '\n' */

/**
  * @brief  创建日志互斥量（调度器启动前后都可调用，重复调用无副作用）。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Usart1_LockInit(void)
{
    if (s_log_lock == NULL)
    {
        s_log_lock = xSemaphoreCreateMutex();
    }
}

/**
 * @brief  读取发送锁超时累计次数
 *
 * @retval 累计超时次数
 */
uint32_t Usart1_GetLockTimeouts(void)
{
    return s_log_timeouts;
}

/**
 * @brief  尝试获取 USART1 发送锁（最多等 500 ms）
 *
 * 同任务重入时直接返回 0：既不死等自己持有的锁，也避免内层提前释放后
 * 外层再释放一次（LockGive 收到 0 就什么都不做）。
 *
 * @retval 1 = 取得锁，由本次调用负责释放
 * @retval 0 = 未取得（超时或同任务重入），调用方不必释放
 */
static uint8_t Usart1_LockTake(void)
{
    TaskHandle_t self = xTaskGetCurrentTaskHandle();

    if (s_log_lock == NULL)
    {
        return 1U;      /* 互斥量尚未创建：不加锁直发，Give 同样不动作 */
    }

    if ((s_log_owner == self) && (self != NULL))
    {
        return 0U;      /* 同任务重入 */
    }

    if (xSemaphoreTake(s_log_lock, pdMS_TO_TICKS(500)) != pdTRUE)
    {
        s_log_timeouts++;   /* 超时计数：持续增长说明有 printf 少了行尾 '\n' */
        return 0U;
    }

    s_log_owner = self;
    return 1U;
}

/**
 * @brief  释放本次获取的发送锁
 *
 * @param[in]     took  Usart1_LockTake 的返回值
 *
 * @retval 无
 */
static void Usart1_LockGive(uint8_t took)
{
    if (took == 0U)
    {
        return;
    }

    s_log_owner = NULL;
    (void)xSemaphoreGive(s_log_lock);
}

/**
 * @brief  查询锁是否由当前上下文持有
 *
 * @retval 1 = 由本任务/中断持有，0 = 否
 */
static uint8_t Usart1_LockHeld(void)
{
    if ((s_log_lock == NULL) || (s_log_owner == NULL))
    {
        return 0U;
    }

    if (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING)
    {
        return 0U;
    }

    return (s_log_owner == xTaskGetCurrentTaskHandle()) ? 1U : 0U;
}

/**
 * @brief  强制释放发送锁（异常兜底）
 *
 * @retval 无
 * @note   仅用于确认无并发发送的场景。
 */
static void Usart1_LockRelease(void)
{
    if (Usart1_LockHeld() != 0U)
    {
        s_log_owner = NULL;
        (void)xSemaphoreGive(s_log_lock);
    }
}

#else  /* USART1_RTOS_LOG_LOCK == 0：全部退化为空操作 */
void Usart1_LockInit(void)
{
}

/**
 * @brief  读取发送锁超时累计次数
 *
 * @retval 累计超时次数
 */

uint32_t Usart1_GetLockTimeouts(void)
{
    return 0U;
}

static uint8_t Usart1_LockTake(void)
{
    return 0U;
}

static void Usart1_LockGive(uint8_t took)
{
    (void)took;
}

static uint8_t Usart1_LockHeld(void)
{
    return 0U;
}

static void Usart1_LockRelease(void)
{
}
#endif /* USART1_RTOS_LOG_LOCK */

/* ==========================================================================
 * 私有工具
 * ========================================================================== */

/* 回显一个字符：可打印字符原样发；'\r' / '\n' 统一补成 CRLF；
 * 终端若发 CRLF，第一个 '\r' 已经换行，紧跟的 '\n' 就不再重复换行。 */
/**
  * @brief  按当前回显开关决定是否把收到的字符回发。
  *  
  * @param  ch  收到的字符
  *   
  * @retval 无
  */
static void Usart1_EchoChar(uint8_t ch)
{
    if (ch == '\r')
    {
        Usart1_SendByte('\r');
        Usart1_SendByte('\n');
        s_usart1_echo_last_cr = 1U;
    }
    else if (ch == '\n')
    {
        if (s_usart1_echo_last_cr == 0U)
        {
            Usart1_SendByte('\r');
            Usart1_SendByte('\n');
        }
        s_usart1_echo_last_cr = 0U;
    }
    else
    {
        if ((ch >= 0x20U) || (ch == 0x08U))
        {
            Usart1_SendByte(ch);
        }
        s_usart1_echo_last_cr = 0U;
    }
}

/* 等发送寄存器空（TXE=1）再写 DR */
/**
  * @brief  等待发送寄存器空后写入一个字节。
  *  
  * @param  byte  待发送字节
  *   
  * @retval 无
  */
static void Usart1_HwSendByte(uint8_t byte)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART1, (uint16_t)byte);
}

/* 非阻塞取一个字节：1 = 取到，0 = 暂时没有数据 */
/**
  * @brief  查询方式读一个字节，没有数据立即返回。
  *  
  * @param  byte  输出参数，回填读到的字节
  *   
  * @retval 1 = 读到数据；0 = 暂无数据或参数为空
  */
static uint8_t Usart1_HwReceiveByte(uint8_t *byte)
{
    if (byte == NULL)
    {
        return 0U;
    }

    if (USART_GetFlagStatus(USART1, USART_FLAG_RXNE) == RESET)
    {
        return 0U;
    }

    *byte = (uint8_t)(USART_ReceiveData(USART1) & 0xFF);
    return 1U;
}

/* ==========================================================================
 * 公开接口
 * ========================================================================== */

/**
  * @brief  配置调试串口（PA9/PA10）为指定波特率的 8N1 收发模式。
  *  
  * @param  baudrate  波特率，传 0 使用默认值
  *   
  * @retval 无
  */
void Usart1_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef  gpio;  /* PA9/PA10 复用配置结构（AF7 = USART1，推挽、上拉） */
    USART_InitTypeDef usart;  /* 串口参数结构：115200 / 8N1 / 无流控 / 收发均开 */

    if (baudrate == 0U)
    {
        baudrate = USART1_BAUDRATE;     /* 参数非法：回到本模块默认波特率 */
    }

    /* 1. 时钟：GPIO + USART1 */
    RCC_AHB1PeriphClockCmd(USART1_GPIO_CLK, ENABLE);
    RCC_APB2PeriphClockCmd(USART1_PERIPH_CLK, ENABLE);

    /* 2. PA9 / PA10 复用为 USART1（AF7），推挽、上拉、50 MHz */
    gpio.GPIO_Pin   = USART1_TX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(USART1_GPIO_PORT, &gpio);
    GPIO_PinAFConfig(USART1_GPIO_PORT, USART1_TX_PINSRC, USART1_GPIO_AF);

    gpio.GPIO_Pin = USART1_RX_PIN;
    GPIO_Init(USART1_GPIO_PORT, &gpio);
    GPIO_PinAFConfig(USART1_GPIO_PORT, USART1_RX_PINSRC, USART1_GPIO_AF);

    /* 3. USART1 参数：8 数据位、1 停止位、无校验、无流控、收发都开 */
    usart.USART_BaudRate            = baudrate;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;

    USART_Init(USART1, &usart);
    USART_Cmd(USART1, ENABLE);
}

/**
  * @brief  设置接收回显开关。
  *  
  * @param  enable  1 = 打开回显，0 = 关闭
  *   
  * @retval 无
  */
void Usart1_SetEcho(uint8_t enable)
{
    s_usart1_echo = (enable != 0U) ? 1U : 0U;
}

/**
  * @brief  查询接收回显开关。
  *  
  * @param  无
  *   
  * @retval 1 = 打开；0 = 关闭
  */
uint8_t Usart1_GetEcho(void)
{
    return s_usart1_echo;
}

/* printf 每输出一个字符都会调用这里 */
/**
  * @brief  printf 重定向：把字符经调试串口发出。
  *  
  * @param  ch  待输出字符
  * @param  f  stdio 传入的流，未使用
  *   
  * @retval 成功时返回该字符
  */
int fputc(int ch, FILE *f)
{
    (void)f;

    /* 行首才取锁：同一行的后续字符因为 s_log_owner 已经是本任务，
       Usart1_LockHeld() 返回 1，不再重复 Take。
       行尾按"锁在我手里"释放 —— 不依赖本次是否真的取到锁，
       因此不会出现"行首 took=1、行末 took=0 导致锁永不释放"的情况。 */
    if (Usart1_LockHeld() == 0U)
    {
        (void)Usart1_LockTake();
    }

    Usart1_SendByte((uint8_t)ch);

    /* 行末才释放：一次 printf 期间别的任务插不进来。
       本工程所有日志都以 CRLF 结尾，'\n' 一定会到。 */
    if (ch == '\n')
    {
        Usart1_LockRelease();
    }

    return ch;
}

/* scanf 每读一个字符都会调用这里（阻塞，直到收到为止）
   回显由 echo 字段控制（USART1_SCANF_ECHO 是上电默认值，可用 Usart1_SetEcho 改）：
   终端本身不做本地回显时（裸串口、某些终端）必须开，否则看不到自己输入了什么。 */
/**
  * @brief  scanf 重定向：从调试串口阻塞读一个字符。
  *  
  * @param  f  stdio 传入的流，未使用
  *   
  * @retval 读到的字符
  */
int fgetc(FILE *f)
{
    uint8_t ch;  /* 本次读到的字符（回显后原样返回给 scanf） */

    (void)f;

    ch = Usart1_ReceiveByteWait();

    if (s_usart1_echo != 0U)
    {
        Usart1_EchoChar(ch);
    }

    return (int)ch;
}

/**
  * @brief  发送一个字节。
  *  
  * @param  byte  待发送字节
  *   
  * @retval 无
  */
void Usart1_SendByte(uint8_t byte)
{
    Usart1_HwSendByte(byte);
}

/**
  * @brief  发送一段数据。
  *  
  * @param  buf  数据首址
  * @param  len  字节数
  *   
  * @retval 无
  */
void Usart1_SendBuf(const uint8_t *buf, uint16_t len)
{
    uint16_t i;     /* 发送缓冲下标 */
    uint8_t  took;  /* 本次是否真的加了锁：整串发完再释放 */

    if ((buf == NULL) || (len == 0U))
    {
        return;
    }

    took = Usart1_LockTake();
    for (i = 0; i < len; i++)
    {
        Usart1_HwSendByte(buf[i]);
    }
    Usart1_LockGive(took);
}

/**
  * @brief  发送以 0 结尾的字符串。
  *  
  * @param  str  字符串首址
  *   
  * @retval 无
  */
void Usart1_SendString(const char *str)
{
    uint8_t took;  /* 本次是否真的加了锁：整串发完再释放 */

    if (str == NULL)
    {
        return;
    }

    took = Usart1_LockTake();
    while (*str != '\0')
    {
        Usart1_HwSendByte((uint8_t)*str);
        str++;
    }
    Usart1_LockGive(took);
}

/* 等待最后一个字节真正移位完成（TC=1）。
   复位/掉电/切换下载前调用，避免最后一个字符被截断。 */
/**
  * @brief  等待发送缓冲彻底发完。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Usart1_Flush(void)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET)
    {
    }
}

/* 接收（非阻塞）：返回 1 = 读到一个字节，0 = 暂时没有数据。
   连续高速收发时若上层处理过慢会触发 ORE 溢出，本函数会读走数据，ORE 随之清除。 */
/**
  * @brief  非阻塞读取一个字节。
  *  
  * @param  byte  输出参数，回填读到的字节
  *   
  * @retval 1 = 读到数据；0 = 暂无数据或参数为空
  */
uint8_t Usart1_ReceiveByte(uint8_t *byte)
{
    return Usart1_HwReceiveByte(byte);
}

/* 接收（阻塞）：死等 RXNE，直到收到一个字节 —— scanf / 命令解析用。
   没有数据时会一直停在这里，因此不要在中断里调用。 */
/**
  * @brief  阻塞等待并读取一个字节。
  *  
  * @param  无
  *   
  * @retval 读到的字节
  */
uint8_t Usart1_ReceiveByteWait(void)
{
    uint8_t byte = 0U;  /* 收到的字节：死等 RXNE 后返回 */

    while (Usart1_HwReceiveByte(&byte) == 0U)
    {
    }

    return byte;
}

/* 丢弃残留字符（scanf 解析失败后清场）
   清空 RX 里已到的字节，再空转约 5 ms 等"在途"字节落完；
   最后读一次 DR 顺带清 ORE/NE/FE 标志。人手动输入场景够用。 */
/**
  * @brief  丢弃接收缓冲中尚未读取的字节。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Usart1_Drain(void)
{
    uint8_t  ch;  /* 临时接收字节，值不使用，只用于判断是否还有数据在来 */
    uint32_t idle = 0U;  /* 连续没收到字节的计数，达到 200000 认为线路已空闲 */

    while (idle < 200000U)
    {
        if (Usart1_ReceiveByte(&ch) != 0U)
        {
            idle = 0U;              /* 还在来数据，重新计时 */
        }
        else
        {
            idle++;
        }
    }

    (void)USART_ReceiveData(USART1);        /* 读一次 DR，清 ORE/噪声标志 */
}

/* 阻塞读一整行（自带回显、退格、CR/LF 结束）
   buf/size：目标缓冲与容量（会预留一个字节给 '\0'）
   返回：实际写入的字符数（不含 '\0'） */
/**
  * @brief  读取一行到缓冲区，遇到回车或缓冲不足即结束。
  *  
  * @param  buf  接收缓冲区
  * @param  size  缓冲区容量
  *   
  * @retval 实际读入的字节数
  */
uint16_t Usart1_ReadLine(char *buf, uint16_t size)
{
    uint16_t len = 0U;  /* 已写入缓冲的字符数（不含结尾 '\0'） */
    uint8_t  ch;  /* 当前读到的一个字符 */
    uint8_t  pending_lf = 0U;  /* 收到过 '\r' 的标记：若随后跟着 '\n' 要吞掉，避免下一行读成空行 */

    if ((buf == NULL) || (size == 0U))
    {
        return 0U;
    }

    size--;                         /* 预留 '\0' */

    for (;;)
    {
        ch = Usart1_ReceiveByteWait();

        if ((ch == '\r') || (ch == '\n'))
        {
            if (s_usart1_echo != 0U)
            {
                Usart1_SendByte('\r');
                Usart1_SendByte('\n');
            }
            pending_lf = (ch == '\r') ? 1U : 0U;
            break;
        }
        else if ((ch == 0x08U) || (ch == 0x7FU))
        {
            if (len > 0U)
            {
                len--;
                if (s_usart1_echo != 0U)
                {
                    Usart1_SendString("\b \b");
                }
            }
        }
        else if (ch >= 0x20U)
        {
            if (len < size)
            {
                buf[len] = (char)ch;
                len++;
                if (s_usart1_echo != 0U)
                {
                    Usart1_SendByte(ch);
                }
            }
            else if (s_usart1_echo != 0U)
            {
                Usart1_SendByte(0x07U);     /* 满了响铃 */
            }
        }
        /* 其余控制字符丢弃 */
    }

    buf[len] = '\0';

    /* 终端发 CRLF 时，'\n' 还留在 RX 里，吃掉它，避免下一行读成空行。
       短暂等一下（约 1 ms）：等到了就丢，等不到也不阻塞。 */
    if (pending_lf != 0U)
    {
        uint32_t wait = 0U;  /* 等待尾随 '\n' 的空转计数，约 1 ms 上限 */

        while ((USART_GetFlagStatus(USART1, USART_FLAG_RXNE) == RESET) && (wait < 40000U))
        {
            wait++;
        }
        if (USART_GetFlagStatus(USART1, USART_FLAG_RXNE) != RESET)
        {
            uint8_t next = (uint8_t)(USART_ReceiveData(USART1) & 0xFF);  /* 尾随字节：读到就丢弃（不是换行也不报错） */

            /* 不是换行也不报错：人手动输入间隔远大于 1 ms，丢一个字符可接受 */
            (void)next;
        }
    }

    return len;
}

/************************ (C) COPYRIGHT *****END OF FILE****/

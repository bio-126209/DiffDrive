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
/** 回显开关：1 = 收到字符回显（上电默认取 USART1_SCANF_ECHO） */
static volatile uint8_t s_usart1_echo       = (uint8_t)USART1_SCANF_ECHO;
/** 上一次是否已发过 '\r'，用于把 CRLF 只回显一次 */
static uint8_t          s_usart1_echo_last_cr = 0U;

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

/** 半主机模式下的 stdout 句柄，本工程不写文件流，仅为链接通过而保留 */
FILE __stdout;

/**
 * @brief  半主机退出桩：吞掉退出码，不进入半主机等待。
 *
 * @param[in]  x  退出码，未使用
 * @note   仅在未启用 MicroLIB 时编译；空实现，避免调用 exit() 时挂死在 BKPT 上。
 */
void _sys_exit(int x)
{
    (void)x;
}

/**
 * @brief  半主机字符输出桩：吞掉字符，不输出。
 *
 * @param[in]  ch  待输出字符，未使用
 * @note   仅在未启用 MicroLIB 时编译；真正输出由 fputc 重定向到 USART1 完成。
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
/** 日志行互斥量句柄：NULL = 尚未创建（FreeRTOS 未启用时恒为 NULL） */
static SemaphoreHandle_t s_log_lock      = NULL;
/** 当前持锁任务句柄：用于识别同一任务重入 */
static TaskHandle_t      s_log_owner     = NULL;
/** 取锁超时累计次数：持续增长说明有 printf 缺 '\n' */
static volatile uint32_t s_log_timeouts  = 0U;

/**
 * @brief  创建日志行互斥量，供 printf 整行互斥使用。
 *
 * @note   调度器启动前后都可调用，重复调用无副作用；创建失败时 s_log_lock 保持 NULL，
 *         后续取锁退化为不加锁直发。USART1_RTOS_LOG_LOCK = 0 时本函数为空实现。
 */
void Usart1_LockInit(void)
{
    if (s_log_lock == NULL)
    {
        s_log_lock = xSemaphoreCreateMutex();
    }
}

/**
 * @brief  读取取锁等待超时的累计次数。
 *
 * @return 累计超时次数，单位次；USART1_RTOS_LOG_LOCK = 0 时恒为 0
 * @note   长时间持续增长说明有 printf 缺少 '\n'，锁没机会释放。
 */
uint32_t Usart1_GetLockTimeouts(void)
{
    return s_log_timeouts;
}

/**
 * @brief  尝试获取日志行互斥量，最多等 500 ms。
 *
 * @return 1 = 取得锁，由本次调用负责释放；0 = 未取得（超时、同一任务重入或未启用日志锁）
 * @note   同一任务重入直接返回 0，避免自己等自己；互斥量未创建时返回 1 表示无需加锁，
 *         因此 Usart1_LockInit 要在第一次 printf 之前调用完成。只可在任务上下文调用。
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
 * @brief  释放本次取得的日志行互斥量。
 *
 * @param[in]  took  Usart1_LockTake 的返回值，0 表示本次没取到锁，直接返回
 * @note   必须先清持锁任务再释放，否则别的任务可能抢到锁却看到旧的持有者。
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
 * @brief  查询日志锁是否由当前任务持有。
 *
 * @return 1 = 由当前任务持有；0 = 未持有、日志锁未启用或调度器未运行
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
 * @brief  强制释放日志锁（异常兜底）。
 *
 * @note   只在确认无并发发送时使用（如错误处理路径）；非持锁上下文调用不做任何事。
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
/**
 * @brief  创建日志行互斥量，供 printf 整行互斥使用。
 *
 * @note   调度器启动前后都可调用，重复调用无副作用；创建失败时 s_log_lock 保持 NULL，
 *         后续取锁退化为不加锁直发。USART1_RTOS_LOG_LOCK = 0 时本函数为空实现。
 */
void Usart1_LockInit(void)
{
}

/**
 * @brief  读取取锁等待超时的累计次数。
 *
 * @return 累计超时次数，单位次；USART1_RTOS_LOG_LOCK = 0 时恒为 0
 * @note   长时间持续增长说明有 printf 缺少 '\n'，锁没机会释放。
 */
uint32_t Usart1_GetLockTimeouts(void)
{
    return 0U;
}

/**
 * @brief  尝试获取日志行互斥量，最多等 500 ms。
 *
 * @return 1 = 取得锁，由本次调用负责释放；0 = 未取得（超时、同一任务重入或未启用日志锁）
 * @note   同一任务重入直接返回 0，避免自己等自己；互斥量未创建时返回 1 表示无需加锁，
 *         因此 Usart1_LockInit 要在第一次 printf 之前调用完成。只可在任务上下文调用。
 */
static uint8_t Usart1_LockTake(void)
{
    return 0U;
}

/**
 * @brief  释放本次取得的日志行互斥量。
 *
 * @param[in]  took  Usart1_LockTake 的返回值，0 表示本次没取到锁，直接返回
 * @note   必须先清持锁任务再释放，否则别的任务可能抢到锁却看到旧的持有者。
 */
static void Usart1_LockGive(uint8_t took)
{
    (void)took;
}

/**
 * @brief  查询日志锁是否由当前任务持有。
 *
 * @return 1 = 由当前任务持有；0 = 未持有、日志锁未启用或调度器未运行
 */
static uint8_t Usart1_LockHeld(void)
{
    return 0U;
}

/**
 * @brief  强制释放日志锁（异常兜底）。
 *
 * @note   只在确认无并发发送时使用（如错误处理路径）；非持锁上下文调用不做任何事。
 */
static void Usart1_LockRelease(void)
{
}
#endif /* USART1_RTOS_LOG_LOCK */

/* ==========================================================================
 * 私有工具
 * ========================================================================== */

/**
 * @brief  按回显开关把收到的字符回发到终端。
 *
 * @param[in]  ch  收到的字符；'\r' 与 '\n' 统一补成 CRLF，其余 < 0x20 的控制字符丢弃
 * @note   开关判断由调用方（fgetc）完成；终端若发 CRLF，紧跟的 '\n' 不再重复换行。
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

/**
 * @brief  忙等 TXE 后把一个字节写入数据寄存器。
 *
 * @param[in]  byte  待发送字节
 * @note   阻塞式，单字节约 87 us@115200；可在中断里用，但会占用中断时间。
 */
static void Usart1_HwSendByte(uint8_t byte)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART1, (uint16_t)byte);
}

/**
 * @brief  查询方式读一个字节，无数据立即返回。
 *
 * @param[out]  byte  读到时回填字节；为 NULL 时只返回 0
 * @return 1 = 读到数据；0 = 暂无数据或 byte 为 NULL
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
 * @brief  配置 PA9/PA10 为 USART1 的 8N1 收发模式。
 *
 * @param[in]  baudrate  波特率，单位 bit/s；传 0 时回落到 USART1_BAUDRATE
 * @note   会打开 GPIOA 与 USART1 时钟；PA9/PA10 需 P10 跳线帽接通 CH340C。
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
 * @brief  设置是否回显收到的字符。
 *
 * @param[in]  enable  1 = 收到字符回显（'\r' 自动补 '\n'）；0 = 关闭
 * @note   串口助手开了本地回显时置 0，否则会重影；可运行中随时切换。
 */
void Usart1_SetEcho(uint8_t enable)
{
    s_usart1_echo = (enable != 0U) ? 1U : 0U;
}

/**
 * @brief  查询当前回显开关。
 *
 * @return 1 = 回显打开；0 = 关闭
 */
uint8_t Usart1_GetEcho(void)
{
    return s_usart1_echo;
}

/**
 * @brief  printf 重定向：把字符经调试串口发出。
 *
 * @param[in]  ch  待输出字符
 * @param[in]  f   stdio 传入的流，未使用
 * @return 回写 ch，表示成功
 * @note   行首取日志锁、遇 '\n' 释放，一整行作为原子单位发出；行内不重复取锁。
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
 * @param[in]  f  stdio 传入的流，未使用
 * @return 读到的字符，取值 0x00..0xFF
 * @note   死等 RXNE，不可在中断里调用；回显开关为 1 时顺带回显。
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
 * @brief  发送一个字节（阻塞等 TXE）。
 *
 * @param[in]  byte  待发送字节，取值 0x00..0xFF
 * @note   fputc 内部逐字节调用，不取日志锁；锁由 printf 在行首统一持有。
 */
void Usart1_SendByte(uint8_t byte)
{
    Usart1_HwSendByte(byte);
}

/**
 * @brief  发送一段指定长度的数据。
 *
 * @param[in]  buf  数据首址；NULL 或 len 为 0 时直接返回
 * @param[in]  len  字节数
 * @note   整段期间持有日志锁，取锁最多等 500 ms，超时则不加锁直发。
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
 * @brief  发送以 '\0' 结尾的字符串。
 *
 * @param[in]  str  字符串首址；NULL 时直接返回
 * @note   整串持有日志锁，取锁最多等 500 ms。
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
 * @brief  等待最后一个字节真正移位完成（TC = 1）。
 *
 * @note   复位、掉电或切换下载前调用，避免末字符被截断；死等 TC，不要在中断里长等。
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
 * @param[out]  byte  读到时回填字节
 * @return 1 = 读到数据；0 = 暂无数据或 byte 为 NULL
 * @note   读 DR 顺带清 ORE/NE/FE，上层处理慢导致的溢出可在此恢复。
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
 * @return 读到的字节，取值 0x00..0xFF
 * @note   死等 RXNE，无数据就一直停在这里，不可在中断里调用；scanf 与命令解析用它。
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
 * @brief  丢弃接收缓冲中已到与在途的字符。
 *
 * @note   scanf 解析失败后清场用：忙等约 5 ms（200000 次空转）等线路空闲，
 *         最后读一次 DR 顺带清 ORE/NE/FE。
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
 * @brief  阻塞读一整行到缓冲区，带回显与退格处理。
 *
 * @param[out]  buf   接收缓冲区，写入以 '\0' 结尾的行
 * @param[in]   size  缓冲区容量（含结尾 '\0'）；0 或 buf 为 NULL 时返回 0
 * @return 实际写入的字符数（不含 '\0'）
 * @note   遇 '\r' 或 '\n' 结束并回显 CRLF；缓冲满后多余字符丢弃并响铃；
 *         终端发 CRLF 时会再等约 1 ms 吃掉尾随 '\n'，避免下一行读成空行。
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

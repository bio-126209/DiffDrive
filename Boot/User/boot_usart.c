/**
  ******************************************************************************
  * @file    boot_usart.c
  * @brief   Bootloader 的 USART1 最小实现（普通 C，引脚参数在本文件内）
  * @author  DSH
  * @date    2026-12-08
  *
  * 硬件：PA9 -> USART1_TX -> P10 跳线 -> CH340C RXD -> USB Type-C
  *       PA10 <- USART1_RX <- P10 跳线 <- CH340C TXD
  *       !! P10 跳线帽必须插上 !!
  *
  * 实现要点：
  *   - 只做 8N1 收发，不使用中断/DMA，不用 FreeRTOS；
  *   - 发送阻塞等 TXE，Flush 等 TC，保证跳转前最后一串字符已移出；
  *   - Deinit 关 USART、RXNE 中断、NVIC 使能与 pending，避免交接后残留中断。
  ******************************************************************************
  */

#include "boot_usart.h"

/* USART1 引脚与复用 */
#define BOOT_USART_GPIO_PORT      GPIOA
#define BOOT_USART_GPIO_CLK       RCC_AHB1Periph_GPIOA
#define BOOT_USART_TX_PIN         GPIO_Pin_9
#define BOOT_USART_TX_PINSRC      GPIO_PinSource9
#define BOOT_USART_RX_PIN         GPIO_Pin_10
#define BOOT_USART_RX_PINSRC      GPIO_PinSource10
#define BOOT_USART_GPIO_AF        GPIO_AF_USART1
#define BOOT_USART_PERIPH         USART1
#define BOOT_USART_PERIPH_CLK     RCC_APB2Periph_USART1

/* 发送/接收等待上限：按 168 MHz 下限粗算，只防死等，不作为波特率依据 */
#define BOOT_USART_TXE_SPIN       100000U
#define BOOT_USART_TC_SPIN        1000000U

/**
 * @brief  配置 USART1 引脚 PA9(TX)/PA10(RX) 为复用推挽输出 + 上拉输入。
 *
 * @note   引脚与复用号 AF7 写死在本文件，不依赖 APP 的 Usart1 模块，
 *         这样 Boot 与 APP 可以各自独立编译、互不牵连。
 */
static void Boot_Usart_GpioInit(void)
{
    GPIO_InitTypeDef gpio;  /* PA9/PA10 复用推挽配置（AF7 = USART1） */

    RCC_AHB1PeriphClockCmd(BOOT_USART_GPIO_CLK, ENABLE);

    GPIO_PinAFConfig(BOOT_USART_GPIO_PORT, BOOT_USART_TX_PINSRC, BOOT_USART_GPIO_AF);
    GPIO_PinAFConfig(BOOT_USART_GPIO_PORT, BOOT_USART_RX_PINSRC, BOOT_USART_GPIO_AF);

    gpio.GPIO_Pin   = BOOT_USART_TX_PIN | BOOT_USART_RX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BOOT_USART_GPIO_PORT, &gpio);
}

/**
 * @brief  以指定波特率初始化 USART1（8N1、无流控、不开中断）。
 *
 * @param[in]  baudrate  波特率；传 0 时回落到 BOOT_USART_BAUDRATE（115200）。
 * @note   先配 GPIO 再配外设；接收走轮询、不注册 NVIC，
 *         因此跳转 APP 前不需要额外反注册中断。
 */
void Boot_Usart_Init(uint32_t baudrate)
{
    USART_InitTypeDef usart;  /* 串口参数结构：115200 / 8N1 / 无流控 / 收发均开 */

    if (baudrate == 0U)
    {
        baudrate = BOOT_USART_BAUDRATE;
    }

    Boot_Usart_GpioInit();

    RCC_APB2PeriphClockCmd(BOOT_USART_PERIPH_CLK, ENABLE);

    usart.USART_BaudRate            = baudrate;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(BOOT_USART_PERIPH, &usart);

    USART_ITConfig(BOOT_USART_PERIPH, USART_IT_RXNE, DISABLE);
    USART_Cmd(BOOT_USART_PERIPH, ENABLE);
}

/**
 * @brief  关掉 USART1：停接收中断、关外设、清 NVIC 挂起。
 *
 * @note   跳转 APP 前调用；APP 会按自己的配置重新初始化串口。
 */
void Boot_Usart_Deinit(void)
{
    USART_ITConfig(BOOT_USART_PERIPH, USART_IT_RXNE, DISABLE);
    USART_Cmd(BOOT_USART_PERIPH, DISABLE);
    NVIC_DisableIRQ(USART1_IRQn);
    NVIC_ClearPendingIRQ(USART1_IRQn);
}

/**
 * @brief  阻塞发送一个字节。
 *
 * @param[in]  byte  待发送字节。
 * @note   等 TXE 带自旋上限，串口被外部拉死时不会永久卡住 Boot。
 */
void Boot_Usart_PutByte(uint8_t byte)
{
    uint32_t spin = 0U;  /* TXE 等待计数，达到上限就强制发送，避免 TX 脚异常时死等 */

    while ((USART_GetFlagStatus(BOOT_USART_PERIPH, USART_FLAG_TXE) == RESET) &&
           (spin < BOOT_USART_TXE_SPIN))
    {
        spin++;
    }
    USART_SendData(BOOT_USART_PERIPH, (uint16_t)byte);
}

/**
 * @brief  发送以 '\0' 结尾的字符串。
 *
 * @param[in]  str  待发送字符串；NULL 直接返回。
 * @note   逐字节调用 Boot_Usart_PutByte()，内部按 TXE 自旋上限节流。
 */
void Boot_Usart_Puts(const char *str)
{
    if (str == 0)
    {
        return;
    }
    while (*str != '\0')
    {
        Boot_Usart_PutByte((uint8_t)(*str));
        str++;
    }
}

/**
 * @brief  等待发送移位寄存器彻底空（TC 置位）。
 *
 * @note   打印完关键信息或跳转前调用，避免最后一个字节被截断；
 *         同样带自旋上限，超时放弃等待。
 */
void Boot_Usart_Flush(void)
{
    uint32_t spin = 0U;  /* TC 等待计数，达到上限直接返回，只用于跳转前确保最后一字节移出 */

    while ((USART_GetFlagStatus(BOOT_USART_PERIPH, USART_FLAG_TC) == RESET) &&
           (spin < BOOT_USART_TC_SPIN))
    {
        spin++;
    }
}

/**
 * @brief  查询接收寄存器是否有数据（RXNE）。
 *
 * @return 1 有字节可读；0 无数据。
 */
uint8_t Boot_Usart_RxReady(void)
{
    if (USART_GetFlagStatus(BOOT_USART_PERIPH, USART_FLAG_RXNE) != RESET)
    {
        return 1U;
    }
    return 0U;
}

/**
 * @brief  读一个字节。
 *
 * @param[out]  byte  输出缓冲；NULL 时直接返回 0，不取数据。
 * @return 1 读到并写入 *byte；0 当前无数据或 byte 为 NULL。
 */
uint8_t Boot_Usart_ReadByte(uint8_t *byte)
{
    if (byte == 0)
    {
        return 0U;
    }
    if (Boot_Usart_RxReady() == 0U)
    {
        return 0U;
    }
    *byte = (uint8_t)USART_ReceiveData(BOOT_USART_PERIPH);
    return 1U;
}

/* MicroLIB 下 printf 的重定向出口 */
/**
 * @brief  把 printf 的字符输出重定向到 USART1（PA9 / 115200 8N1）。
 *
 * @param[in]  ch  待输出字符（MicroLIB 逐字符回调）。
 * @param[in]  f   文件句柄，未使用。
 * @return 写出的字符本身，满足标准 fputc 语义。
 * @note   只有 Boot 用这个重定向；Boot 的全部 printf 最终都从 USART1 的
 *         PA9 脚（经 P10 跳线到 CH340C）发出，APP 侧有自己的日志模块，不共用。
 */
int fputc(int ch, FILE *f)
{
    (void)f;
    Boot_Usart_PutByte((uint8_t)ch);
    return ch;
}

/************************ (C) COPYRIGHT *****END OF FILE****/

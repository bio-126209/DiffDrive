/**
  ******************************************************************************
  * @file    w25q128.c
  * @brief   板载 25Q128（16 MB SPI NOR Flash）阻塞式驱动，T028/V1。
  * @author  DSH
  * @date    2026-12-08
  *
  * 设计取舍：
  *   1) 只用标准外设库的阻塞收发，不用 DMA、不用中断：擦写 Flash 是低频操作，
  *      阻塞实现最不容易和 FreeRTOS 的临界区语义纠缠，代价是调用期间占住 CPU。
  *   2) 所有等待都带循环上限，芯片不在位时返回超时而不是死等。
  *   3) 页编程与扇区擦除后都回读/等 BUSY，写失败能立刻暴露，不靠"应该写进去了"。
  *
  * 引脚与总线：
  *   SPI1：PB3 = SCK、PB4 = MISO、PB5 = MOSI（AF5），PB14 = F_CS（推挽输出，空闲高）。
  *   分频 4 → 84 MHz / 4 = 21 MHz，先按保守速度跑通，稳定后再考虑 /2（42 MHz）。
  ******************************************************************************
  */

#include "w25q128.h"

#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_spi.h"

/* ---------------------------------------------------------------------------
 * 引脚与总线（唯一出现端口/脚号的地方）
 * ------------------------------------------------------------------------- */
#define W25Q_SPI                SPI1
#define W25Q_SPI_CLK            RCC_APB2Periph_SPI1
#define W25Q_SPI_AF             GPIO_AF_SPI1
#define W25Q_SPI_PRESCALER      SPI_BaudRatePrescaler_4

#define W25Q_GPIO_CLK           (RCC_AHB1Periph_GPIOB)
#define W25Q_SCK_PORT           GPIOB
#define W25Q_SCK_PIN            GPIO_Pin_3
#define W25Q_SCK_PINSRC         GPIO_PinSource3
#define W25Q_MISO_PORT          GPIOB
#define W25Q_MISO_PIN           GPIO_Pin_4
#define W25Q_MISO_PINSRC        GPIO_PinSource4
#define W25Q_MOSI_PORT          GPIOB
#define W25Q_MOSI_PIN           GPIO_Pin_5
#define W25Q_MOSI_PINSRC        GPIO_PinSource5
#define W25Q_CS_PORT            GPIOB
#define W25Q_CS_PIN             GPIO_Pin_14

/* ---------------------------------------------------------------------------
 * 指令与超时
 * ------------------------------------------------------------------------- */
#define W25Q_CMD_WRITE_ENABLE   0x06U
#define W25Q_CMD_READ_STATUS1   0x05U
#define W25Q_CMD_READ_DATA      0x03U
#define W25Q_CMD_PAGE_PROGRAM   0x02U
#define W25Q_CMD_SECTOR_ERASE   0x20U
#define W25Q_CMD_BLOCK_ERASE    0xD8U
#define W25Q_CMD_CHIP_ERASE     0xC7U
#define W25Q_CMD_JEDEC_ID       0x9FU

#define W25Q_STATUS_BUSY        0x01U   /* SR1 bit0：1 = 内部擦写未完成 */
#define W25Q_ID_CAPACITY_16MB   0x18U   /* JEDEC 第三字节：2^24 = 16 MB */

#define W25Q_SPI_TIMEOUT        100000UL        /* 单字节收发等待上限（循环次数） */
#define W25Q_BUSY_TIMEOUT       2000000UL       /* 页编程/扇区擦除等待上限 */
#define W25Q_CHIP_TIMEOUT       20000000UL      /* 整片擦除等待上限 */

/* 最近一次初始化是否识别到芯片，供上层决定要不要用 */
static uint8_t s_w25q_present = 0U;

/* ---------------------------------------------------------------------------
 * 内部原语
 * ------------------------------------------------------------------------- */

/**
  * @brief  片选拉低，开始一次指令交互。
  */
static void W25Q_CsLow(void)
{
    GPIO_ResetBits(W25Q_CS_PORT, W25Q_CS_PIN);
}

/**
  * @brief  片选拉高，结束一次指令交互（芯片在上升沿执行擦写）。
  */
static void W25Q_CsHigh(void)
{
    GPIO_SetBits(W25Q_CS_PORT, W25Q_CS_PIN);
}

/**
  * @brief  收发一个字节（全双工，发送即接收）。
  * @param[in] tx 要发送的字节；读操作时通常填 0xFF
  * @retval 同时收到的字节；超时返回 0xFF（调用方靠后续校验发现异常）
  */
static uint8_t W25Q_Transfer(uint8_t tx)
{
    uint32_t guard;

    guard = W25Q_SPI_TIMEOUT;
    while (SPI_I2S_GetFlagStatus(W25Q_SPI, SPI_I2S_FLAG_TXE) == RESET)
    {
        if (--guard == 0U)
        {
            return 0xFFU;
        }
    }
    SPI_I2S_SendData(W25Q_SPI, tx);

    guard = W25Q_SPI_TIMEOUT;
    while (SPI_I2S_GetFlagStatus(W25Q_SPI, SPI_I2S_FLAG_RXNE) == RESET)
    {
        if (--guard == 0U)
        {
            return 0xFFU;
        }
    }
    return (uint8_t)SPI_I2S_ReceiveData(W25Q_SPI);
}

/**
  * @brief  发送 24 位地址，高字节在前（NOR 的统一地址格式）。
  * @param[in] addr 目标地址
  */
static void W25Q_SendAddr(uint32_t addr)
{
    (void)W25Q_Transfer((uint8_t)((addr >> 16) & 0xFFU));
    (void)W25Q_Transfer((uint8_t)((addr >> 8) & 0xFFU));
    (void)W25Q_Transfer((uint8_t)(addr & 0xFFU));
}

/**
  * @brief  读状态寄存器 1 的 BUSY 位，等芯片内部擦写结束。
  * @param[in] timeout 循环上限
  * @retval W25Q_OK = 已空闲；W25Q_ERR_TIMEOUT = 超过上限仍在忙
  */
static W25Q_Status_t W25Q_WaitReady(uint32_t timeout)
{
    uint8_t sr;

    for (;;)
    {
        W25Q_CsLow();
        (void)W25Q_Transfer(W25Q_CMD_READ_STATUS1);
        sr = W25Q_Transfer(0xFFU);
        W25Q_CsHigh();

        if ((sr & W25Q_STATUS_BUSY) == 0U)
        {
            return W25Q_OK;
        }
        if (timeout-- == 0U)
        {
            return W25Q_ERR_TIMEOUT;
        }
    }
}

/**
  * @brief  发送写使能（0x06），每次擦/写之前都必须调用。
  */
static void W25Q_WriteEnable(void)
{
    W25Q_CsLow();
    (void)W25Q_Transfer(W25Q_CMD_WRITE_ENABLE);
    W25Q_CsHigh();
}

/**
  * @brief  地址合法性检查：落在 16 MB 范围内且长度不越界。
  * @param[in] addr 起始地址
  * @param[in] len  字节数
  * @retval 1 = 合法；0 = 越界
  */
static uint8_t W25Q_AddrOk(uint32_t addr, uint32_t len)
{
    if (addr >= W25Q128_TOTAL_SIZE)
    {
        return 0U;
    }
    if (len > (W25Q128_TOTAL_SIZE - addr))
    {
        return 0U;
    }
    return 1U;
}

/* ---------------------------------------------------------------------------
 * 对外接口
 * ------------------------------------------------------------------------- */

/**
  * @brief  初始化 SPI1、片选与 PB3/PB4/PB5，并读 ID 判断芯片是否在位。
  * @note   会把 SWJ_CFG 设成 010：关闭 JTAG-DP、保留 SW-DP，从而释放 PB3(JTDO)/PB4(NJTRST)。
  *         之后再想用 JTAG 调试必须重新打开，本工程固定用 SWD。
  */
void W25Q128_Init(void)
{
    GPIO_InitTypeDef gpio;
    SPI_InitTypeDef  spi;
    uint32_t         id;

    RCC_AHB1PeriphClockCmd(W25Q_GPIO_CLK, ENABLE);
    RCC_APB2PeriphClockCmd(W25Q_SPI_CLK | RCC_APB2Periph_SYSCFG, ENABLE);

    /* 0) 释放 PB3/PB4：复位后它们是 JTDO/NJTRST，JTAG-DP 开着时不能当 SPI1 用（RM0090 SWJ_CFG）。
     *    读改写，保留 MII_RMII_SEL 等其它位。 */
    {
        volatile uint32_t *const afio_mapr = (volatile uint32_t *)0x40010004UL;
        *afio_mapr = (*afio_mapr & ~(0x7UL << 24)) | (0x2UL << 24);
    }

    /* 1) 片选先锁存为高再配置成输出，避免上电瞬间误选中芯片 */
    GPIO_SetBits(W25Q_CS_PORT, W25Q_CS_PIN);
    gpio.GPIO_Pin   = W25Q_CS_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(W25Q_CS_PORT, &gpio);

    /* 2) SCK/MISO/MOSI 复用为 SPI1（AF5） */
    gpio.GPIO_Pin   = W25Q_SCK_PIN | W25Q_MISO_PIN | W25Q_MOSI_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    gpio.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_Init(W25Q_SCK_PORT, &gpio);
    GPIO_PinAFConfig(W25Q_SCK_PORT, W25Q_SCK_PINSRC, W25Q_SPI_AF);
    GPIO_PinAFConfig(W25Q_MISO_PORT, W25Q_MISO_PINSRC, W25Q_SPI_AF);
    GPIO_PinAFConfig(W25Q_MOSI_PORT, W25Q_MOSI_PINSRC, W25Q_SPI_AF);

    /* 3) SPI1：主机、8 位、模式 0、软件 NSS、MSB 先出 */
    SPI_I2S_DeInit(W25Q_SPI);
    spi.SPI_Direction         = SPI_Direction_2Lines_FullDuplex;
    spi.SPI_Mode              = SPI_Mode_Master;
    spi.SPI_DataSize          = SPI_DataSize_8b;
    spi.SPI_CPOL              = SPI_CPOL_Low;
    spi.SPI_CPHA              = SPI_CPHA_1Edge;
    spi.SPI_NSS               = SPI_NSS_Soft;
    spi.SPI_BaudRatePrescaler = W25Q_SPI_PRESCALER;
    spi.SPI_FirstBit          = SPI_FirstBit_MSB;
    spi.SPI_CRCPolynomial     = 7U;
    SPI_Init(W25Q_SPI, &spi);
    SPI_Cmd(W25Q_SPI, ENABLE);

    /* 4) 读 ID：容量字节（最低 8 位）必须是 0x18（2^24 = 16 MB），否则视为不在位。
     *    不校验厂商字节：NM25Q128 / BY25Q128 / GD25Q128 等与 W25Q128 是
     *    pin-to-pin 且命令集兼容的替代品，厂商字节各不相同（0xEF / 0x0B / 0x68 / 0xC8 …），
     *    用厂商字节做判据会把正常芯片判成不在位。
     *    全 1（0xFFFFFF）是 MISO 被拉高或芯片缺席的典型读数，单独排除。 */
    id = W25Q128_ReadJedecId();
    if ((id == 0xFFFFFFUL) || ((id & 0xFFU) != W25Q_ID_CAPACITY_16MB))
    {
        s_w25q_present = 0U;
    }
    else
    {
        s_w25q_present = 1U;
    }
}

/**
  * @brief  读 JEDEC ID（0x9F），判断型号与容量。
  * @retval 24 位 ID，或 0xFFFFFFFF 表示读回全 1（大概率没接芯片）
  */
uint32_t W25Q128_ReadJedecId(void)
{
    uint32_t id = 0U;

    W25Q_CsLow();
    (void)W25Q_Transfer(W25Q_CMD_JEDEC_ID);
    id |= ((uint32_t)W25Q_Transfer(0xFFU)) << 16;
    id |= ((uint32_t)W25Q_Transfer(0xFFU)) << 8;
    id |= ((uint32_t)W25Q_Transfer(0xFFU));
    W25Q_CsHigh();

    return id;
}

/**
  * @brief  查询初始化时是否识别到 16 MB 芯片。
  * @retval 1 = 在位；0 = 不在位
  */
uint8_t W25Q128_IsPresent(void)
{
    return s_w25q_present;
}

/**
  * @brief  连续读（0x03），无页边界限制。
  * @param[in] addr 起始地址
  * @param[in,out] buf  接收缓冲区
  * @param[in] len  字节数
  * @retval W25Q_OK / W25Q_ERR_PARAM
  */
W25Q_Status_t W25Q128_Read(uint32_t addr, uint8_t *buf, uint32_t len)
{
    uint32_t i;

    if ((buf == 0) || (W25Q_AddrOk(addr, len) == 0U))
    {
        return W25Q_ERR_PARAM;
    }

    W25Q_CsLow();
    (void)W25Q_Transfer(W25Q_CMD_READ_DATA);
    W25Q_SendAddr(addr);
    for (i = 0U; i < len; i++)
    {
        buf[i] = W25Q_Transfer(0xFFU);
    }
    W25Q_CsHigh();

    return W25Q_OK;
}

/**
  * @brief  页内编程（0x02），最多 256 字节且不得跨页。
  * @param[in] addr 起始地址
  * @param[in] buf  数据
  * @param[in] len  1 ~ 256
  * @retval W25Q_OK / W25Q_ERR_PARAM / W25Q_ERR_TIMEOUT / W25Q_ERR_VERIFY
  * @note   写完立刻回读比对，能抓出"忘了先擦"这类错误。
  */
W25Q_Status_t W25Q128_PageProgram(uint32_t addr, const uint8_t *buf, uint16_t len)
{
    uint32_t      i;
    uint8_t       chk;
    W25Q_Status_t st;

    if ((buf == 0) || (len == 0U) || (len > (uint16_t)W25Q128_PAGE_SIZE))
    {
        return W25Q_ERR_PARAM;
    }
    if ((addr % W25Q128_PAGE_SIZE) + len > W25Q128_PAGE_SIZE)
    {
        return W25Q_ERR_PARAM;              /* 跨页会回卷覆盖，坚决拒绝 */
    }
    if (W25Q_AddrOk(addr, len) == 0U)
    {
        return W25Q_ERR_PARAM;
    }

    W25Q_WriteEnable();
    W25Q_CsLow();
    (void)W25Q_Transfer(W25Q_CMD_PAGE_PROGRAM);
    W25Q_SendAddr(addr);
    for (i = 0U; i < len; i++)
    {
        (void)W25Q_Transfer(buf[i]);
    }
    W25Q_CsHigh();

    st = W25Q_WaitReady(W25Q_BUSY_TIMEOUT);
    if (st != W25Q_OK)
    {
        return st;
    }

    /* 回读校验：NOR 写只会把 1 变 0，写错通常是没擦干净 */
    for (i = 0U; i < len; i++)
    {
        (void)W25Q128_Read(addr + i, &chk, 1U);
        if (chk != buf[i])
        {
            return W25Q_ERR_VERIFY;
        }
    }
    return W25Q_OK;
}

/**
  * @brief  自动分页写：按 256 字节切块调用 W25Q128_PageProgram()。
  * @param[in] addr 起始地址
  * @param[in] buf  数据
  * @param[in] len  字节数
  * @retval W25Q_OK 或首个失败页的返回码
  */
W25Q_Status_t W25Q128_Write(uint32_t addr, const uint8_t *buf, uint32_t len)
{
    uint32_t      done = 0U;
    uint32_t      room;
    uint16_t      chunk;
    W25Q_Status_t st;

    if ((buf == 0) || (len == 0U) || (W25Q_AddrOk(addr, len) == 0U))
    {
        return W25Q_ERR_PARAM;
    }

    while (done < len)
    {
        room = W25Q128_PAGE_SIZE - ((addr + done) % W25Q128_PAGE_SIZE);
        chunk = (uint16_t)(((len - done) < room) ? (len - done) : room);

        st = W25Q128_PageProgram(addr + done, &buf[done], chunk);
        if (st != W25Q_OK)
        {
            return st;
        }
        done += chunk;
    }
    return W25Q_OK;
}

/**
  * @brief  擦 4 KB 扇区（0x20）。
  * @param[in] addr 扇区内任意地址
  * @retval W25Q_OK / W25Q_ERR_PARAM / W25Q_ERR_TIMEOUT
  */
W25Q_Status_t W25Q128_EraseSector(uint32_t addr)
{
    if (W25Q_AddrOk(addr, 1U) == 0U)
    {
        return W25Q_ERR_PARAM;
    }

    W25Q_WriteEnable();
    W25Q_CsLow();
    (void)W25Q_Transfer(W25Q_CMD_SECTOR_ERASE);
    W25Q_SendAddr(addr & ~(W25Q128_SECTOR_SIZE - 1UL));
    W25Q_CsHigh();

    return W25Q_WaitReady(W25Q_BUSY_TIMEOUT);
}

/**
  * @brief  擦 64 KB 块（0xD8）。
  * @param[in] addr 块内任意地址
  * @retval W25Q_OK / W25Q_ERR_PARAM / W25Q_ERR_TIMEOUT
  */
W25Q_Status_t W25Q128_EraseBlock64K(uint32_t addr)
{
    if (W25Q_AddrOk(addr, 1U) == 0U)
    {
        return W25Q_ERR_PARAM;
    }

    W25Q_WriteEnable();
    W25Q_CsLow();
    (void)W25Q_Transfer(W25Q_CMD_BLOCK_ERASE);
    W25Q_SendAddr(addr & ~(W25Q128_BLOCK_SIZE - 1UL));
    W25Q_CsHigh();

    return W25Q_WaitReady(W25Q_BUSY_TIMEOUT * 4U);
}

/**
  * @brief  整片擦除（0xC7）。
  * @retval W25Q_OK / W25Q_ERR_TIMEOUT
  * @note   耗时可达数十秒，期间不要安排实时任务。
  */
W25Q_Status_t W25Q128_EraseChip(void)
{
    W25Q_WriteEnable();
    W25Q_CsLow();
    (void)W25Q_Transfer(W25Q_CMD_CHIP_ERASE);
    W25Q_CsHigh();

    return W25Q_WaitReady(W25Q_CHIP_TIMEOUT);
}

/**
  * @brief  返回码转字符串，用于日志。
  * @param[in] st 返回码
  * @retval 常量字符串
  */
const char *W25Q128_StatusName(W25Q_Status_t st)
{
    switch (st)
    {
        case W25Q_OK:          return "OK";
        case W25Q_ERR_PARAM:   return "PARAM";
        case W25Q_ERR_ID:      return "ID";
        case W25Q_ERR_TIMEOUT: return "TIMEOUT";
        case W25Q_ERR_VERIFY:  return "VERIFY";
        default:               return "UNKNOWN";
    }
}

/**
  ******************************************************************************
  * @file    Boot_Main.c
  * @brief   T027/V1：离线 IAP Bootloader（裸机，无 RTOS）
  * @author  DSH
  * @date    2026-12-08
  *
  * 启动流程（每一步都只依赖片内状态，不联网）：
  *   1. 先把 B/C 两路电机控制脚与 SPI 片选钉在安全电平（PD7/STBY 低、B 路
  *      PG6/PG7 与 PE5/PWM 低、C 路 PC10/PC11 与 PE6/PWM 低，PB14/F_CS 高），
  *      全程不初始化 TIM9、不做 PWM——安装、等待、进维护期间电机都保持 SafeOff；
  *   2. 开 USART1 打标识与分区信息（115200/8N1），挂 Boot_Iap 的日志出口；
  *   3. 读 S4 元数据，按 state 分流：
  *        PENDING / INSTALLING / FAILED → 校验候选镜像 → 安装到运行区 → 复核 → 启动；
  *        INSTALLED / IDLE             → 复核已装镜像 → 启动；
  *        REJECTED                     → 不再安装，按已装镜像启动（启动不了进维护）；
  *        MAINT                        → 直接维护（禁止跳转，SafeOff 常驻）；
  *      元数据整片无效（首次烧写或 S4 被擦）时退回“只校验向量就跳转”的兼容路径，
  *      便于用烧录器单独烧 APP 调试；该路径不写元数据、不做 SHA 复核。
  *   4. 任何一步判定“运行区不可信”，都进 Boot_Maintenance()：禁止跳转、电机保持
  *      SafeOff、每 5 s 打一行心跳，KEY0 按下可手动重试一次安装。
  *
  * 安装语义见 Boot_Iap.c：擦除前落盘 INSTALLING+progress，每扇区回读校验后推进
  * progress，整镜像 SHA-256 复核通过才提交 INSTALLED；候选区全程只读，所以任何
  * 时刻掉电后都能凭候选区继续装（本轮无旧版本备份，不承诺自动回滚）。
  *
  * 交接契约（跳转前一次性处理，跳完不再回 Boot）：
  *   - 只从主线程跳转；CONTROL 保持 0（Thread/Privileged/MSP，PSP 未使用）；
  *   - 关 SysTick（CTRL/LOAD/VAL 清零）、关 USART1 与 RXNE 中断；
  *   - 清全部 NVIC 使能与 pending，再清 PendSV/SysTick pending；
  *   - SCB->VTOR 指向 APP 区首并 DSB/ISB；
  *   - MSP 与 PRIMASK/BASEPRI/FAULTMASK 的清理都在 boot_jump.s 的独立汇编跳板里
  *     完成（CPSIE I / CPSIE F / BASEPRI=0），改 MSP 之后不再有任何普通 C 栈操作。
  ******************************************************************************
  */

#include "stm32f4xx.h"
#include "iap_layout.h"
#include "boot_usart.h"
#include "Boot_Iap.h"
#include "Iap_Meta.h"

/* 版本标识：改这里就等于改 Boot 的串口标识 */
#define BOOT_FW_NAME              "BOOT"
#define BOOT_FW_VERSION           "v1.1"
#define BOOT_FW_STAGE             "T027/V1 离线IAP"

/* boot_try 与 healthy 只约定接口，本阶段不启用（等 APP 侧 app_Boot.c 配套） */
#define BOOT_BOOT_TRY_ENABLE      0

/* 安全电平：B/C 两路电机的 PWM 与方向脚全低 + 共享 STBY 低，SPI 片选默认高。
 * 引脚按 Agent/PROJECT.md D.5.12（T014/V1）：B 路 PWM=PE5(TIM9_CH1)、IN1=PG6、IN2=PG7；
 * C 路 PWM=PE6(TIM9_CH2)、IN1=PC10、IN2=PC11；两路共用 STBY=PD7（低 = 待机）。
 * Boot 只把脚钉在低电平，不初始化 TIM9、不出 PWM。 */
#define BOOT_SPI_PORT             GPIOB
#define BOOT_SPI_CLK              RCC_AHB1Periph_GPIOB
#define BOOT_SPI_CS_PIN           GPIO_Pin_14

#define BOOT_MOTOR_B_PWM_PORT     GPIOE
#define BOOT_MOTOR_B_PWM_CLK      RCC_AHB1Periph_GPIOE
#define BOOT_MOTOR_B_PWM_PIN      GPIO_Pin_5

#define BOOT_MOTOR_B_DIR_PORT     GPIOG
#define BOOT_MOTOR_B_DIR_CLK      RCC_AHB1Periph_GPIOG
#define BOOT_MOTOR_B_IN1_PIN      GPIO_Pin_6
#define BOOT_MOTOR_B_IN2_PIN      GPIO_Pin_7

#define BOOT_MOTOR_C_PWM_PORT     GPIOE
#define BOOT_MOTOR_C_PWM_CLK      RCC_AHB1Periph_GPIOE
#define BOOT_MOTOR_C_PWM_PIN      GPIO_Pin_6

#define BOOT_MOTOR_C_DIR_PORT     GPIOC
#define BOOT_MOTOR_C_DIR_CLK      RCC_AHB1Periph_GPIOC
#define BOOT_MOTOR_C_IN1_PIN      GPIO_Pin_10
#define BOOT_MOTOR_C_IN2_PIN      GPIO_Pin_11

#define BOOT_MOTOR_STBY_PORT      GPIOD
#define BOOT_MOTOR_STBY_CLK       RCC_AHB1Periph_GPIOD
#define BOOT_MOTOR_STBY_PIN       GPIO_Pin_7

/* 按键：KEY0 = PE4，上拉、按下为低 */
#define BOOT_KEY_PORT             GPIOE
#define BOOT_KEY_CLK              RCC_AHB1Periph_GPIOE
#define BOOT_KEY0_PIN             GPIO_Pin_4

/* 轮询与心跳间隔 */
#define BOOT_POLL_MS              50U
#define BOOT_MAINT_HEARTBEAT_MS   5000U

/* 安装前至少保留的空槽数：一次安装最多 3~4 条记录（INSTALLING + 每扇区 + INSTALLED），
 * 留出余量后再整理日志，避免安装过程中撞到“槽满触发整扇区擦除”的长时间闭锁。 */
#define BOOT_META_SLOTS_NEEDED    8U

static uint8_t s_boot_dwt_ready = 0U;  /**< DWT 是否可用：1 = CYCCNT 正在计数，Boot_DelayMs 走硬件周期；0 = 回退到空转 */

/**
 * @brief  上电第一步：把会驱动电机/外设的 6 个引脚配成安全电平输出。
 *
 * @note   顺序刻意是“先写电平、再配成输出”，避免配置瞬间出现高电平毛刺。
 *         STBY 低 = 驱动芯片硬关断，IN1/IN2 低 = 方向锁死，
 *         PWM 低 = 无占空比，SPI_CS 高 = 从设备不选中。
 *         本函数只在启动最前面调用一次，之后每轮由 Boot_MotorSafeOff() 复钉。
 */
static void Boot_SafeGpio_Init(void)
{
    GPIO_InitTypeDef gpio;  /* 本函数复用的 GPIO 配置结构，每个安全脚只改 Pin 后重新 GPIO_Init */

    RCC_AHB1PeriphClockCmd(BOOT_SPI_CLK | BOOT_MOTOR_B_PWM_CLK | BOOT_MOTOR_B_DIR_CLK |
                           BOOT_MOTOR_C_PWM_CLK | BOOT_MOTOR_C_DIR_CLK |
                           BOOT_MOTOR_STBY_CLK, ENABLE);

    /* 先写电平再配成输出，避免配置瞬间出现高电平毛刺 */
    GPIO_ResetBits(BOOT_MOTOR_STBY_PORT, BOOT_MOTOR_STBY_PIN);
    GPIO_ResetBits(BOOT_MOTOR_B_DIR_PORT, BOOT_MOTOR_B_IN1_PIN | BOOT_MOTOR_B_IN2_PIN);
    GPIO_ResetBits(BOOT_MOTOR_C_DIR_PORT, BOOT_MOTOR_C_IN1_PIN | BOOT_MOTOR_C_IN2_PIN);
    GPIO_ResetBits(BOOT_MOTOR_B_PWM_PORT, BOOT_MOTOR_B_PWM_PIN);
    GPIO_ResetBits(BOOT_MOTOR_C_PWM_PORT, BOOT_MOTOR_C_PWM_PIN);
    GPIO_SetBits(BOOT_SPI_PORT,           BOOT_SPI_CS_PIN);

    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;

    gpio.GPIO_Pin = BOOT_MOTOR_STBY_PIN;
    GPIO_Init(BOOT_MOTOR_STBY_PORT, &gpio);

    gpio.GPIO_Pin = BOOT_MOTOR_B_IN1_PIN | BOOT_MOTOR_B_IN2_PIN;
    GPIO_Init(BOOT_MOTOR_B_DIR_PORT, &gpio);

    gpio.GPIO_Pin = BOOT_MOTOR_C_IN1_PIN | BOOT_MOTOR_C_IN2_PIN;
    GPIO_Init(BOOT_MOTOR_C_DIR_PORT, &gpio);

    gpio.GPIO_Pin = BOOT_MOTOR_B_PWM_PIN;
    GPIO_Init(BOOT_MOTOR_B_PWM_PORT, &gpio);

    gpio.GPIO_Pin = BOOT_MOTOR_C_PWM_PIN;
    GPIO_Init(BOOT_MOTOR_C_PWM_PORT, &gpio);

    gpio.GPIO_Pin = BOOT_SPI_CS_PIN;
    GPIO_Init(BOOT_SPI_PORT, &gpio);
}

/**
 * @brief  再次把 B/C 两路电机钉到 SafeOff（STBY 拉低）。
 *
 * @note   安装、等待、维护期间每轮都调一次：成本是几条 GPIO 写，换来的是
 *         “任何异常分支都不会让电机转起来”。Boot 从不把 STBY 拉高。
 */
static void Boot_MotorSafeOff(void)
{
    GPIO_ResetBits(BOOT_MOTOR_STBY_PORT, BOOT_MOTOR_STBY_PIN);
    GPIO_ResetBits(BOOT_MOTOR_B_DIR_PORT, BOOT_MOTOR_B_IN1_PIN | BOOT_MOTOR_B_IN2_PIN);
    GPIO_ResetBits(BOOT_MOTOR_C_DIR_PORT, BOOT_MOTOR_C_IN1_PIN | BOOT_MOTOR_C_IN2_PIN);
    GPIO_ResetBits(BOOT_MOTOR_B_PWM_PORT, BOOT_MOTOR_B_PWM_PIN);
    GPIO_ResetBits(BOOT_MOTOR_C_PWM_PORT, BOOT_MOTOR_C_PWM_PIN);
}

/**
 * @brief  初始化 KEY0（PE4）为上拉输入，作为 Boot 阶段唯一人工入口。
 *
 * @note   上拉输入、低电平有效。启动时按住 = 停在 Boot 不跳 APP，
 *         维护态按下 = 手动重试安装。引脚见 BOOT_KEY_PORT / BOOT_KEY0_PIN。
 */
static void Boot_KeyInput_Init(void)
{
    GPIO_InitTypeDef gpio;  /* KEY0 输入脚配置结构（上拉输入，按下读回低电平） */

    RCC_AHB1PeriphClockCmd(BOOT_KEY_CLK, ENABLE);

    gpio.GPIO_Pin   = BOOT_KEY0_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_IN;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BOOT_KEY_PORT, &gpio);
}

/**
 * @brief  判断 KEY0 当前是否被按下。
 *
 * @return 1 按下（读回低电平）；0 松开。
 * @note   不做消抖：只用于启动判断和维护态轮询，
 *         抖动最多让判断晚一两个 50 ms 轮询周期，不影响结果。
 */
static uint8_t Boot_Key0_IsDown(void)
{
    if (GPIO_ReadInputDataBit(BOOT_KEY_PORT, BOOT_KEY0_PIN) == Bit_RESET)
    {
        return 1U;
    }
    return 0U;
}

/**
 * @brief  启动 DWT 周期计数器，为 Boot_DelayMs() 提供硬件计时。
 *
 * @note   只开 TRCENA 和 CYCCNTENA，不开中断、不占用 SysTick，
 *         因此不与 APP 的 SysTick/FreeRTOS 抢节拍。
 *         若计数打不开（个别调试器会关 TRCENA），s_boot_dwt_ready 保持 0，
 *         延时自动退化成空转，功能不受影响。
 */
static void Boot_Timing_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U)
    {
        s_boot_dwt_ready = 1U;
    }
}

/**
 * @brief  毫秒级忙等。
 *
 * @param[in]  ms  需要等待的毫秒数，0 表示立即返回。
 * @note   DWT 可用时用 CYCCNT 的无符号差等待，不依赖任何中断；
 *         不可用时按 SystemCoreClock 折算成 volatile 空循环。
 *         仅用于轮询间隔与串口输出节流，不追求精确定时。
 */
static void Boot_DelayMs(uint32_t ms)
{
    if (s_boot_dwt_ready != 0U)
    {
        uint32_t start = DWT->CYCCNT;  /* 延时起点：进入函数时的 CYCCNT 快照，用无符号差避免计数回绕出错 */
        uint32_t ticks = (SystemCoreClock / 1000U) * ms;  /* 需要等待的 CPU 周期数 = SystemCoreClock / 1000 × ms */
        while ((DWT->CYCCNT - start) < ticks)
        {
        }
    }
    else
    {
        volatile uint32_t n;  /* 空转计数变量（volatile，防止 -O2 把空循环整个优化掉） */
        uint32_t loops = (SystemCoreClock / 8000U) * ms;  /* 按 8 次循环约 1 微秒估算的循环次数，仅 DWT 不可用时兜底 */
        for (n = 0U; n < loops; n++)
        {
            __NOP();
        }
    }
}

/**
 * @brief  Boot 串口日志出口：注册给 Boot_Iap，按统一前缀打印一行。
 *
 * @param[in]  text  以 '\0' 结尾的文本，不要求自带换行。
 * @note   实际输出走 USART1（printf 经 MicroLIB 的 fputc 重定向）；
 *         内部补 "引导程序：" 前缀与 CRLF，text 为 NULL 时静默忽略。
 */
static void Boot_Log(const char *text)
{
    if (text != 0)
    {
        printf("引导程序：%s\r\n", text);
    }
}

/**
 * @brief  以十六进制打印 32 字节 SHA-256 摘要。
 *
 * @param[in]  sha  32 字节摘要缓冲。
 * @note   不换行；调用者负责补 "\r\n"，便于与后续内容拼在一行。
 */
static void Boot_PrintSha(const uint8_t sha[32])
{
    uint32_t i;

    for (i = 0U; i < 32U; i++)
    {
        printf("%02X", (unsigned int)sha[i]);
    }
    printf("\r\n");
}

/**
 * @brief  打印当前元数据，便于串口判读“这次为什么装/为什么不装”。
 *
 * @param[in]  st  Iap_Meta_Load 的返回码。
 * @param[in]  m   元数据记录；st != OK 或 m 为 NULL 时只打印失败码。
 * @note   st 无效时打印“按兼容路径：只校验向量”，随后由调用方走兼容分支。
 */
static void Boot_PrintMeta(Iap_Meta_Status_t st, const Iap_Meta_Record_t *m)
{
    if ((st != IAP_META_OK) || (m == 0))
    {
        printf("引导程序：元数据无效 code=%u（按兼容路径：只校验向量）\r\n", (unsigned int)st);
        return;
    }

    printf("引导程序：元数据 seq=%u state=%s flags=0x%02X\r\n",
           (unsigned int)m->seq, Iap_Meta_StateName(m->state), (unsigned int)m->flags);
    printf("引导程序：镜像 len=%u addr=0x%08X ver=0x%08X src=0x%08X progress=%u\r\n",
           (unsigned int)m->image_len,
           (unsigned int)m->image_addr,
           (unsigned int)m->version,
           (unsigned int)m->source_addr,
           (unsigned int)m->progress);
    printf("引导程序：镜像 SHA-256=");
    Boot_PrintSha(m->sha256);
}

/**
 * @brief  跳转前收尾：让中断与外设全部静止，并把向量表基址切到 APP。
 *
 * @note   顺序有讲究：先关全局中断，再停 SysTick、关串口，
 *         然后对 8 组 NVIC 逐个 ICER/ICPR 清使能与挂起位、清 PENDSV/PENDST，
 *         最后写 SCB->VTOR = IAP_APP_START，并用 DSB/ISB 保证对后续取指生效。
 *         漏任一步，APP 都可能带着旧挂起中断起来、或按旧向量表取中断入口。
 */
static void Boot_PrepareJump(void)
{
    uint32_t i;  /* NVIC 使能/挂起寄存器组下标，F407 共 8 组 32 位 ICER/ICPR */

    __disable_irq();

    SysTick->CTRL = 0U;
    SysTick->LOAD = 0U;
    SysTick->VAL  = 0U;

    Boot_Usart_Deinit();

    for (i = 0U; i < 8U; i++)
    {
        NVIC->ICER[i] = 0xFFFFFFFFUL;
        NVIC->ICPR[i] = 0xFFFFFFFFUL;
    }

    SCB->ICSR = SCB_ICSR_PENDSVCLR_Msk | SCB_ICSR_PENDSTCLR_Msk;

    SCB->VTOR = IAP_APP_START;
    __DSB();
    __ISB();
}

/* 独立汇编跳板（boot_jump.s）：设 MSP、清 PRIMASK/BASEPRI/FAULTMASK、BX 到 APP */
extern void Boot_JumpToApp(uint32_t app_sp, uint32_t app_reset);

static void Boot_Maintenance(Iap_Meta_Record_t *meta, const char *why);

/**
 * @brief  校验运行区镜像并跳转 APP。
 *
 * @param[in]  meta       元数据；NULL 表示兼容路径（只校验向量表）。
 * @param[in]  check_sha  1 = 连同 SHA-256 复核；0 = 只核向量与长度。
 * @param[out] reason     失败原因（静态字符串），可为 NULL。
 * @return 0 未跳转（校验失败 / KEY0 按住 / 跳板意外返回）；跳转成功不返回。
 * @note   成功后不返回：本函数以 Boot_JumpToApp() 结束。
 */
static uint8_t Boot_TryStartApp(const Iap_Meta_Record_t *meta, uint8_t check_sha, const char **reason)
{
    uint32_t app_sp;
    uint32_t app_reset;
    const char *local_reason = "未校验";

    if (reason == 0)
    {
        reason = &local_reason;
    }

    /* KEY0 按住 = 人为要求停在 Boot，不跳 */
    if (Boot_Key0_IsDown() != 0U)
    {
        *reason = "KEY0 按住，停在引导程序";
        return 0U;
    }

    if (meta == 0)
    {
        if (Boot_Iap_CheckVectors(IAP_APP_START, 0U, reason) != BOOT_IAP_OK)
        {
            return 0U;
        }
    }
    else
    {
        if (Boot_Iap_VerifyApp(meta, check_sha, reason) != BOOT_IAP_OK)
        {
            return 0U;
        }
    }

    app_sp    = *(volatile const uint32_t *)(IAP_APP_START);
    app_reset = *(volatile const uint32_t *)(IAP_APP_START + 4U);

    printf("引导程序：运行区校验通过，栈顶=0x%08X 入口=0x%08X，开始跳转\r\n",
           (unsigned int)app_sp, (unsigned int)app_reset);
    Boot_Usart_Flush();
    Boot_PrepareJump();
    Boot_JumpToApp(app_sp, app_reset);

    /* 正常不会到这里：汇编跳板不返回 */
    *reason = "跳转后意外返回";
    return 0U;
}

/**
 * @brief  维护状态：禁止跳转、电机 SafeOff 常驻、按键可手动重试安装。
 *
 * @param[in,out]  meta  元数据，可为 NULL；成功安装后会写入最新内容。
 * @param[in]      why   进入维护的原因（静态字符串）。
 * @note   死循环，不返回；每 5 s 打一行心跳，KEY0 按下沿触发一次重试安装。
 */
static void Boot_Maintenance(Iap_Meta_Record_t *meta, const char *why)
{
    uint8_t              was_down = Boot_Key0_IsDown();
    uint32_t             heartbeat = 0U;
    uint8_t              down;
    const char          *reason = "未校验";
    Iap_Meta_Status_t    mst;

    if ((meta != 0) && (meta->state != (uint8_t)IAP_META_STATE_MAINT))
    {
        meta->state    = (uint8_t)IAP_META_STATE_MAINT;
        meta->progress = 0U;
        mst = Iap_Meta_Save(meta);
        if (mst != IAP_META_OK)
        {
            printf("引导程序：维护状态写入失败 code=%u\r\n", (unsigned int)mst);
        }
    }

    printf("引导程序：进入维护状态（%s）\r\n", (why != 0) ? why : "无可信镜像");
    printf("引导程序：维护期间禁止跳转，电机保持 SafeOff；KEY0 按下可重试安装候选镜像\r\n");

    for (;;)
    {
        Boot_MotorSafeOff();
        Boot_DelayMs(BOOT_POLL_MS);

        down = Boot_Key0_IsDown();
        if ((down != 0U) && (was_down == 0U))
        {
            printf("引导程序：维护中检测到 KEY0，重试安装\r\n");
            if ((meta != 0) && (Boot_Iap_ValidateCandidate(meta, &reason) == BOOT_IAP_OK))
            {
                if (Boot_Iap_Install(meta, &reason) == BOOT_IAP_OK)
                {
                    printf("引导程序：重试安装成功\r\n");
                    if (Boot_TryStartApp(meta, 1U, &reason) == 0U)
                    {
                        printf("引导程序：安装成功但运行区校验失败（%s），继续维护\r\n", reason);
                    }
                }
                else
                {
                    printf("引导程序：重试安装失败（%s）\r\n", reason);
                }
            }
            else if (meta == 0)
            {
                printf("引导程序：无元数据，无法重试安装\r\n");
            }
            else
            {
                printf("引导程序：候选镜像仍不可用（%s）\r\n", reason);
            }
        }
        was_down = down;

        heartbeat += BOOT_POLL_MS;
        if (heartbeat >= BOOT_MAINT_HEARTBEAT_MS)
        {
            heartbeat = 0U;
            printf("引导程序：维护中心跳，STBY=低，等待人工处理\r\n");
        }
    }
}

/**
 * @brief  升级流程：校验候选 → 安装 → 复核启动，失败进维护。
 *
 * @param[in,out]  meta  当前元数据，安装过程会就地更新 state/progress。
 * @note   返回只发生在“KEY0 按住要求停在 Boot”这一种情况；
 *         安装全程电机保持 SafeOff，候选被拒时降级为只核向量启动旧镜像。
 */
static void Boot_RunUpgrade(Iap_Meta_Record_t *meta)
{
    const char       *reason = "未校验";
    Boot_Iap_Status_t ist;
    Iap_Meta_Status_t mst;

    printf("引导程序：发现升级请求（state=%s），先校验候选镜像\r\n",
           Iap_Meta_StateName(meta->state));

    /* 安装与等待期间电机保持关闭：即便上一轮 APP 正在动，进 Boot 就已经断了 STBY */
    Boot_MotorSafeOff();

    ist = Boot_Iap_ValidateCandidate(meta, &reason);
    if (ist != BOOT_IAP_OK)
    {
        printf("引导程序：候选镜像被拒绝（%s），不安装\r\n", reason);
        meta->state    = (uint8_t)IAP_META_STATE_REJECTED;
        meta->progress = 0U;
        mst = Iap_Meta_Save(meta);
        if (mst != IAP_META_OK)
        {
            printf("引导程序：拒绝状态写入失败 code=%u\r\n", (unsigned int)mst);
        }

        printf("引导程序：按已装镜像启动（不做 SHA 复核，避免候选被拒后连旧镜像也起不来）\r\n");
        if (Boot_TryStartApp(meta, 0U, &reason) != 0U)
        {
            return;
        }
        Boot_Maintenance(meta, "候选被拒且已装镜像不可用");
        return;
    }

    printf("引导程序：候选镜像有效 len=%u SHA-256=", (unsigned int)meta->image_len);
    Boot_PrintSha(meta->sha256);

    /* 槽位不足时先整理日志，避免安装途中撞到整扇区擦除的长闭锁 */
    if (Iap_Meta_FreeSlots() < BOOT_META_SLOTS_NEEDED)
    {
        printf("引导程序：元数据槽位不足，先整理日志\r\n");
        mst = Iap_Meta_Compact();
        if (mst != IAP_META_OK)
        {
            printf("引导程序：日志整理失败 code=%u，继续安装\r\n", (unsigned int)mst);
        }
    }

    ist = Boot_Iap_Install(meta, &reason);
    if (ist == BOOT_IAP_OK)
    {
        printf("引导程序：安装完成，运行区回读与 SHA-256 一致，state=%s\r\n",
               Iap_Meta_StateName(meta->state));
    }
    else
    {
        printf("引导程序：安装未完成（%s），state=%s progress=%u\r\n",
               reason, Iap_Meta_StateName(meta->state), (unsigned int)meta->progress);
    }

    /* KEY0 按住：留在 Boot 观察，方便串口看完整个安装过程 */
    if (Boot_Key0_IsDown() != 0U)
    {
        printf("引导程序：KEY0 按住，停在引导程序\r\n");
        return;
    }

    /* 安装成功必须连 SHA 一起核对；安装失败时退一步只核向量，能起旧镜像就起 */
    if (Boot_TryStartApp(meta, (ist == BOOT_IAP_OK) ? 1U : 0U, &reason) != 0U)
    {
        return;
    }

    Boot_Maintenance(meta, "安装/启动校验失败");
}

/**
 * @brief  Boot 入口：安全态 → 读元数据 → 分流到安装 / 启动 / 维护。
 *
 * @return 0 = 未跳转退出（KEY0 按住或校验失败后的返回）；跳 APP、进维护态均不返回。
 * @note   分流规则：
 *         - 元数据无效 → 兼容路径，只校验向量表就跳（老固件没有元数据也能起来）
 *         - PENDING / INSTALLING / FAILED → Boot_RunUpgrade()，续装或新装
 *         - MAINT → 直接进维护态，不再尝试跳转
 *         - REJECTED / INSTALLED → 校验运行区后启动，失败落维护态
 *         末尾的死循环只服务“KEY0 按住停在 Boot”这一种情况。
 *         任何分支在跳转前都不放开电机，全程保持 SafeOff。
 */
int main(void)
{
    Iap_Meta_Record_t meta;
    Iap_Meta_Status_t mst;
    const char       *reason = "未校验";
    uint8_t           held_reported = 0U;  /* KEY0 按住提示是否已打印，避免 50ms 轮询里重复刷同一行 */

    Boot_SafeGpio_Init();
    Boot_KeyInput_Init();
    Boot_Timing_Init();
    Boot_Usart_Init(BOOT_USART_BAUDRATE);
    Boot_Iap_SetLogger(Boot_Log);

    printf("\r\n引导程序 %s %s（%s）\r\n", BOOT_FW_NAME, BOOT_FW_VERSION, BOOT_FW_STAGE);
    printf("引导程序：Boot 0x%08X-0x%08X 元数据 0x%08X-0x%08X\r\n",
           (unsigned int)IAP_BOOT_START, (unsigned int)(IAP_BOOT_START + IAP_BOOT_SIZE - 1U),
           (unsigned int)IAP_META_START, (unsigned int)(IAP_META_START + IAP_META_SIZE - 1U));
    printf("引导程序：APP  0x%08X-0x%08X 候选 0x%08X-0x%08X（上限 %u 字节）\r\n",
           (unsigned int)IAP_APP_START, (unsigned int)(IAP_APP_END - 1U),
           (unsigned int)IAP_CAND_START, (unsigned int)(IAP_CAND_END - 1U),
           (unsigned int)IAP_IMAGE_MAX_LEN);

    mst = Iap_Meta_Load(&meta);
    Boot_PrintMeta(mst, &meta);

    if (mst != IAP_META_OK)
    {
        /* 兼容路径：S4 为空（首次烧写 / 调试直接烧 APP）。只校验向量，不写元数据 */
        printf("引导程序：按住 KEY0（PE4）留在引导程序，松开后跳转 APP\r\n");
        if ((Boot_Key0_IsDown() == 0U) && (Boot_TryStartApp(0, 0U, &reason) != 0U))
        {
            return 0;
        }
        printf("引导程序：兼容路径未启动（%s）\r\n", reason);
    }
    else
    {
        switch (meta.state)
        {
        case IAP_META_STATE_PENDING:
        case IAP_META_STATE_INSTALLING:
        case IAP_META_STATE_FAILED:
            Boot_RunUpgrade(&meta);
            break;

        case IAP_META_STATE_MAINT:
            Boot_Maintenance(&meta, "元数据记录为维护态");
            break;

        case IAP_META_STATE_REJECTED:
            printf("引导程序：候选曾被拒绝（state=REJECTED），按已装镜像启动\r\n");
            if (Boot_TryStartApp(&meta, 0U, &reason) != 0U)
            {
                return 0;
            }
            Boot_Maintenance(&meta, "候选被拒且已装镜像不可用");
            break;

        case IAP_META_STATE_INSTALLED:
        case IAP_META_STATE_IDLE:
        default:
            printf("引导程序：无升级请求，按已装镜像启动\r\n");
            if (Boot_TryStartApp(&meta,
                                 ((meta.flags & IAP_META_FLAG_VERIFY_ON_BOOT) != 0U) ? 1U : 0U,
                                 &reason) != 0U)
            {
                return 0;
            }
            Boot_Maintenance(&meta, "已装镜像校验失败");
            break;
        }
    }

    /* 走到这里只剩两种情况：KEY0 被按住，或校验失败已进维护（不返回）。
     * 留在 Boot 轮询 KEY0，松开后按当前元数据重试。 */
    for (;;)
    {
        Boot_MotorSafeOff();
        if (Boot_Key0_IsDown() != 0U)
        {
            if (held_reported == 0U)
            {
                printf("引导程序：KEY0 仍按住，继续等待\r\n");
                held_reported = 1U;
            }
        }
        else
        {
            held_reported = 0U;
            mst = Iap_Meta_Load(&meta);
            if (mst != IAP_META_OK)
            {
                if (Boot_TryStartApp(0, 0U, &reason) != 0U)
                {
                    return 0;
                }
                printf("引导程序：兼容路径未启动（%s）\r\n", reason);
            }
            else if (Boot_TryStartApp(&meta, 0U, &reason) != 0U)
            {
                return 0;
            }
            else
            {
                printf("引导程序：运行区不可用（%s），继续等待\r\n", reason);
            }
        }
        Boot_DelayMs(BOOT_POLL_MS);
    }
}

/************************ (C) COPYRIGHT *****END OF FILE****/

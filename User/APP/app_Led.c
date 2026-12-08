/**
  ******************************************************************************
  * @file    app_Led.c
  * @brief   双灯应用任务实现（红 500 ms / 绿 200 ms）
  * @author  DSH
  * @date    2026-12-08
  *
  * 行为：
  *   1) App_Led_Create() 依次创建红、绿两个任务，逐项检查 xTaskCreate 返回值，
  *      两项都 pdPASS 才返回 pdPASS；失败时保留返回码与已建句柄供诊断。
  *   2) 两个任务都是无限循环：进入时取一次 tick 作为各自基准，先 vTaskDelayUntil
  *      阻塞到第一个周期再动作；周期等待永远在临界区之外。
  *   3) 每次动作 = 关另一颗灯 + 翻转自身，两步整体放在
  *      taskENTER_CRITICAL()/taskEXIT_CRITICAL() 之间（短临界区，只含 GPIO 写）。
  *      Toggle 由 Led1_Toggle / Led2_Toggle 读回自身引脚输入寄存器（IDR）后翻转，
  *      不保存任务私有灯态；两个任务分别操作 PF9 / PF10 两个独立引脚。
  *
  * 本模块不做的事：不初始化 GPIO（App_Bsp_Init）、不启动调度器（main）、
  * 不打印、不忙等、不读写其他模块的状态。
  ******************************************************************************
  */

#include "app_Led.h"
#include "app_Bsp.h"    /* 只为读 APP_TIMING_TEST_ENABLE（隔离测试开关唯一定义在 app_Bsp.h） */

#include "Led1.h"
#include "Led2.h"
#include "app_Wdg.h"

/* Led1 = DS0 红灯 PF9（低电平点亮）
 * Led2 = DS1 绿灯 PF10（低电平点亮）
 * 任务名只用 ASCII，避免 AC5 的 #870-D 多字节字符告警。 */
#define APP_LED_RED_TASK_NAME       "RED"
#define APP_LED_GREEN_TASK_NAME     "GRN"

/* 可观察量（声明见 app_Led.h） -------------------------------------------- */
TaskHandle_t      g_app_led_red_task          = NULL;  /* 红任务句柄（Keil Watch 可看任务状态；NULL = 未创建） */
TaskHandle_t      g_app_led_green_task        = NULL;  /* 绿任务句柄（同上，两个任务共享同一优先级） */

volatile int32_t  g_app_led_red_create_ret    = 0;  /* 红任务 xTaskCreate 返回码快照：0 = pdPASS，其余为错误码 */
volatile int32_t  g_app_led_green_create_ret  = 0;  /* 绿任务 xTaskCreate 返回码快照：0 = pdPASS，其余为错误码 */

volatile uint32_t g_app_led_red_count         = 0U;  /* 红任务已执行的周期数：每 500 ms 加 1，用于观察任务是否在跑 */
volatile uint32_t g_app_led_green_count       = 0U;  /* 绿任务已执行的周期数：每 200 ms 加 1，用于观察任务是否在跑 */

/* 隔离测试观测量（T024/V1，声明见 app_Led.h） -----------------------------
 * 只在测试任务里更新；正常配置下保持初值，不影响任何业务逻辑。 */
volatile uint32_t g_app_led_timing_tick_delta     = 0U;           /* 最近一次相邻唤醒的 tick 差 */
volatile uint32_t g_app_led_timing_tick_delta_min = 0xFFFFFFFFUL; /* 差值最小值（初值取最大，便于取真实最低） */
volatile uint32_t g_app_led_timing_tick_delta_max = 0U;           /* 差值最大值 */

/* 任务 -------------------------------------------------------------------- */

/**
  * @brief  红灯任务：按固定周期翻转红灯，作为系统心跳指示。
  *  
  * @param[in] pvParameters  FreeRTOS 传入的任务参数，未使用
  *   
  * @retval 无（任务不返回）
  */
static void App_LedRedTask(void *pvParameters)
{
    TickType_t last_wake;  /* 红灯任务的周期基准 tick，vTaskDelayUntil 用它做绝对定时（不累积误差） */

    (void)pvParameters;

    last_wake = xTaskGetTickCount();        /* 首次运行取 tick 建立本任务基准 */

    for (;;)
    {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_LED_RED_PERIOD_MS));

        App_Wdg_CheckIn(APP_WDG_ID_LED_RED);

        taskENTER_CRITICAL();               /* 关另一灯 + 翻转自身：短临界区 */
        Led2_Off();
        Led1_Toggle();
        taskEXIT_CRITICAL();

        g_app_led_red_count++;
    }
}

/**
  * @brief  绿灯任务：按固定周期翻转绿灯，指示调度器运行中。
  *  
  * @param[in] pvParameters  FreeRTOS 传入的任务参数，未使用
  *   
  * @retval 无（任务不返回）
  */
static void App_LedGreenTask(void *pvParameters)
{
    TickType_t last_wake;  /* 绿灯任务的周期基准 tick，与红灯任务各用各的，互不干扰 */

    (void)pvParameters;

    last_wake = xTaskGetTickCount();        /* 首次运行取 tick 建立本任务基准 */

    for (;;)
    {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_LED_GREEN_PERIOD_MS));

        App_Wdg_CheckIn(APP_WDG_ID_LED_GREEN);

        taskENTER_CRITICAL();               /* 关另一灯 + 翻转自身：短临界区 */
        Led1_Off();
        Led2_Toggle();
        taskEXIT_CRITICAL();

        g_app_led_green_count++;
    }
}

/* 公开接口 ---------------------------------------------------------------- */

/**
  * @brief  创建红、绿两个心跳任务；任一创建失败即返回错误。
  *  
  *   
  * @retval  pdPASS = 两个任务都创建成功；pdFAIL = 至少一个失败（返回码另存于 g_app_led_*_create_ret）。
  */
BaseType_t App_Led_Create(void)
{
    BaseType_t ret;  /* xTaskCreate 的返回码，同时写进 g_app_led_red_create_ret 供观察 */

    ret = xTaskCreate(App_LedRedTask,
                      APP_LED_RED_TASK_NAME,
                      (configSTACK_DEPTH_TYPE)APP_LED_TASK_STACK_WORDS,
                      NULL,
                      (UBaseType_t)APP_LED_TASK_PRIORITY,
                      &g_app_led_red_task);
    g_app_led_red_create_ret = (int32_t)ret;

    if (ret != pdPASS)
    {
        /* 红任务没建起来：保留返回码，调用方负责记录故障并决定不启动调度器 */
        return ret;
    }

    ret = xTaskCreate(App_LedGreenTask,
                      APP_LED_GREEN_TASK_NAME,
                      (configSTACK_DEPTH_TYPE)APP_LED_TASK_STACK_WORDS,
                      NULL,
                      (UBaseType_t)APP_LED_TASK_PRIORITY,
                      &g_app_led_green_task);
    g_app_led_green_create_ret = (int32_t)ret;

    if (ret != pdPASS)
    {
        /* 绿任务没建起来：红任务句柄保留作证据，但调度器不会启动，不会有任务运行 */
        return ret;
    }

    return pdPASS;
}

/* 隔离测试任务（T024/V1） ---------------------------------------------------- */

#if (APP_TIMING_TEST_ENABLE != 0)
/* 本段只在隔离配置下编译：正常配置连任务体都不进镜像，原双灯行为完全不变。
 * 隔离配置下 App_Led_Create() 不会被 APP.c 调用，只调用本段的 App_Led_TimingTestCreate()。 */

/**
  * @brief  隔离测试任务：每 10 ms 唤醒一次，只翻转一次 PF9（DS0 红灯）。
  *
  * 定拍：vTaskDelayUntil() + pdMS_TO_TICKS(APP_LED_TIMING_TEST_PERIOD_MS)，
  *       1000 Hz tick 下正好 10 tick；绝对时间表，误差不累积。
  *       不用 DWT 忙等、不用硬件定时器/PWM 输出、不调整时钟与 SysTick。
  *       阻塞等待在临界区之外，临界区只包一次 Led1_Toggle()。
  * 动作：每次唤醒 = 一次 Led1_Toggle()。PF9 低电平点亮，因此 10 ms 亮 / 10 ms 灭，
  *       同极性边沿间隔 20 ms ≈ 50 Hz，占空比 50%。不写 PF10、不碰电机相关引脚。
  * 观测：复用 g_app_led_red_count 记录动作次数；另把相邻两次唤醒的 tick 差写进
  *       阶段 8 把周期临时改成 1000 ms（见下面的 APP_LED_TIMING_TEST_DELAY_TICKS），
 *       用来直接量出「tick 计数 ↔ 真实时间」的比例：周期只与 tick 有关，
 *       若 1000 tick 的真实时长不是 1 s，比例就是 tick 被拖慢的倍数。
 *
 *       g_app_led_timing_tick_delta(_min/_max)，只供 Keil Watch / 调试器读取，
  *       不打印、不建观察任务、不引入新的日志或通信。
  * 优先级/栈：沿用 APP_LED_TASK_PRIORITY(1) 与 APP_LED_TASK_STACK_WORDS(256)，不提高。
  *
  * @param[in] pvParameters  FreeRTOS 传入的任务参数，未使用
  *
  * @retval 无（任务不返回）
  */
#if (APP_TIMING_TEST_ENABLE == 8)
/* 阶段 8：故意把定拍周期放到 1000 ms。tick 正常时整周期应 ≈2.000 s（高低各 1 s）；
 * 若 tick 被拉慢，实测会按同一比例变长，比例 = 实测 / 2.000 s。 */
#define APP_LED_TIMING_TEST_DELAY_TICKS   pdMS_TO_TICKS(1000U)
#else
#define APP_LED_TIMING_TEST_DELAY_TICKS   pdMS_TO_TICKS(APP_LED_TIMING_TEST_PERIOD_MS)
#endif

/**
 * @brief 定时精度测试任务：比对 TIM14 中断计数与系统滴答。
 *
 * @param[in]  pvParameters  未使用，固定传 NULL
 * @return 无（任务不返回）
 * @note 仅 APP_TIMING_TEST_ENABLE 打开时创建；用 vTaskDelayUntil 保持绝对节拍。
 */
static void App_LedTimingTestTask(void *pvParameters)
{
    TickType_t last_wake;  /* 周期基准：vTaskDelayUntil 的绝对时间表，不累积误差 */
    TickType_t last_tick;  /* 上一次唤醒时的 tick，仅用于旁路观测 */
    TickType_t now_tick;   /* 本次唤醒后的 tick */
    uint32_t   delta;      /* 相邻两次唤醒的 tick 差（1000 Hz 下正常为 10） */

    (void)pvParameters;

    last_wake = xTaskGetTickCount();
    last_tick = last_wake;

    for (;;)
    {
        vTaskDelayUntil(&last_wake, APP_LED_TIMING_TEST_DELAY_TICKS);

        taskENTER_CRITICAL();       /* 短临界区：一次 GPIO 读改写；等待已在上一行返回 */
        Led1_Toggle();
        taskEXIT_CRITICAL();

        g_app_led_red_count++;      /* 复用红灯动作计数：Watch 里确认它按 10 ms 在跑 */

        now_tick  = xTaskGetTickCount();
        delta     = (uint32_t)(now_tick - last_tick);
        last_tick = now_tick;

        g_app_led_timing_tick_delta = delta;
        if (delta < g_app_led_timing_tick_delta_min)
        {
            g_app_led_timing_tick_delta_min = delta;
        }
        if (delta > g_app_led_timing_tick_delta_max)
        {
            g_app_led_timing_tick_delta_max = delta;
        }
    }
}

/**
  * @brief  创建隔离测试用的单 GPIO 翻转任务（声明见 app_Led.h）。
  *
  * @note   只建这一个用户任务；g_app_led_green_task 保持 NULL（App_Bsp_Init 已把
  *         PF10 配置为推挽输出并钉在灭电平，之后没有任务再写它）。
  *         调度器启动后由内核自动创建 Idle 任务；FreeRTOSConfig 里 configUSE_TIMERS=0，
  *         不存在软件定时器任务。
  *
  *
  * @retval pdPASS = 创建成功；其余为 xTaskCreate 错误码（另存 g_app_led_red_create_ret）
  */
BaseType_t App_Led_TimingTestCreate(void)
{
    BaseType_t ret;  /* xTaskCreate 返回码，同时写进 g_app_led_red_create_ret 供观察 */

    g_app_led_timing_tick_delta     = 0U;
    g_app_led_timing_tick_delta_min = 0xFFFFFFFFUL;
    g_app_led_timing_tick_delta_max = 0U;

    ret = xTaskCreate(App_LedTimingTestTask,
                      APP_LED_TIMING_TEST_TASK_NAME,
                      (configSTACK_DEPTH_TYPE)APP_LED_TASK_STACK_WORDS,
                      NULL,
                      (UBaseType_t)APP_LED_TASK_PRIORITY,
                      &g_app_led_red_task);
    g_app_led_red_create_ret = (int32_t)ret;

    return ret;
}
#endif /* APP_TIMING_TEST_ENABLE != 0 */

/* 阶段 3：TIM14 更新中断硬件定拍（T024） ---------------------------------------
 * 为什么换中断：阶段 2 实测 GUI 任务（优先级 3）把优先级 1 的翻转任务拖到最长 36.6 ms，
 * 迟到 +26.6 ms。任务定拍的精度取决于"何时被调度"，而中断只取决于中断延迟（微秒级），
 * 与 GUI 重绘、FSMC 阻塞写这些长循环无关。本段不改时钟、不改 SysTick、不改任务优先级，
 * 也不改阶段 1/2 的任何代码，只加一条并行的硬件定拍路径。 */
#if (APP_TIMING_TEST_ENABLE == 3)

#include "stm32f4xx_rcc.h"   /* RCC_APB1PeriphClockCmd */
#include "stm32f4xx_tim.h"   /* TIM_TimeBaseInit / TIM_ITConfig / TIM_GetITStatus */
#include "misc.h"            /* NVIC_Init */
#include "Dwt.h"             /* Dwt_GetCycles / Dwt_CyclesToUs */

/* 84 MHz 定时器时钟（APB1 = 42 MHz，定时器时钟 ×2）：
 * 84 000 000 / (8399 + 1) = 10 000 Hz；10 000 / (99 + 1) = 100 Hz = 10 ms。 */
#define APP_LED_IRQ_TIM                 TIM14
#define APP_LED_IRQ_TIM_IRQn            TIM8_TRG_COM_TIM14_IRQn   /* F4 的 TIM14 与 TIM8 共用入口 */
#define APP_LED_IRQ_PSC                 8399U
#define APP_LED_IRQ_ARR                 99U
#define APP_LED_IRQ_NVIC_PRIORITY       5U      /* = configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY */

/* 观测量（声明见 app_Led.h）。只由中断写，32 位对齐，读侧撕裂也只是一次显示误差。 */
volatile uint32_t g_app_led_irq_period_us     = 0U;          /**< 最近一次 TIM14 中断周期（us），DWT 实测 */
volatile uint32_t g_app_led_irq_period_min_us = 0xFFFFFFFFUL;/**< 中断周期最小值（us），初值 0xFFFFFFFF 表示尚无样本 */
volatile uint32_t g_app_led_irq_period_max_us = 0U;          /**< 中断周期最大值（us） */
volatile uint32_t g_app_led_irq_count         = 0U;          /**< TIM14 更新中断累计次数 */

static uint32_t s_irq_cycles_last = 0U;   /* 上一次中断的 DWT 周期数，0 = 还没有基准 */

/**
  * @brief  TIM14 更新中断：翻转 PF9（DS0 红灯），并用 DWT 周期差记录实际周期。
  *
  *   不调用任何 FreeRTOS API（不 FromISR、不给信号量、不打印），因此不受内核临界区
  *   语义约束；只受中断延迟影响。PF9 低电平点亮，所以每 10 ms 一次中断 = 10 ms 亮 /
  *   10 ms 灭 = 同极性边沿 20 ms ≈ 50 Hz、占空比 50%
  *   ——与阶段 1/2 的波形判据完全一致，便于直接对比。
  *
  */
void TIM8_TRG_COM_TIM14_IRQHandler(void)
{
    uint32_t now_cycles;
    uint32_t period_us;

    if (TIM_GetITStatus(APP_LED_IRQ_TIM, TIM_IT_Update) == RESET)
    {
        return;
    }
    TIM_ClearITPendingBit(APP_LED_IRQ_TIM, TIM_IT_Update);

    Led1_Toggle();                 /* PF9：读 IDR 后写反相电平，单条短 GPIO 操作 */
    g_app_led_red_count++;         /* 复用红灯动作计数：屏显与 Watch 都看它 */
    g_app_led_irq_count++;

    now_cycles = Dwt_GetCycles();
    if (s_irq_cycles_last != 0U)   /* 第一次只建立基准，不产生样本 */
    {
        period_us = Dwt_CyclesToUs(now_cycles - s_irq_cycles_last);
        g_app_led_irq_period_us = period_us;
        if (period_us < g_app_led_irq_period_min_us)
        {
            g_app_led_irq_period_min_us = period_us;
        }
        if (period_us > g_app_led_irq_period_max_us)
        {
            g_app_led_irq_period_max_us = period_us;
        }
    }
    s_irq_cycles_last = now_cycles;
}

/**
 * @brief  启动 TIM14 定时测试中断
 *
 */
void App_Led_TimingIrqStart(void)
{
    TIM_TimeBaseInitTypeDef tim;
    NVIC_InitTypeDef        nvic;

    g_app_led_irq_period_us     = 0U;
    g_app_led_irq_period_min_us = 0xFFFFFFFFUL;
    g_app_led_irq_period_max_us = 0U;
    g_app_led_irq_count         = 0U;
    s_irq_cycles_last           = 0U;

    /* 中断里要用 DWT 算周期：阶段 3 的 App_Lvgl_Init() 已做过 Dwt_Init()，
     * 这里再兜一次底（Dwt_Init 会清零计数器，所以只在未就绪时调用）。 */
    if (Dwt_IsReady() == 0U)
    {
        Dwt_Init();
    }

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM14, ENABLE);

    TIM_TimeBaseStructInit(&tim);
    tim.TIM_Prescaler     = APP_LED_IRQ_PSC;
    tim.TIM_CounterMode   = TIM_CounterMode_Up;
    tim.TIM_Period        = APP_LED_IRQ_ARR;
    tim.TIM_ClockDivision = TIM_CKD_DIV1;
    tim.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(APP_LED_IRQ_TIM, &tim);

    TIM_ClearFlag(APP_LED_IRQ_TIM, TIM_FLAG_Update);
    TIM_ITConfig(APP_LED_IRQ_TIM, TIM_IT_Update, ENABLE);

    nvic.NVIC_IRQChannel                   = APP_LED_IRQ_TIM_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = APP_LED_IRQ_NVIC_PRIORITY;
    nvic.NVIC_IRQChannelSubPriority        = 0U;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    TIM_Cmd(APP_LED_IRQ_TIM, ENABLE);
}

#endif /* APP_TIMING_TEST_ENABLE == 3 */

/************************ (C) COPYRIGHT *****END OF FILE****/

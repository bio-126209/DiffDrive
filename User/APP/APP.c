/**
  ******************************************************************************
  * @file    APP.c
  * @brief   应用层编排：调用各 app_xxx 模块，自身不含外设细节与任务本体
  * @author  DSH
  * @date    2026-12-08
  *
  * 本文件只做三件事：
  *   App_Init()             -> app_Bsp：板级初始化（电机停 + 两灯灭，测试轮另配四键）
  *                             app_Lvgl / app_LcdTest：屏幕初始化（USART1 就绪后、调度前；二者互斥）
  *                             app_Imu：USART6 循环 DMA 接收 + 协议解析器（调度前，中断随即开始收数）
 *   App_CreateTasks()      -> app_Led / app_MotorCtrl / app_Lvgl / app_Imu：创建全部应用任务，全成功才 pdPASS
  *   App_SchedulerExited()  -> app_Tasks：调度器意外返回时记录故障并停机
  *
  * 新增模块时，只在本文件的 App_CreateTasks() 里
  * 追加一次"创建 + 失败即记录并返回"，不改 main，也不改其他模块。
  *
  * 注意：这里不出现 lv_*、不出现 GPIO 寄存器、不出现 delay/delay_ms。
  ******************************************************************************
  */

#include "APP.h"

#include <stdio.h>
#include <stdarg.h>
#include "app_Log.h"

#include "app_Bsp.h"
#include "app_Led.h"
#include "app_Tasks.h"
#include "app_Wdg.h"
#include "app_version.h"

#if (APP_BSP_MOTOR_ENABLE != 0)
#include "app_MotorCtrl.h"
#endif

/* 屏幕自检开关 APP_LCD_TEST_ENABLE 由 app_LcdTest.h 定义默认值，所以该头文件必须
   无条件包含：若把它放进 "#if (APP_LCD_TEST_ENABLE != 0)" 里，预处理时宏尚未定义
   （按 0 处理），整段会被裁掉，LCD 初始化与任务都不会进入镜像（T017-R01）。
   本头文件只含声明与宏，不引入 FSMC/GPIO 依赖；宏为 0 时下方调用点整段不编译。 */
#include "app_LcdTest.h"

/* LVGL 移植层：APP_LVGL_ENABLE 已在 APP.h 定义，所以这里可以安全地按开关包含。
   宏为 0 时既不引入 lvgl.h，也不产生任何调用点（不会重演 T017-R01）。 */
#if (APP_LVGL_ENABLE != 0)
#include "app_Lvgl.h"
#endif

/* IMU 模块：APP_IMU_ENABLE 已在 APP.h 定义，可安全条件包含。
   宏为 0 时既不引入 Usart6.h / Imu.h，也不产生任何调用点。 */
#if (APP_IMU_ENABLE != 0)
#include "app_Imu.h"
#endif

/* ESP-01S 联网模块：APP_NET_ENABLE 已在 APP.h 定义，可安全条件包含。
   宏为 0 时既不引入 Usart3.h / ESP01S.h，也不产生任何调用点。 */
#if (APP_NET_ENABLE != 0)
#include "app_Net.h"
#endif

/* v2 遥测模块：APP_TELEMETRY_ENABLE 已在 APP.h 定义，可安全条件包含。
   宏为 0 时不引入 app_Telemetry.h，也不碰 DHT11 与遥测任务。 */
#if (APP_TELEMETRY_ENABLE != 0)
#include "app_Telemetry.h"
#endif
#if (APP_TIMING_TEST_ENABLE == 14)
#include "app_Dht.h"          /* 阶段14：只有屏幕 + DHT11 的最小系统 */
#endif

#if ((APP_TIMING_TEST_ENABLE == 14) && (APP_MIN_ADD_MOTOR != 0))
/* 阶段14 逐项加任务：加电机时才需要驱动与四个按键的头文件（App_Bsp_Init 在这些
   阶段只做 Motor_SafeOff，不初始化按键，所以这里自己补） */
#include "Motor.h"
#include "Key0.h"
#include "Key1.h"
#include "Key2.h"
#include "KeyUp.h"
#endif

/* GNSS 模块：APP_GNSS_ENABLE 已在 APP.h 定义，可安全条件包含。
   宏为 0 时不引入 app_Gnss.h / Gnss.h / Uart5.h，也不产生任何 UART5 调用点。 */
#if (APP_GNSS_ENABLE != 0)
#include "app_Gnss.h"
#endif

/* 上位机链路模块（USART2 + 运动协议 V1）：LINK_ENABLE 在 app_LinkCfg.h 定义。
   宏为 0 时不引入 Usart2.h / app_Link.h，也不产生任何 USART2 调用点；
   app_MotorCtrl.c 里的链路钩子同样被 LINK_ENABLE 关掉。 */
#include "app_Link.h"
#if (LINK_ENABLE != 0)
#include "Usart2.h"
#endif

/* 板载 SPI NOR（U8，丝印 25Q128）：SPI1 = PB3(SCK)/PB4(MISO)/PB5(MOSI)，片选 PB14。
   驱动对型号只认容量字节，NM25Q128 / BY25Q128 / GD25Q128 等兼容品可直接用。 */
#include "w25q128.h"

/* ======================== 串口启动横幅开关 ======================== */

/* T023/V1 C 段：USART1 正常运行时只保留 [NET] 与 [MOTOR] 两类文本，
 * 这里管的是「不属于这两类」的启动横幅（固件版本 / VTOR / 电机参数 / KEY 映射）。
 *   0 = 不打印上述横幅（默认）：采集、联网、遥测、显示与电机闭环全部照常运行；
 *   1 = 恢复 T021 起的启动横幅，用于现场核对链接地址与参数配置。
 * 只影响文本：Usart1_Init / 行锁 / App_Log_Init 无条件执行，与开关无关。
 * Boot 工程不包含本文件，其启动输出不受此开关影响。 */
#ifndef APP_BOOT_LOG_ENABLE
#define APP_BOOT_LOG_ENABLE   0
#endif

/* ============================ 编译期约束 ============================ */

/* T018-R01/P2：app_LcdTest 与 app_Lvgl 都独占同一块 FSMC 屏（自检会整屏写入并切横屏，
 * GUI 仍按 240x320 竖屏刷新），同时启用会创建两个屏幕使用者并相互抢占命令/数据序列。
 * 到这里两个宏都已由各自头文件给出：app_LcdTest.h 无条件包含（见上），
 * APP_LVGL_ENABLE 定义在 APP.h，因此任何配置下本检查都看得到两者。
 * 只拒绝“同时非零”；两个都为 0（完全不碰屏幕）合法；不引入运行时互斥锁。 */
#if ((APP_LCD_TEST_ENABLE != 0) && (APP_LVGL_ENABLE != 0))
#error "APP_LCD_TEST_ENABLE and APP_LVGL_ENABLE must not both be 1: one LCD, two owners"
#endif

/* T022/V1：遥测的所有出站报文都要经 app_Net 的发布槽，下行确认也来自它的接收计数，
 * 关掉网络后遥测没有可用的传输路径。显式拒绝这种组合，避免出现“能编译但永远不会发送”的配置。 */
#if ((APP_TELEMETRY_ENABLE != 0) && (APP_NET_ENABLE == 0))
#error "APP_TELEMETRY_ENABLE requires APP_NET_ENABLE: telemetry publishes through app_Net"
#endif

#include "iap_layout.h"
#include "Usart1.h"
#include "app_Boot.h"          /* T027：读 Boot 留下的 IAP 元数据（只读） */

/* T024/V1 隔离测试：下面的函数会无条件执行 Usart1_Init()、Usart1_LockInit()
 * 与 App_Log_Init()，而测试配置要求不使能 USART1、全程没有串口输出。
 * 因此开关打开时整段（含函数体）一起裁掉，同时避免"静态函数未使用"告警。
 * 开关为 0 时与改造前完全一致。 */
#if (APP_TIMING_TEST_ENABLE == 0)
/**
  * @brief  P1 跳转验证：调度前一次性打印版本与向量表实际地址
  *
  * 只在此处输出一次，不进任务、不循环打印，不影响双灯节奏，也不接管 SysTick。
  * VTOR 用 SCB->VTOR 读回实际值，证明链接地址与 SystemInit 偏移同时生效：
  *   - 正常运行（跳转成功）：0x08020000
  *   - 若仍从 0x08000000 启动：0x08000000，说明链接或偏移没生效
  *
  */
static void App_PrintBootInfo(void)
{
    Usart1_Init(USART1_BAUDRATE);

    /* 日志行互斥（T021 之后补）：IMU(10 Hz)/MOTOR(10 Hz)/NET(2 s)/TLM(1 s) 四个任务
     * 同时 printf 时，fputc 逐个字符写 DR 会把两行切碎成 [N【IMU】在线=1 … 。
     * 这里创建互斥量；此后 printf 以整行为单位发出（fputc 遇 '\n' 才释放）。
     * 必须在调度器启动前创建；USART1_RTOS_LOG_LOCK=0 时是空函数。 */
    Usart1_LockInit();

    /* 日志层：清环形队列。必须在第一条日志之前；
     * 此时日志任务还没建，投递会自动退化为同步直发，启动信息不会丢。 */
    (void)App_Log_Init();

#if (APP_BOOT_LOG_ENABLE != 0)
    App_Log_Printf("\r\n%s %s (%s)\r\n", APP_FW_NAME, APP_FW_VERSION, APP_FW_STAGE);
    App_Log_Printf("app: VTOR = 0x%08X, app region 0x%08X - 0x%08X\r\n",
           (unsigned int)SCB->VTOR,
           (unsigned int)IAP_APP_START,
           (unsigned int)IAP_APP_END);
    /* T027/V1：Boot 安装后留下的元数据（无记录时 state=NONE, len=0） */
    App_Log_Printf("app: meta state=%s len=%u\r\n",
           App_Boot_StateName(), (unsigned int)App_Boot_ImageLen());
#if (APP_BSP_MOTOR_ENABLE != 0)
    App_Log_Printf("app: B-loop PI on, target step %d RPM, range %d..%d RPM, PWM max %d%%, loop %d ms\r\n",
           (int)APP_MOTOR_CTRL_RPM_STEP,
           (int)APP_MOTOR_CTRL_RPM_MIN, (int)APP_MOTOR_CTRL_RPM_MAX,
           (int)APP_MOTOR_CTRL_PWM_MAX_INT,
           (int)APP_MOTOR_CTRL_CTRL_PERIOD_MS);
    App_Log_Printf("app: KEY0=target+%d KEY_UP=target-%d KEY1=stop KEY2=unused, C stays stopped\r\n",
           (int)APP_MOTOR_CTRL_RPM_STEP, (int)APP_MOTOR_CTRL_RPM_STEP);
#else
    App_Log_Printf("app: motor disabled (APP_BSP_MOTOR_ENABLE=%d), led task 500/200 ms\r\n",
           (int)APP_BSP_MOTOR_ENABLE);
#endif
#endif /* APP_BOOT_LOG_ENABLE */
}
#endif /* APP_TIMING_TEST_ENABLE == 0 */

/**
  * @brief  在调度器启动前按开关顺序初始化板级、调试串口、LCD 测试、LVGL、IMU 与网络。
  *  
  *   
  */
void App_Init(void)
{
    /* 板级安全状态：B/C 两路电机停机、红灯 DS0(PF9) 与绿灯 DS1(PF10) 熄灭。
     * 蓝 PWR 由板级电源电路驱动，不受软件控制。 */
    App_Bsp_Init();

    /* T027/V1：只读 Boot 写在 S4 的 IAP 元数据（几毫秒、不碰外设、不打印），
     * 供后面的启动横幅与后续 healthy 上报使用；必须早于任何跳转相关判断。 */
    App_Boot_Init();

    /* ==================== 隔离测试分支（T024/V1）：到此为止 ====================
     * 保留的只有 App_Bsp_Init() 里两件事：电机钉在停机态（Motor_SafeOff：STBY=低、
     * B/C 两路方向与两路 PWM 脚输出低、TIM9 不使能不产生 PWM），以及两灯配置后熄灭。
     * 以下全部不执行，也正是"没有串口输出、没有 DMA、没有外设接收中断"的来源：
     *   App_PrintBootInfo()  → 不使能 USART1、不建日志行锁、不初始化日志层；
     *   屏幕自检 / LVGL     → 不碰 FSMC 与背光、不建 GUI；
     *   IMU(USART6+DMA2_Stream1) → 不开 DMA、不开串口接收中断；
     *   ESP-01S(USART3+DMA1_Stream1) → 不开 DMA、不开串口接收中断；
     *   遥测(DHT11)         → 不配引脚、不生成 boot_id。
     * 系统时钟、SysTick、FreeRTOSConfig、任务优先级都不只是"没改"，而是完全没被这段影响。 */
#if (APP_TIMING_TEST_ENABLE == 0)
    /* 版本与 VTOR 一次性输出（P1 验收用），必须在调度器启动前完成 */
    App_PrintBootInfo();

    /* 屏幕自检初始化（T017/V2）：必须在 App_PrintBootInfo() 之后（USART1 已就绪，
     * 读 ID 失败能打印原因）、vTaskStartScheduler() 之前（不依赖任务与队列）。
     * 内部会确保 Dwt_Init 已做；ID 未知时关背光并置 g_app_lcdtest_ok=0，不进入绘图循环。
     * APP_LCD_TEST_ENABLE=0 时整段不编译，完全不碰 LCD。 */
#if (APP_LCD_TEST_ENABLE != 0)
    App_LcdTest_Init();
#endif

/* LVGL 初始化（本轮）：与上面的屏幕自检互斥，同一块屏只能有一个使用者。
 * 同样放在 App_PrintBootInfo() 之后（读 ID 失败要能打印原因）、调度器启动之前
 * （lv_init 与 UI 构建需要在单线程环境下完成）。
 * 内部会确保 Dwt_Init 已做；ID 未知/分辨率不符/注册失败时置 g_app_lvgl_ok=0 并关背光。
 * APP_LVGL_ENABLE=0 时整段不编译，完全不碰 LVGL 与屏幕。 */
#if (APP_LVGL_ENABLE != 0)
    App_Lvgl_Init();
#endif

#if (APP_IMU_ENABLE != 0)
    /* IMU 接收（T019/V1）：USART6 + DMA2_Stream1 循环 DMA，初始化后中断随即开始收数。
     * 放在屏幕初始化之后、调度器之前：USART1 已就绪（自检可打印），
     * FIFO 与统计已就绪，中断只会入 FIFO、不会唤醒尚未创建的任务。 */
    App_Imu_Init();
#endif

#if (APP_NET_ENABLE != 0)
    /* ESP-01S 联网（T021/V1）：USART3(PB10/PB11) + DMA1_Stream1 循环 DMA。
     * 放在最后、调度器之前：USART1 已就绪（初始化失败能打印原因），中断只入 FIFO、
     * 不会唤醒尚未创建的网络任务。配置为空时任务会进入等待配置态，不影响其它任务。 */
    if (App_Net_Init() == 0U)
    {
        App_Log_Printf("[NET] app: USART3 init failed, esp01s disabled\r\n");
    }
#endif


#if (APP_TELEMETRY_ENABLE != 0)
    /* v2 遥测（T022/V1）：生成 boot_id、从订阅主题解析 device_id、初始化 DHT11 引脚。
     * 放在 App_Net_Init() 之后，因为它要读取 g_app_net_rx_msgs 作为下行计数基线；
     * 不初始化任何外设中断，也不创建任务，调度器启动前调用安全。 */
    App_Telemetry_Init();
#endif

#if (APP_GNSS_ENABLE != 0)
    /* GNSS（T025/V1）：UART5(PD2 收/PC12 保留) + 9600/8N1 + RXNE 中断 + 1024 B 环形缓冲，
     * 全部沿用 T008 的现有实现，本模块只加“取数节奏 + NMEA 解析 + 快照”。
     * 放在最后、调度器之前：中断只把字节塞进 FIFO，不会唤醒尚未创建的任务；
     * 模块没接或只接电源时任务空转，online=0，不影响 GUI、双灯与网络。 */
    App_Gnss_Init();
#endif

#endif /* APP_TIMING_TEST_ENABLE == 0 */

#if (APP_TIMING_TEST_ENABLE == 2)
    /* 阶段 2：LVGL 屏幕回到隔离固件里（其余业务仍然跳过）。
     * 只有阶段 2 开屏；阶段 3 起（3/4/5…）本段与下面 GUI 任务、面板代码整体跳过：屏幕不开。
     * 仍在调度器启动前完成：lv_init 与 UI 构建需要单线程环境。内部会确保 Dwt_Init 已做
     * ——LCD 驱动的 50 ms/5 ms 等待用 DWT 计时，但 PF9 翻转任务的定拍是 vTaskDelayUntil，
     * 两者互不影响（4.1 A.5 约束的是翻转任务，不是 LCD 驱动）。
     * 日志在测试模式下静默，初始化失败时的打印不会触碰未使能的 USART1。 */
    App_Lvgl_Init();
#endif

#if (APP_TIMING_TEST_ENABLE == 3)
    /* 阶段 3：PF9 改由 TIM14 更新中断定拍（app_Led.c 里 84 MHz / 8400 / 100 = 100 Hz）。
     * 调度器启动前先起定时器：中断只翻 GPIO 和读 DWT，不依赖任何任务存在。
     * 本阶段不再创建翻转任务（见 App_CreateTasks 里的 #if != 3），避免两路同时写 PF9。 */
    App_Led_TimingIrqStart();
#endif

#if (APP_TIMING_TEST_ENABLE == 4)
    /* 阶段 4：只初始化遥测模块里和 DHT11 有关的部分——配 DHT11 引脚、确保 DWT 就绪、
     * 生成 boot_id / 解析主题（纯字符串处理）。不创建任何任务，也不碰网络与串口。
     * 放在 PF9 初始化之后，保证 DHT 里那几毫秒 __disable_irq() 之外的部分不互相干扰。 */
    App_Telemetry_Init();
#endif

#if ((APP_TIMING_TEST_ENABLE >= 5) && (APP_TIMING_TEST_ENABLE <= 11))
    /* 阶段 5~11：关掉 DHT11，只留 PF9 翻转任务 + IMU 相关负载（用户指令）。
     * 阶段 12 起不再执行本段：那时只留灯 + WiFi，IMU 的 USART6 中断与 DMA 都不开。
     * App_Imu_Init 做两件事：Imu_Init() 与 Usart6_Init(460800)，后者开 USART6_RX(PC7)
     * + DMA2_Stream1/Ch5 循环缓冲 512 B、软件 FIFO 2048 B，USART6 与 DMA2_Stream1 两个中断
     * 同为抢占优先级 6（>= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY=5，允许 FromISR）。
     * 本阶段不碰遥测/DHT：DHT11 引脚不配置，遥测模块整体不初始化。 */
    App_Imu_Init();
#endif

#if ((APP_TIMING_TEST_ENABLE >= 12) && (APP_TIMING_TEST_ENABLE != 13) && (APP_TIMING_TEST_ENABLE != 14))
    /* 阶段 12：把 ESP-01S 联网加回来（用户指令"先保留灯和 WiFi 的任务"）。
     * App_Net_Init() 做三件事：Usart3_Init(115200) 配 USART3(PB10/PB11) + DMA1_Stream1
     * 循环 DMA 与两个中断、Esp01s_Init() 挂发送钩子与 AT 事件回调、置 s_inited。
     * 中断只把字节塞进 FIFO，不会唤醒尚未创建的任务，调度器启动前调用安全。
     * 返回值不判死：模块没插或 AT 不通时网络任务会缺席（g_app_net_task 为 NULL），
     * 但 PF9 照常翻转，波形仍可作"无 WiFi 负载"对照；日志静默，失败不打印。
     * 注意 Usart3_Init() 也开了 USART_IT_ERR 与 USART_IT_IDLE（115200 baud），
     * 与阶段 5~7 的 USART6 同源写法——这正是本阶段要量的干扰项，故不预先改动。 */
    (void)App_Net_Init();
#endif

#if ((APP_TIMING_TEST_ENABLE == 13) && (APP_GNSS_ENABLE != 0))
    /* 阶段 13（GNSS 接收基准）：只保留 PF9 定拍任务 + GNSS 接收/解析 + 空闲任务。
     * 电机已由 App_Bsp_Init() 停机，USART1 日志、GUI、IMU、Wi-Fi、遥测与 DHT11 一律不启动，
     * 便于单独判定 G60 接收与解析对 10 ms 基准的影响。切回阶段 12 只需改 app_Bsp.h 一个宏。 */
    App_Gnss_Init();
#endif

#if (APP_TIMING_TEST_ENABLE == 14)
    /* 阶段14：最小系统 —— 只初始化屏幕与 DHT11。
     * 不初始化 USART1/UART5/USART3/USART6、电机、IMU、GNSS、遥测，也不建任务之外的东西，
     * 用来判断 DHT11 采集失败是不是被其它模块（中断、任务、总线占用）干扰。 */
    App_Lvgl_Init();
    App_Dht_Init();

#if (APP_MIN_ADD_IMU != 0)
    App_Imu_Init();                     /* 加 IMU：USART6 + DMA2_Stream1 + 串口中断 */
#endif

#if (APP_MIN_ADD_NET != 0)
    (void)App_Net_Init();               /* 加 WiFi：USART3 + DMA1_Stream1 + 串口中断 */
#endif

#if (APP_MIN_ADD_MOTOR != 0)
    Motor_Init();                       /* 加电机：TIM9 PWM + 方向脚 + STBY */
    Key0_Init();
    Key1_Init();
    Key2_Init();
    KeyUp_Init();
#endif

#if (APP_MIN_ADD_GNSS != 0)
    App_Gnss_Init();                    /* 加 GNSS：UART5 + RXNE 中断 + 环形缓冲 */
#endif
#endif

#if ((APP_TIMING_TEST_ENABLE >= 7) && (APP_TIMING_TEST_ENABLE != 13) && (APP_TIMING_TEST_ENABLE != 14))
    /* 阶段 7/8：只关 USART6 的错误中断（CR3.EIE），DMA 事件与 IDLE 仍开着。
     * 目的：验证"线路噪声 → 错误中断按字节率连续触发 → SysTick 被压后丢 tick
     * → 所有 tick 延时被拉长"这条链。清 EIE 不影响 DMA 搬数据，也不关串口。 */
    Usart6_ErrorIrqDisable();
#endif

#if ((APP_TIMING_TEST_ENABLE >= 9) && (APP_TIMING_TEST_ENABLE != 13) && (APP_TIMING_TEST_ENABLE != 14))
    /* 阶段 9：把 USART6 与 DMA2_Stream1 的全部接收中断关死（NVIC 也屏蔽），
     * 外设与 DMA 仍保持初始化后的配置。用来判定 tick 丢失是否来自这两个中断向量：
     * 若 PF9 回到精确 10 ms，说明中断风暴成立；若仍慢，则与中断无关。 */
    Usart6_RxIrqDisableAll();
#endif

#if (APP_TIMING_TEST_ENABLE == 10)
    /* 阶段 10：在"全关"基础上只放开 DMA2_Stream1 的事件中断，用来二分确定风暴来自
     * DMA 事件（TEIF 重启循环）还是 USART6 向量的 IDLE/EIE。 */
    Usart6_RxIrqEnableDmaOnly();
#endif

#if (APP_TIMING_TEST_ENABLE == 11)
    /* 阶段 11：与阶段 10 互补——只放开 USART6 向量（IDLEIE+EIE），DMA 事件全屏蔽。 */
    Usart6_RxIrqEnableUsartOnly();
#endif

    /* 看门狗放在整个初始化的最后一步：LCD/LVGL/IMU/网络初始化合起来可能超过 2 s，
     * 提前使能会把初始化时间算进窗口。IWDG 使能后不可关闭，从此刻起必须由
     * App_Wdg 的喂狗任务维持，否则硬件在 2 s 内复位。 */
    App_Wdg_Init();
}

/**
  * @brief  按固定顺序创建全部应用任务，任一失败即记录故障并中止后续创建。
  *  
  *   
  * @retval pdPASS = 全部任务创建成功；否则为失败任务的错误码。
  */
BaseType_t App_CreateTasks(void)
{
    BaseType_t ret;  /* 本次任务创建结果（pdPASS 表示全部创建成功），失败时原样传给调用方 */

#if (APP_TIMING_TEST_ENABLE == 14)
    /* 阶段14：只创建 GUI 与 DHT 两个任务（+Idle），PF9 时基任务也不建，保持最小干扰 */
    ret = App_Lvgl_Create();
    if (ret != pdPASS)
    {
        App_Tasks_Fault(APP_FAULT_TASK_CREATE, __FILE__, __LINE__);
        return ret;
    }
    ret = App_Dht_Create();
    if (ret != pdPASS)
    {
        App_Tasks_Fault(APP_FAULT_TASK_CREATE, __FILE__, __LINE__);
        return ret;
    }

#if (APP_MIN_ADD_IMU != 0)
    ret = App_Imu_Create();
    if (ret != pdPASS)
    {
        App_Tasks_Fault(APP_FAULT_TASK_CREATE, __FILE__, __LINE__);
        return ret;
    }
#endif

#if (APP_MIN_ADD_NET != 0)
    (void)App_Net_Create();             /* 模块缺失也不整体关断：网络只是缺一条上报链路 */
#endif

#if (APP_MIN_ADD_MOTOR != 0)
    ret = App_MotorCtrl_Create();
    if (ret != pdPASS)
    {
        App_Tasks_Fault(APP_FAULT_TASK_CREATE, __FILE__, __LINE__);
        return ret;
    }
#endif

#if (APP_MIN_ADD_GNSS != 0)
    ret = App_Gnss_Create();
    if (ret != pdPASS)
    {
        App_Tasks_Fault(APP_FAULT_TASK_CREATE, __FILE__, __LINE__);
        return ret;
    }
#endif
    return pdPASS;
#endif

#if ((APP_TIMING_TEST_ENABLE != 0) && (APP_TIMING_TEST_ENABLE != 14))
    /* ==================== 隔离测试分支（T024/V1）====================
     * 只创建一个用户任务：app_Led 的 PF9(DS0 红灯) 翻转任务（优先级 1、10 ms、
     * vTaskDelayUntil 定拍，见 App_Led_TimingTestCreate）。创建失败照样走全板关断，
     * 调度器不启动。
     * 阶段 1 不建的任务：日志、红/绿双灯、电机控制、屏幕自检、LVGL GUI、IMU、网络、遥测。
     * 阶段 2 额外建 GUI 任务（见本分支末尾的 #if），运行时为"测试翻转任务 + GUI + Idle"。
     * 调度器启动后内核自动创建 Idle 任务；FreeRTOSConfig 里 configUSE_TIMERS=0，
     * 不存在软件定时器任务。 */
#if (APP_TIMING_TEST_ENABLE != 3)
    /* 阶段 1/2：PF9 由任务定拍（优先级 1、vTaskDelayUntil 10 ms）。 */
    ret = App_Led_TimingTestCreate();
    if (ret != pdPASS)
    {
        App_Tasks_Fault(APP_FAULT_TASK_CREATE, __FILE__, __LINE__);
        return ret;
    }
#else
    /* 阶段 3：PF9 已由 TIM14 更新中断定拍（App_Init 里 App_Led_TimingIrqStart）。
     * 这里不建翻转任务 —— 任务与中断同时写 PF9 会让波形变成两路叠加，测量失去意义。 */
#endif

#if (APP_TIMING_TEST_ENABLE == 2)
    /* 阶段 2：GUI 任务（APP_LVGL_TASK_PRIORITY=3、栈 1024 字、5 ms 调 lv_timer_handler）。
     * 优先级高于 PF9 翻转任务(1)，会抢占它——这正是本阶段要观测的负载。
     * 失败同样走全板关断；恢复业务后由原分支按 APP_LVGL_ENABLE 决定是否创建。 */
    ret = App_Lvgl_Create();
    if (ret != pdPASS)
    {
        App_Tasks_Fault(APP_FAULT_TASK_CREATE, __FILE__, __LINE__);
        return ret;
    }
#endif

#if (APP_TIMING_TEST_ENABLE == 4)
    /* 阶段 4：只加 DHT11 采集任务（优先级 4 > 翻转任务 1、5 s 周期、栈 256 字）。
     * 每次读会在 __disable_irq() 里待数毫秒（驱动自己用 DWT 记 critical_us_max），
     * 这正是本阶段要观测的干扰源；不建 Tlm_Task，避免网络未初始化带来的无关失败。 */
    ret = App_Telemetry_DhtTaskCreate();
    if (ret != pdPASS)
    {
        App_Tasks_Fault(APP_FAULT_TASK_CREATE, __FILE__, __LINE__);
        return ret;
    }
#endif

#if (APP_TIMING_TEST_ENABLE == 5)
    /* 阶段 5：只加 IMU 任务（APP_IMU_TASK_PRIORITY=3 > 翻转任务 1、栈 512 字）。
     * 阶段 6 不建这个任务（条件收紧为 == 5）：USART6/DMA/中断照旧初始化，但没人读 FIFO，
     * 用来单独测"接收中断本身"对 tick 与 PF9 定拍的影响，与阶段 5 构成 A/B 对照。
     * 任务体是"等通知 20 ms 超时 -> 把 FIFO 读空（每批 128 B）-> 更新快照"的循环；
     * 注意 App_Imu_IsrNotify() 目前没有任何 ISR 调用它，所以实际按 20 ms 超时轮询，
     * 不是中断驱动。APP_IMU_LOG_ENABLE=0，任务不打印，不会触碰未使能的 USART1。
     * 本阶段观测的是"高频串口/DMA 中断 + 优先级 3 任务"与阶段 4"4 ms 关中断"的区别。 */
    ret = App_Imu_Create();
    if (ret != pdPASS)
    {
        App_Tasks_Fault(APP_FAULT_TASK_CREATE, __FILE__, __LINE__);
        return ret;
    }
#endif

#if ((APP_TIMING_TEST_ENABLE >= 12) && (APP_TIMING_TEST_ENABLE != 13))
    /* 阶段 12：只加 ESP-01S 网络任务（APP_NET_TASK_PRIORITY=3 > 翻转任务 1、栈 512 字、
     * 20 ms 轮询；任务体是 AT 状态机 + 发布槽）。创建失败**不**触发全板关断：
     * 模块缺失或 AT 不通时，我们恰恰要看"没有网络负载"的波形，此时 g_app_net_task
     * 为 NULL 即代表网络缺席，PF9 继续翻转，对照数据仍然有效。 */
    (void)App_Net_Create();
#endif

#if ((APP_TIMING_TEST_ENABLE == 13) && (APP_GNSS_ENABLE != 0))
    /* 阶段 13：只加 GNSS 接收任务（优先级 2、栈 384 字、10 ms 超时轮询、单轮 ≤256 B）。
     * 与阶段 12 的区别只在于"网络任务"换成"GNSS 任务"；失败同样走全板关断，
     * 因为任务建不起来时 UART5 的 FIFO 没人读，等同于静默丢数据。 */
    ret = App_Gnss_Create();
    if (ret != pdPASS)
    {
        App_Tasks_Fault(APP_FAULT_TASK_CREATE, __FILE__, __LINE__);
        return ret;
    }
#endif

    return pdPASS;
#else
    /* 日志任务第一个建：之后各模块的日志都走队列，由它整行串行输出。
     * 建不起来只影响日志，不影响控制与联网；但要如实记录，避免"以为在打日志"。 */
    ret = App_Log_Create();
    if (ret != pdPASS)
    {
        App_Tasks_Fault(APP_FAULT_TASK_CREATE, __FILE__, __LINE__);
        return ret;
    }

    /* 任务全建完后报一次剩余堆：小于 1 KiB 就得警惕，再建任务会失败 */
    App_Log_Printf("app: 剩余堆 %u B\r\n", (unsigned)xPortGetFreeHeapSize());

    /* 喂狗任务：只做心跳汇总与 IWDG 重装，不碰外设、不阻塞。
     * 建不起来等于没有看门狗，按同一类故障处理、不启动调度器。 */
    ret = App_Wdg_Create();
    if (ret != pdPASS)
    {
        App_Tasks_Fault(APP_FAULT_TASK_CREATE, __FILE__, __LINE__);
        return ret;
    }

    /* 双灯任务：红 500 ms / 绿 200 ms，互斥切换 */
    ret = App_Led_Create();
    if (ret != pdPASS)
    {
        /* 失败：全板关断、保留返回码与已建句柄；调用方不得启动调度器 */
        App_Tasks_Fault(APP_FAULT_TASK_CREATE, __FILE__, __LINE__);
        return ret;
    }

#if (APP_BSP_MOTOR_ENABLE != 0)
    /* 电机控制任务：KEY0/KEYUP 调 B 路、KEY1/KEY2 调 C 路目标转速，
     * 两路各一套 10 ms PI 闭环；链路模式下由 Link_TakeTarget() 统一给 B/C 目标。 */
    ret = App_MotorCtrl_Create();
    if (ret != pdPASS)
    {
        /* 失败：全板关断（电机已停），返回实际错误码，调度器不启动 */
        App_Tasks_Fault(APP_FAULT_TASK_CREATE, __FILE__, __LINE__);
        return ret;
    }

#if (LINK_ENABLE != 0)
    /* 上位机链路（USART2，V1）：调度器启动前完成 Dwt 时基、CRC 自测、
     * USART2（PA2/PA3 + DMA1_Stream6）与"LINK"任务（优先级 5）。
     * 放在电机任务之后：链路层的超时/零速/斜坡钩子 Link_OnControlTick()
     * 由电机任务每拍调用，而目标只有收到 SET_VEL 之后才会产生。
     * 这里不返回失败码（接口约定为 void）：建任务失败、CRC 自测失败或标定
     * 未确认时置 LINK_FAULT_NOT_READY，ARM 会被拒（NOT_READY），
     * 电机侧仍由本地四键控制，不因这一条链路让整块板起不来。 */
    Link_Init();
#endif
#endif

    /* 板载 SPI NOR Flash（U8，丝印 25Q128，型号可能是 NM25Q128 / BY25Q128 等兼容品）：
     * 初始化 SPI1 与片选 PB14，并读一次 JEDEC ID 打到串口，便于确认真实型号。
     * 放在调度器启动前、且只有这一处使用 SPI1，任务里直接读写即可。
     * 不在位时 present=0，不影响其它任务启动（当前无功能依赖这颗 Flash）。 */
    {
        uint32_t flash_id;

        W25Q128_Init();
        flash_id = W25Q128_ReadJedecId();
        App_Log_Printf("flash: MID=0x%02X TID=0x%02X CAP=0x%02X present=%u\r\n",
                       (unsigned int)((flash_id >> 16) & 0xFFU),
                       (unsigned int)((flash_id >> 8) & 0xFFU),
                       (unsigned int)(flash_id & 0xFFU),
                       (unsigned int)W25Q128_IsPresent());
    }

#if (APP_LCD_TEST_ENABLE != 0)
    /* 屏幕自检任务：五色清屏 + 竖屏/横屏图案（T017/V2）。
     * 低优先级、只做 vTaskDelay 等待，不阻塞调度；失败同样走全板关断。 */
    ret = App_LcdTest_Create();
    if (ret != pdPASS)
    {
        App_Tasks_Fault(APP_FAULT_TASK_CREATE, __FILE__, __LINE__);
        return ret;
    }
#endif

#if (APP_LVGL_ENABLE != 0)
    /* GUI 任务：优先级 2、栈 1024 字、周期 5 ms 调 lv_timer_handler（T018）。
     * 与屏幕自检互斥；未就绪时任务只空转，不会碰 LVGL。失败同样走全板关断。 */
    ret = App_Lvgl_Create();
    if (ret != pdPASS)
    {
        App_Tasks_Fault(APP_FAULT_TASK_CREATE, __FILE__, __LINE__);
        return ret;
    }
#endif

#if (APP_IMU_ENABLE != 0)
    /* IMU 解析任务：优先级 3、栈 512 字、通知唤醒（T019/V1）。
     * 失败同样走全板关断；FIFO 里可能已有数据，但调度器不会启动。 */
    ret = App_Imu_Create();
    if (ret != pdPASS)
    {
        App_Tasks_Fault(APP_FAULT_TASK_CREATE, __FILE__, __LINE__);
        return ret;
    }
#endif

#if (APP_NET_ENABLE != 0)
    /* 网络任务：优先级 1、栈 512 字、通知唤醒（T021/V1）。
     * 与 IMU 同理，失败即全板关断、调度器不启动；
     * App_Net_Init() 失败（USART3 未就绪）时这里会返回 pdFAIL，属于同一类故障。 */
    ret = App_Net_Create();
    if (ret != pdPASS)
    {
        App_Tasks_Fault(APP_FAULT_TASK_CREATE, __FILE__, __LINE__);
        return ret;
    }
#endif

#if (APP_TELEMETRY_ENABLE != 0)
    /* 遥测任务：优先级 1（与网络任务同级，靠时间片轮转，DHT11 的 25 ms 忙等会让出 CPU）、
     * 栈 512 字、周期 1 s（T022/V1）。失败同样全板关断；此时 DHT11 引脚已配置但不会被读。 */
    ret = App_Telemetry_Create();
    if (ret != pdPASS)
    {
        App_Tasks_Fault(APP_FAULT_TASK_CREATE, __FILE__, __LINE__);
        return ret;
    }
#endif

#if (APP_GNSS_ENABLE != 0)
    /* GNSS 接收任务（T025/V1）：优先级 2、栈 384 字、10 ms 超时轮询、单轮 ≤256 B。
     * 只做取数 + 解析 + 发布快照，不发送、不打印、不阻塞等待整句；
     * 失败同样全板关断（任务缺席会让 UART5 的 FIFO 静默溢出）。 */
    ret = App_Gnss_Create();
    if (ret != pdPASS)
    {
        App_Tasks_Fault(APP_FAULT_TASK_CREATE, __FILE__, __LINE__);
        return ret;
    }
#endif

    return pdPASS;
#endif /* APP_TIMING_TEST_ENABLE != 0 */
}

/**
  * @brief  调度器返回时的兜底处理：按致命故障停机。
  *  
  *   
  * @retval 无（不返回）
  */
void App_SchedulerExited(void)
{
    /* 正常情况下 vTaskStartScheduler() 不返回；返回即说明堆不足或移植层异常。 */
    App_Tasks_FaultStop(APP_FAULT_SCHEDULER_RETURN, __FILE__, __LINE__);
}

/************************ (C) COPYRIGHT *****END OF FILE****/

/**
  ******************************************************************************
  * @file    FreeRTOSConfig.h
  * @brief   FreeRTOS 内核配置（STM32F407 + 标准外设库）
  * @author  DSH
  * @date    2026-12-08
  *
  * @note    任务优先级、堆方案与钩子函数开关。
  ******************************************************************************
  */

/*
 * FreeRTOS Kernel V11.3.1
 * Copyright (C) 2021 Amazon.com, Inc. or its affiliates. All Rights Reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 *
 * https://www.FreeRTOS.org
 * https://github.com/FreeRTOS
 *
 */

/*
 * ============================================================================
 * FreeRTOSConfig.h — STM32F407ZGT6（探索者 V3.4 板）/ Keil AC5 5.06u7 / MicroLIB
 * 对应联调 T009/V1 第 4.1 节 C（配置基线）与 D（SysTick / PendSV / SVC）。
 *
 * 端口：Middlewares/OS/port/port.c，与
 *       FreeRTOS-Kernel/portable/RVDS/ARM_CM4F/port.c 逐字节一致（SHA-256 相同）。
 * 堆  ：Middlewares/OS/port/heap_4.c（工程内只登记这一份 MemMang 实现）。
 *
 * 书写约定：
 *   1) 只写本板需要的项；未列出的选项沿用 V11.3.1 内核默认（FreeRTOS.h），
 *      默认值在相应段落注明。
 *   2) 每项后注明单位、作用与依赖，便于与 4.1 表格逐条核对。
 *   3) 原模板中 ARMv8-M（TrustZone / MPU / MVE）、SMP、软件定时器、
 *      tickless、运行统计等与本端口无关或本演示不用的占位项已删除，
 *      删除理由写在各段末尾。
 * ============================================================================
 */

#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

/* 使 SystemCoreClock、__NVIC_PRIO_BITS 与标准整数类型在本文件内可见。
 * stm32f4xx.h 不引用 FreeRTOS.h，因此这里包含不会形成循环依赖。
 * （__NVIC_PRIO_BITS 定义在 StartUp/stm32f4xx.h，F407 实现 4 位优先级。） */
#include "stm32f4xx.h"

/* configASSERT 的实现放在 User/APP/APP.c：记录文件/行号后关闭两灯并停机。
 * 内核源文件（port.c、tasks.c、queue.c…）与 portmacro.h 的内联函数都会展开
 * 该宏，故此处只做声明，定义只有 APP.c 一份。 */
void vAssertCalled( const char * pcFile, unsigned long ulLine );

/******************************************************************************/
/* 1. 时基与内核时钟                                                           */
/******************************************************************************/

/* configCPU_CLOCK_HZ：驱动内核节拍中断的时钟频率，单位 Hz。
 * 取 SystemCoreClock 而非硬编码：SystemInit() 在 main 之前按 HSE 8 MHz ->
 * PLL_M=8 / PLL_N=336 / PLL_P=2 建立 168 MHz 并写入 SystemCoreClock，
 * 端口在 xPortStartScheduler() 内按运行值计算重装载，避免常数与实际时钟脱节。
 * 依赖：system_stm32f4xx.c 的 SystemClock_Config 与 HSE 实际为 8 MHz。 */
#define configCPU_CLOCK_HZ                          ( SystemCoreClock )

/* configSYSTICK_CLOCK_HZ：**故意不定义**。
 * port.c 在该宏未定义时把 SysTick 时钟源设为内核时钟（CLKSOURCE=1）并令
 * portNVIC_SYSTICK_CLK_BIT_CONFIG = portNVIC_SYSTICK_CLK_BIT；一旦定义，
 * 端口会改用外部参考时钟（CLKSOURCE=0），本板无此接法，节拍将错。
 * 结果：重装载值 = 168000000 / 1000 - 1 = 167999。 */

/* configTICK_RATE_HZ：内核节拍频率，单位 Hz。1000 Hz => 1 tick = 1 ms。 */
#define configTICK_RATE_HZ                          1000

/* configTICK_TYPE_WIDTH_IN_BITS：TickType_t 位宽。32 位无符号。
 * 与旧 configUSE_16_BIT_TICKS 二选一，本项目不定义后者（同时定义会被
 * FreeRTOS.h 第 60~66 行 #error 拒绝）。 */
#define configTICK_TYPE_WIDTH_IN_BITS               TICK_TYPE_WIDTH_32_BITS

/* configSTACK_DEPTH_TYPE：xTaskCreate() 的栈深度参数类型，也是查询栈余量
 * 时的返回类型。取 size_t（AC5 下 32 位无符号），栈深度以 32 位字为单位。
 * 依赖：FreeRTOS.h 已先包含 <stddef.h>。 */
#define configSTACK_DEPTH_TYPE                      size_t

/* 端口类型（来自 Middlewares/OS/inc/portmacro.h，此处仅记录，便于核对）：
 *   StackType_t  = uint32_t（portSTACK_TYPE），32 位无符号，栈深度按字计
 *   BaseType_t   = long，32 位有符号（pdPASS = 1，失败为负值）
 *   UBaseType_t  = unsigned long，32 位无符号（优先级、计数）
 * AC5 的 long 为 32 位，与 CM4F 端口假设一致。 */

/******************************************************************************/
/* 2. 调度行为                                                                 */
/******************************************************************************/

/* 1 = 抢占式调度：高优先级任务就绪立即抢占。 */
#define configUSE_PREEMPTION                        1

/* 1 = 同优先级任务按时片轮转（每 tick 轮换一次）。
 * 本演示两任务同为优先级 1，时间片开启后二者按 tick 交替，行为可预期。 */
#define configUSE_TIME_SLICING                      1

/* 0 = 用通用 C 算法（uxTopReadyPriority 位图 + 循环）选下一个任务，
 * 不依赖 __clz 指令（端口默认值为 1，此处显式取 0，便于 AC5 与调试器单步）。 */
#define configUSE_PORT_OPTIMISED_TASK_SELECTION    0

/* 0 = 不使用 tickless 低功耗（本演示不进入停机模式，节拍必须恒在）。 */
#define configUSE_TICKLESS_IDLE                     0

/* 优先级个数：任务可取 0（idle）~ configMAX_PRIORITIES-1。
 * 当前占用：0=idle/定时器，1=LED/网络/遥测/看门狗，2=GNSS，3=GUI/IMU/日志，
 *          4=MTR（电机 10 ms 闭环），5=LINK（上位机链路，USART2 V1）。
 * 由 5 提到 6 是为了给 LINK 一个"高于电机闭环、低于任何中断"的独立优先级：
 * 链路任务只做搬字节/解析/组帧，被它抢占的时间极短；反过来若与 MTR 同级，
 * 时间片轮转会让一帧 80 B 的组帧把电机拍拖到不确定位置。
 * 改动只需这一处：configUSE_PORT_OPTIMISED_TASK_SELECTION=0，选任务用通用
 * 位图算法，优先级数变大只是多一条就绪表项，没有 __clz 相关的额外开销。 */
#define configMAX_PRIORITIES                        6

/* 空闲任务栈：128 字 = 512 字节。 */
#define configMINIMAL_STACK_SIZE                    128

/* 任务名最大长度（含结束符）。 */
#define configMAX_TASK_NAME_LEN                     16

/* 1 = idle 任务在存在同优先级就绪任务时让出 CPU。 */
#define configIDLE_SHOULD_YIELD                     1

/* 每个任务的通知数组项数，1 即经典单通知。 */
#define configTASK_NOTIFICATION_ARRAY_ENTRIES       1

/* 队列/信号量注册表条目数，0 = 不注册（无需内核感知调试器查询）。 */
#define configQUEUE_REGISTRY_SIZE                   0

/* 0 = 不启用旧版本函数名/类型的兼容别名（V11 已全部使用新名字）。 */
#define configENABLE_BACKWARD_COMPATIBILITY         0

/* 线程局部存储指针个数，0 = 不用。 */
#define configNUM_THREAD_LOCAL_STORAGE_POINTERS     0

/* 1 = 精简链表结点（MiniListItem_t 比 ListItem_t 少 3 个字段，省 RAM）。 */
#define configUSE_MINI_LIST_ITEM                    1

/* 消息缓冲长度字段类型，沿 size_t。 */
#define configMESSAGE_BUFFER_LENGTH_TYPE            size_t

/* 0 = vPortFree() 不清零释放的内存（省一次 memset；heap_4 不需要该语义）。 */
#define configHEAP_CLEAR_MEMORY_ON_FREE             0

/* 0 = 不启用 newlib 可重入结构（本工程用 MicroLIB，不用 newlib）。 */
#define configUSE_NEWLIB_REENTRANT                  0

/******************************************************************************/
/* 3. 内存分配                                                                 */
/******************************************************************************/

/* 1 = 提供动态创建 API（xTaskCreate 等），与 heap_4 配套。 */
#define configSUPPORT_DYNAMIC_ALLOCATION            1

/* 0 = 不提供静态创建 API（vTaskCreateStatic 等）。
 * 置 0 同时免去 vApplicationGetIdleTaskMemory() 的实现要求。 */
#define configSUPPORT_STATIC_ALLOCATION             0

/* heap_4 管理的堆大小：20 * 1024 = 20480 字节，位于片内主 SRAM（.bss）。
 * 预算（字栈按 4 B/字，另有每任务 TCB 约 92 B）：
 *   idle 128 字、红/绿 256 字、电机测试 448 字、IMU 512 字、NET 512 字、
 *   遥测 512 字、日志 320 字、LVGL 1024 字（与屏幕自检 512 字互斥）
 *   —— 最坏组合约 17 KB；日志任务新增的 1.25 KB 栈靠这里的 4 KB 余量吸收。
 * 依赖：heap_4.c 内的 static uint8_t ucHeap[ configTOTAL_HEAP_SIZE ]。 */
/* 26 KiB：全部任务栈合计约 21.2 KB（含 LINK 任务的 2.5 KB 栈），
 * 20 KiB 时最后一个 xTaskCreate 必然返回 pdFAIL，调度器不启动、2 s 后被 IWDG 复位。
 * RAM 总量 128 KB，当前 RW 约 111 KB，抬高 6 KB 后仍有约 9 KB 余量。 */
#define configTOTAL_HEAP_SIZE                       ( ( size_t ) ( 26U * 1024U ) )

/* 0 = 堆数组由链接器分配（不要求应用自己定义 ucHeap）。 */
#define configAPPLICATION_ALLOCATED_HEAP            0

/* 0 = 任务栈与 TCB 都从上面的 FreeRTOS 堆分配，不使用独立堆。 */
#define configSTACK_ALLOCATION_FROM_SEPARATE_HEAP   0

/* 0 = 不对 heap_4 内部块指针做异或校验（省代码；调试期如怀疑堆损坏可置 1）。 */
#define configENABLE_HEAP_PROTECTOR                 0

/******************************************************************************/
/* 4. 中断优先级（Cortex-M4，4 位实现优先级）                                   */
/******************************************************************************/

/* 本板实现 4 位优先级（stm32f4xx.h: __NVIC_PRIO_BITS = 4），分组固定为
 * NVIC_PriorityGroup_4（4 位抢占 / 0 位子优先级），见 User/main.c。 */

/* 4 位优先级共 16 级：0 最高、15 最低。 */
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY        15U

/* 可调用 FreeRTOS API 的中断优先级阈值（数值 >= 5 的中断才允许调用 FromISR）。 */
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY   5U

/* 下面两个是"字节值"（写进 NVIC IP / BASEPRI / SHPR3 的形式）
 * = 逻辑值 << (8 - __NVIC_PRIO_BITS) = 逻辑值 << 4：
 *   逻辑 15 -> 0xF0，逻辑 5 -> 0x50。 */

/* 内核/PendSV/SysTick 逻辑优先级 = 15：15 << (8 - 4) = 0xF0。
 * 注：RVDS/ARM_CM4F 端口内部并不读本宏，PendSV/SysTick 用的是 port.c 里的
 * portMIN_INTERRUPT_PRIORITY = 255（右对齐到 4 位实现后即 0xF0 字节）。
 * 这里仍按 4.1 表格给出等价取值，便于与其他端口/文档对照。
 * 写成 0xF0 而不是带强转的表达式：该系列宏在 port.c 里同时出现在
 * #if 条件（第 41 行，预处理阶段不接受强制类型转换）与内嵌汇编立即数
 * （第 503 行 mov r0, #…，只接受整型常量），表达式/强转会编译失败。 */
#define configKERNEL_INTERRUPT_PRIORITY             0xF0

/* BASEPRI 屏蔽阈值 = 5：5 << (8 - 4) = 0x50。
 * 端口在 xPortStartScheduler() 内断言其非 0、且高位为 0（V11.3.1 port.c
 * 第 41~42、322、353~365 行），故模板里的 0 必须改掉。
 * 同上：#if 与内嵌汇编立即数都要求整型常量。 */
#define configMAX_SYSCALL_INTERRUPT_PRIORITY        0x50

/* configPRIO_BITS：本端口（RVDS/ARM_CM4F）不引用该宏，保留与 CMSIS 一致的
 * 取值供文档/后续复用核对；F407 为 4 位。 */
#define configPRIO_BITS                             __NVIC_PRIO_BITS

/* 说明：模板中的 configMAX_API_CALL_INTERRUPT_PRIORITY 是旧端口的别名，
 * 本端口不使用；为避免与 configMAX_SYSCALL_INTERRUPT_PRIORITY 出现两套取值，
 * 已删除。 */

/******************************************************************************/
/* 5. 钩子与断言                                                               */
/******************************************************************************/

/* 0 = 不使用空闲钩子（不定义 vApplicationIdleHook）。 */
#define configUSE_IDLE_HOOK                         0

/* 0 = 不使用节拍钩子（不定义 vApplicationTickHook）。 */
#define configUSE_TICK_HOOK                         0

/* 1 = 启用动态分配失败钩子，提供 vApplicationMallocFailedHook()（在 APP.c）。 */
#define configUSE_MALLOC_FAILED_HOOK                1

/* 0 = 不使用守护任务启动钩子（同时 configUSE_TIMERS 为 0，置 1 会被 #error）。 */
#define configUSE_DAEMON_TASK_STARTUP_HOOK          0

/* 0 = 不使用流缓冲/消息缓冲的完成回调。 */
#define configUSE_SB_COMPLETED_CALLBACK             0

/* 2 = 上下文切换时检查任务栈末尾的填充图案是否被改写（较彻底）。
 * 溢出时调用 vApplicationStackOverflowHook()（在 APP.c）。 */
#define configCHECK_FOR_STACK_OVERFLOW              2

/* 有效的断言实现：记录 __FILE__/__LINE__ 后关闭两灯并停机。
 * V11.3.1 的 RVDS/ARM_CM4F 端口里没有运行期"处理函数是否已安装"的检查代码，
 * configCHECK_HANDLER_INSTALLATION 在内核中的唯一作用就是要求本宏必须定义
 * （FreeRTOS.h 第 400~407 行：#error You must define configASSERT()…）。
 * 三个异常的安装仍由第 9 段的方向映射保证。 */
#define configASSERT( x )                                          \
    do {                                                           \
        if( ( x ) == 0 )                                           \
        {                                                          \
            vAssertCalled( __FILE__, __LINE__ );                   \
        }                                                          \
    } while( 0 )

/******************************************************************************/
/* 6. 运行统计与协程（本演示关闭）                                              */
/******************************************************************************/

/* 0 = 不采集每任务 CPU 占用（需要额外的时基源，本演示不需要）。 */
#define configGENERATE_RUN_TIME_STATS               0

/* 0 = 不启用跟踪设施（任务状态/栈余量查询用 INCLUDE_uxTaskGetStackHighWaterMark
 * 与 INCLUDE_eTaskGetState 即可，见第 8 段）。 */
#define configUSE_TRACE_FACILITY                    0

/* 0 = 不编译 vTaskList()/vTaskGetRunTimeStatistics() 的格式化依赖。 */
#define configUSE_STATS_FORMATTING_FUNCTIONS        0

/* 0 = 不编译协程（croutine.c 会成为空编译单元，工程内保留登记即可）。 */
#define configUSE_CO_ROUTINES                       0

/******************************************************************************/
/* 7. 软件定时器（本演示关闭）                                                  */
/******************************************************************************/

/* 0 = 不创建定时器服务任务、不编译 timers.c 的功能代码。
 * 4.1 第 C 段要求定时器按 0 关闭；相应删除模板中的
 * configTIMER_TASK_PRIORITY / configTIMER_TASK_STACK_DEPTH /
 * configTIMER_QUEUE_LENGTH，避免"配置存在但实现未参与"的歧义。 */
#define configUSE_TIMERS                            0

/******************************************************************************/
/* 8. 可选功能与 API 裁剪                                                       */
/******************************************************************************/

/* 任务通知、互斥量、递归互斥量、计数信号量：本版本默认常用组合，开启但不使用。 */
#define configUSE_TASK_NOTIFICATIONS                1
#define configUSE_MUTEXES                           1
#define configUSE_RECURSIVE_MUTEXES                 1
#define configUSE_COUNTING_SEMAPHORES               1

/* 0 = 不用队列集；0 = 不用应用任务标签；0 = 不用 POSIX errno。 */
#define configUSE_QUEUE_SETS                        0
#define configUSE_APPLICATION_TASK_TAG              0
#define configUSE_POSIX_ERRNO                       0

/* 1 = 事件组 / 1 = 流缓冲：沿本版本默认，本演示不使用。
 * （对应 event_groups.c / stream_buffer.c 各自有 #if 守卫，保留登记即可。） */
#define configUSE_EVENT_GROUPS                      1
#define configUSE_STREAM_BUFFERS                    1

/* 以下 INCLUDE_* 决定单个 API 是否参与编译（1 = 编入）：
 *   xTaskDelayUntil / vTaskDelay   —— 两个 LED 任务的周期等待（4.1 C 要求为 1）
 *   uxTaskGetStackHighWaterMark    —— 供用户在 Watch 里查任务栈余量（字）
 *   eTaskGetState                  —— 供用户查任务状态（Running/Blocked…）
 *   xTaskGetIdleTaskHandle         —— 供用户确认 idle 任务已由内核创建
 *   xTaskGetSchedulerState         —— 供用户确认调度器已启动
 *   xTaskGetCurrentTaskHandle      —— 通用观察
 *   vTaskPrioritySet / uxTaskPriorityGet / vTaskDelete / vTaskSuspend
 *   xTaskResumeFromISR             —— 沿模板保留，本演示不使用
 * 其余（xTaskGetHandle / xTaskAbortDelay / xTimerPendFunctionCall）取 0 省代码。 */
#define INCLUDE_vTaskPrioritySet                    1
#define INCLUDE_uxTaskPriorityGet                   1
#define INCLUDE_vTaskDelete                         1
#define INCLUDE_vTaskSuspend                        1
#define INCLUDE_xTaskDelayUntil                     1
#define INCLUDE_vTaskDelay                          1
#define INCLUDE_xTaskGetSchedulerState              1
#define INCLUDE_xTaskGetCurrentTaskHandle           1
#define INCLUDE_xTaskGetIdleTaskHandle              1
#define INCLUDE_uxTaskGetStackHighWaterMark         1
#define INCLUDE_eTaskGetState                       1
#define INCLUDE_xTaskResumeFromISR                  1
#define INCLUDE_xTaskAbortDelay                     0
#define INCLUDE_xTaskGetHandle                      0
#define INCLUDE_xTimerPendFunctionCall              0

/******************************************************************************/
/* 9. Cortex-M 异常处理函数安装（直接映射，见 4.1 第 D 段）                        */
/******************************************************************************/

/* 直接路由：把端口的三个处理函数改名为启动文件中同名的向量符号，
 * port.c 因此直接定义/覆盖 SVC_Handler、PendSV_Handler、SysTick_Handler。
 * 于是必须遵守：
 *   - User/stm32f4xx_it.c 不再定义这三个函数（本任务已删除）；
 *   - 启动文件 startup_stm32f40_41xxx.s 中的同名符号是 [WEAK]，由 port.c 覆盖；
 *   - SysTick 由端口在 xPortStartScheduler() 内配置（LOAD=167999、CLKSOURCE=1），
 *     不能再调用 SysTick_Init()，否则会改写内核节拍。
 * 端口在 xPortStartScheduler() 内把 PendSV 与 SysTick 都设为最低逻辑优先级
 * （port.c 第 74~76 行的 portMIN_INTERRUPT_PRIORITY=255，写入 SHPR3 后两个
 *  优先级字节均为 0xF0）。 */
#define vPortSVCHandler                             SVC_Handler
#define xPortPendSVHandler                          PendSV_Handler
#define xPortSysTickHandler                         SysTick_Handler

/******************************************************************************/
/* 10. 单核                                                                     */
/******************************************************************************/

/* 1 = 单核（FreeRTOS.h 默认值；显式写出以免 SMP 分支被误开）。 */
#define configNUMBER_OF_CORES                       1

/* 模板中以下项全部删除，理由：
 *   ARMv8-M / MPU / TrustZone / MVE：configENABLE_MPU、configENABLE_TRUSTZONE、
 *     configENABLE_MVE、configRUN_FREERTOS_SECURE_ONLY、
 *     secureconfigMAX_SECURE_CONTEXTS、configKERNEL_PROVIDED_STATIC_MEMORY、
 *     configTOTAL_MPU_REGIONS、configTEX_S_C_B_FLASH/SRAM、
 *     configINCLUDE_APPLICATION_DEFINED_PRIVILEGED_FUNCTIONS、
 *     configENFORCE_SYSTEM_CALLS_FROM_KERNEL_ONLY、
 *     configALLOW_UNPRIVILEGED_CRITICAL_SECTIONS、configUSE_MPU_WRAPPERS_V1、
 *     configPROTECTED_KERNEL_OBJECT_POOL_SIZE、configSYSTEM_CALL_STACK_SIZE、
 *     configENABLE_ACCESS_CONTROL_LIST —— 均为 ARMv8-M 端口项目，
 *     RVDS/ARM_CM4F 端口不读取；保留只会误导。
 *   SMP：configRUN_MULTIPLE_PRIORITIES、configUSE_CORE_AFFINITY、
 *     configTASK_DEFAULT_CORE_AFFINITY、configUSE_TASK_PREEMPTION_DISABLE、
 *     configUSE_PASSIVE_IDLE_HOOK、configTIMER_SERVICE_TASK_CORE_AFFINITY、
 *     configIDLE_AFFINITY —— configNUMBER_OF_CORES = 1 时不参与编译。
 *   configENABLE_FPU：内核默认 1，本端口不读取（FPU 由 port.c 的 prvEnableVFP()
 *     在启动调度器时使能，与本宏无关），故不在此重复定义。 */

#endif /* FREERTOS_CONFIG_H */

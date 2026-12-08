工业物联网边缘网关（Demo 工程）— Middlewares 说明（FreeRTOS 部分）
================================================================================
更新日期：2026-11-08（T009/V1）
内核版本：FreeRTOS Kernel V11.3.1
适用目标：STM32F407ZGT6 / Keil AC5 V5.06 update 7 / MicroLIB / 标准外设库

--------------------------------------------------------------------------------
一、目录结构（工程实际使用的部分）
--------------------------------------------------------------------------------

  Middlewares/OS/inc/       内核头文件（扁平拷贝），含 FreeRTOS.h、task.h、
                            queue.h、list.h、timers.h、event_groups.h、
                            stream_buffer.h、semphr.h、portable.h、projdefs.h 等，
                            以及本工程使用的端口头 portmacro.h
  Middlewares/OS/src/       内核源文件：tasks.c、queue.c、list.c、timers.c、
                            event_groups.c、stream_buffer.c、croutine.c
  Middlewares/OS/port/      本板端口与堆实现：port.c、heap_1..5.c（工程只登记
                            port.c 与 heap_4.c）
  Middlewares/OS/FreeRTOS-Kernel/
                            完整上游仓库（含全部 portable 分支与 examples），
                            **仅作参考/比对用，未登记进 Keil 工程**，不参与编译。

  Include Path：..\Middlewares\OS\inc（已在工程中）
  工程分组：MiddleWares/OS/inc（头文件）、MiddleWares/OS/src（7 个 .c）、
            MiddleWares/OS/port（heap_4.c、port.c）

--------------------------------------------------------------------------------
二、端口与堆的选择依据
--------------------------------------------------------------------------------

  【端口】Middlewares/OS/port/port.c 与上游
    FreeRTOS-Kernel/portable/RVDS/ARM_CM4F/port.c 逐字节一致
    （SHA-256 28082A214CEB38F889109E28A101468B3D81D2CF9A3C5E564D81BEDD5291525B）。
    选择理由：RVDS 分支即 ARMCC(AC5) 的非嵌入汇编端口，含 FPU 上下文
    （vPortEnableVFP + LSPEN/ASPEN 懒保存），与本工程的 AC5 + 硬件 FPU 一致。
  【堆】heap_4.c（首次适配 + 相邻块合并，可释放），由 configTOTAL_HEAP_SIZE
    = 16 KB 限定在片内主 SRAM。
  【互斥】工程内只登记一份 port.c 与一份 heap_*.c；portable 目录下的其他分支
    不应加入工程，否则会出现重复符号（vPortSVCHandler、xPortPendSVHandler、
    xPortSysTickHandler、pvPortMalloc 等）。

--------------------------------------------------------------------------------
三、配置入口
--------------------------------------------------------------------------------

  User/FreeRTOSConfig.h（工程 User 分组内）是本板唯一配置：
    时钟      configCPU_CLOCK_HZ = SystemCoreClock（运行值 168 MHz）
    节拍      configTICK_RATE_HZ = 1000，TickType_t 为 32 位
    SysTick   configSYSTICK_CLOCK_HZ **故意不定义**，端口取内核时钟，
              重装载 = 168000000/1000 - 1 = 167999
    优先级    4 位实现；PendSV/SysTick = 0xF0；
              configMAX_SYSCALL_INTERRUPT_PRIORITY = 0x50（阈值 5）
    分配      动态分配 + heap_4，堆 16 KB；静态分配关闭
    钩子      configASSERT、vApplicationStackOverflowHook（模式 2）、
              vApplicationMallocFailedHook 全部启用，实现在 User/APP/APP.c
    关闭项    软件定时器、协程、tickless、运行统计、格式化统计、MPU/TrustZone/MVE

--------------------------------------------------------------------------------
四、异常与向量
--------------------------------------------------------------------------------

  User/FreeRTOSConfig.h 采用**直接映射**（4.1 第 D 段要求）：
      #define vPortSVCHandler      SVC_Handler
      #define xPortPendSVHandler   PendSV_Handler
      #define xPortSysTickHandler  SysTick_Handler
  于是 port.c 直接定义启动文件里的三个 [WEAK] 向量符号；
  User/stm32f4xx_it.c 中这三个函数的模板实现按用户要求**注释保留**（不参与编译，
  注释内注明取消注释会与 port.c 重复定义），stm32f4xx_it.h 中对应原型已移除。
  改动时注意：这三个名字只能有一处强定义，重复会在链接期报 symbol multiply defined。

--------------------------------------------------------------------------------
五、内存与代码预算（静态估算，非实测）
--------------------------------------------------------------------------------

  heap_4 堆：16384 B（.bss）
  需求：idle 任务 128 字栈（512 B）+ TCB；
        红/绿任务各 256 字栈（1024 B）+ TCB；
        合计约 2.9 KB（含 heap_4 块头），余量充足。
  本演示不创建队列、信号量、定时器任务（configUSE_TIMERS = 0）。
  实际 Code/RO/RW/ZI 与堆使用峰值需用户构建后从 Keil 或 Watch 读取，本文件不预填。

--------------------------------------------------------------------------------
六、验证状态
--------------------------------------------------------------------------------
  - 2026-11-08（T009/V1）：配置、端口映射、APP 任务与钩子由 DSH 实现并完成静态核对；
    **未构建、未烧录、未上板**（D-029）。因此“配置可用”“任务能跑起来”“灯按
    500/200 ms 互斥动作”目前都只是设计目标，不是实测结论。
  - 需要用户提供的证据：Rebuild 的 Error/Warning 计数；烧录后任务句柄与创建返回码
    为 pdPASS；g_app_red_count / g_app_green_count 持续增长；灯态互斥；
    周期约 500/200 ms；idle 任务可运行。
  - 已知兼容性风险（静态判断，需构建确认）：AC5 对 V11.3.1 源码的编译告警情况、
    configUSE_MINI_LIST_ITEM = 1 的严格别名假设、timers/croutine/stream_buffer
    等在关闭时形成空编译单元。若构建报错，按报错文件与宏逐项处理，不整体替换内核。

================================================================================

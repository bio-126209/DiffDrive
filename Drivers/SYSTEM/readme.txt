工业物联网边缘网关（Demo 工程）— Drivers/SYSTEM 模块说明
================================================================================
更新日期：2026-12-01（T021/V1：新增 usart/Usart3 与 ESP-01S 联网串口；T012/V1：取消 Gpio/BoardPins/Serial，恢复普通 C）
适用范围：本目录下实际存在、且已登记进 Keil 工程的模块。

说明
  本文件只描述磁盘上确实存在的实现，不把后续计划写成现有功能。
  2026-11-08（T009/V1）起，SysTick 的归属发生变化：内核节拍由 FreeRTOS 端口
  独占，本节“二”给出交接后的使用规则。
  2026-11-20（T012/V1）起取消 T011 的对象化：gpio/Gpio.c/.h、gpio/BoardPins.c/.h 与
  usart/Serial.c/.h 已删除（对象版整体由用户自备副本保存，本仓库不新增备份）。GPIO 端口、
  脚号、时钟、模式、复用与初始电平回到各 BSP 驱动自身的 .c 里，由局部宏 + 标准外设库直接配置；
  本目录只剩 delay、usart（Usart1/Uart5）与未入工程的 sys。


--------------------------------------------------------------------------------
一、目录与模块
--------------------------------------------------------------------------------

  路径                          内容                                  工程分组
  ------------------------------------------------------------------------------
  delay/SysTick.c/.h            1 ms 节拍 + ms/us 延时（轮询 SysTick）  Drivers/SYSTEM
  delay/Dwt.c/.h                DWT 周期计数 + ms/us 忙等延时           Drivers/SYSTEM
  usart/Usart1.c/.h             USART1（PA9/PA10）轮询后端 + printf/scanf 重定向
  usart/Uart5.c/.h              UART5（PD2/PC12）中断 FIFO 后端 + 1024 B FIFO
  usart/Usart6.c/.h             USART6（PC7/PC6）循环 DMA + 2048 B FIFO（IMU，T019）
  usart/Usart3.c/.h             USART3（PB10/PB11）循环 DMA + 2048 B FIFO + 512 B 发送环（ESP-01S，T021）
  sys/sys.c/.h                  旧模板宏定义                            未入工程

  Include Path：..\Drivers\SYSTEM\usart、..\Drivers\SYSTEM\delay
  （原 ..\Drivers\SYSTEM\gpio 随目录删除；..\Drivers\SYSTEM\sys 未加入，sys.c 未参与编译）

--------------------------------------------------------------------------------
二、时基归属（T009/V1 之后）
--------------------------------------------------------------------------------

  【SysTick：归 FreeRTOS 端口】
    User/FreeRTOSConfig.h 直接映射 xPortSysTickHandler -> SysTick_Handler，
    端口在 xPortStartScheduler() 内配置：CLKSOURCE=1（内核时钟）、
    LOAD = 168000000 / 1000 - 1 = 167999，即 1 tick = 1 ms；
    PendSV 与 SysTick 都设为最低逻辑优先级（字节 0xF0）。
    User/stm32f4xx_it.c **不再**定义 SysTick_Handler，也不再调用 SysTick_ISR()。
    因此下列接口在 RTOS 入口下不可使用（会与内核争用 SysTick 或读出错误节拍）：
      SysTick_Init()、SysTick_DelayMs()、SysTick_DelayUs()、SysTick_GetMs()、
      SysTick_GetTick()、main.h 的 delay_init()/delay_ms()/delay_us()/delay_get_ms()
    这些接口的实现与文件仍保留在工程里（供历史测试入口复用），只是当前 main 不调用。
    需要节拍等待时一律用 vTaskDelay()/xTaskDelayUntil() + pdMS_TO_TICKS()。

  【DWT：与内核无关，可按需使用】
    Dwt_Init() / Dwt_DelayUs() / Dwt_DelayMs() / Dwt_GetCycles() 只用 DWT 周期计数器，
    不占用任何中断与时基，RTOS 入口下仍可调用。但它是有界忙等（占住 CPU），
    应只用于微秒级、极短且不可让出的场合；毫秒级等待请用 vTaskDelay()。
    当前 main 不调用 Dwt_Init()：EncoderC、Key、DHT11 等依赖 DWT 的驱动本轮都不运行，
    后续任务启用它们时必须先 Dwt_Init()。

  【结论】当前固件只有一套内核时基（FreeRTOS SysTick，1000 Hz）；
    SysTick.c 中的 SysTick_ISR() 已无调用者，属于保留代码。

--------------------------------------------------------------------------------
三、GPIO 配置归属（T012/V1：无共享 GPIO 层）
--------------------------------------------------------------------------------

  现状：本目录不再有 gpio/ 子目录，也不再提供通用 GPIO 函数。片上引脚的时钟、脚号、
  模式、复用号、上下拉、输出类型、速度与初始电平全部写在**使用它的 BSP 驱动 .c 内**，
  以文件作用域宏 + 标准外设库直接完成，例如：

    Led1.c    LED1_PORT/LED1_PIN/LED1_GPIO_CLK + LED1_LEVEL_ON/OFF（低有效）
    Key0.c    KEY0_PORT/KEY0_PIN/KEY0_GPIO_CLK + KEY0_DEBOUNCE_MS
    DHT11.c   DHT11_PORT/DHT11_PIN/DHT11_GPIO_CLK（开漏 + 上拉，总线释放态为高）
    MotorC.c  PWM/CIN1/CIN2/STBY 四组宏，PSC=167、ARR=99
    EncoderC.c ENC_A/ENC_B/ENC_CS 与 TIM3 编码器模式参数
    Usart1.c  USART1_TX/RX 的端口、脚号、PinSource、AF、USART 时钟
    Uart5.c   UART5_RX/TX 同上（TX 脚按原预留配置，不启用发送）

  规则：
    - 每个驱动只配置自己用到的引脚与自己的端口时钟，不复位端口，不影响同端口其他脚；
    - 读引脚一律读 IDR（GPIO_ReadInputDataBit），不读 ODR 锁存；
    - 初始电平在 GPIO_Init 之前用 GPIO_SetBits/ResetBits 预置，避免初始化瞬间抖动
      （LED 先置灭、电机 STBY 与 CIN1/CIN2 先置低、编码器片选先置高）；
    - 新增引脚：在对应驱动的 .c 顶部加宏并配置；不要为单个引脚再加回公共描述层。


--------------------------------------------------------------------------------
四、Usart1（调试串口，PA9/PA10）
--------------------------------------------------------------------------------

  接口：Usart1_Init(baud)、SendByte、SendBuf、SendString、ReceiveByte、
        ReceiveByteWait、Flush、ReadLine、SetEcho/GetEcho，并重定向 fputc/fgetc
        （MicroLIB 下 printf/scanf 可用）。
  接线：PA9=TX、PA10=RX，板载 USB_UART 需插 P10 跳线帽；默认 115200-8N1。
  实现（T012/V1）：普通 C 模块。PA9/PA10 的复用配置在 Usart1_Init 内直接用
        GPIO_Init + GPIO_PinAFConfig 完成；echo 开关与“上一个字符是否 CR”两个状态
        是 Usart1.c 内的文件作用域 static 变量（s_usart1_echo、s_usart1_echo_last_cr），
        由 Usart1_SetEcho/GetEcho 访问，无实例指针与操作表。
  约束：printf 的字符串里只能放 ASCII（中文字面量在 AC5 下触发 #870-D 警告）。
  当前状态：T009/V1 的 main 不初始化 USART1，因此本模块本轮不运行；
        历史 T008/V2 的 G60 转发入口曾使用它，证据见 Drivers/BSP/readme.txt 第十节。

--------------------------------------------------------------------------------
五、Uart5（G60 GNSS 原始 NMEA 接收，PD2/PC12）
--------------------------------------------------------------------------------

  接口：Uart5_Init()、Uart5_Read(dst, cap)（非阻塞，单次 ≤64 B）、
        Uart5_IrqHandler()（由 User/stm32f4xx_it.c 的 UART5_IRQHandler 转交）、
        Uart5_GetStats()。
  实现（T012/V1）：普通 C 模块，接口固定为 Uart5_Init(baudrate)/Read/GetStats/
        IrqHandler。FIFO 本体（s_uart5_fifo）、1 KiB 静态存储与统计体
        （s_uart5_stats）都是文件作用域 static；中断服务不带 self 参数，直接引用本文件
        状态。**无发送接口**：不再有“可写返回 0”的契约，调用方也就不需要运行期判断。
        波特率按入参配置，实际对接 G60 用 9600-8N1 仅接收。
  缓冲：1024 B 静态存储复用 CircleBuffer，有效容量 1023 B；满时丢新字节并计数。
  优先级：NVIC 抢占 1 / 子 0，在 NVIC_PriorityGroup_4 下 IP 字节 = 0x10。
  约束：该优先级数值（1）低于 configMAX_SYSCALL_INTERRUPT_PRIORITY（5），
        因此该 ISR 内**不得**调用任何 FreeRTOS API（当前实现也不调用）。
        若后续需要在其中唤醒任务，必须把优先级改为 ≥5 并使用 FromISR 接口。
  当前状态：T009/V1 的 main 不调用 Uart5_Init()，接收中断保持关闭；
        驱动、ISR 与历史证据（两段约 60 s 原始日志）按 T008/V2 范围保留。

--------------------------------------------------------------------------------
六、Usart3（ESP-01S 联网串口，PB10/PB11）
--------------------------------------------------------------------------------

  接口：Usart3_Init(baud)、Usart3_IsReady()、Usart3_Read(dst, cap)（非阻塞，单次 ≤128 B）、
        Usart3_Write(src, len)（非阻塞，返回实际接受的字节数）、Usart3_TxPending()、
        Usart3_GetStats()、Usart3_ResetStats()、
        Usart3_IrqHandler()（由 User/stm32f4xx_it.c 的 USART3_IRQHandler 与
        DMA1_Stream1_IRQHandler 两个向量共同转交）。
  接线：PB10=TX（AF7）接 ESP-01S RX，PB11=RX（AF7）接 ESP-01S TX，115200-8N1 无流控；
        必须走 P2 隔离板的 MCU TTL 侧，不能接板载 RS232 电平端。
  接收：DMA1_Stream1/Channel4 循环缓冲 512 B + 软件 FIFO 2048 B（CircleBuffer）。
        解析层用“已消费位置”游标在 HT/TC/IDLE 三处统一搬运，跨数组尾部按两段搬，
        第一段整段写入才搬第二段，FIFO 满丢新字节并计入 drop_full。
  发送：512 B 环缓冲 + TXE 中断按需开关（缓冲空时关中断，不空转）；只区分 TXE 与 TC，
        不在中断里忙等。
  标志清除：F407 没有 USART_ICR 寄存器，ORE/FE/NE/PE 与 IDLE 一律靠“读 SR 再读 DR”清除；
        若 IDLE 到来时 RXNE=1 且 DMA 仍在运行，则故意不读 DR（否则会从 DMA 手里抢走一个
        字节），保留标志让中断再进一次，并计入 ev_idle_busy。
  优先级：USART3 与 DMA1_Stream1 同为抢占 6 / 子 0（NVIC_PriorityGroup_4，IP 字节 0x60），
        低于 configMAX_SYSCALL_INTERRUPT_PRIORITY(5)，因此 FromISR 通知是安全的，
        且两个向量不会互相嵌套。
  资源：静态 RAM 512+2048+512 B 接收/发送缓冲 + 统计体，全部主 SRAM（不进 CCM）。
        与 USART1(PA9/PA10)、USART6(PC7+DMA2_Stream1)、UART5(PC12/PD2) 无引脚或 DMA 冲突。
  上层：Drivers/BSP/ESP01S/ESP01S.c 把字节流切成行/URC/SUB 载荷，
        User/APP/app_Net.c 跑入网与 MQTT 状态机；本驱动不知道 AT 的存在。
  当前状态：T021/V1 已实现并登记进工程（Drivers/SYSTEM 分组），
        由 APP.h 的 APP_NET_ENABLE（默认 1）统一开关；宏为 0 时本驱动不被调用。

--------------------------------------------------------------------------------
七、验证状态
--------------------------------------------------------------------------------
  - delay 两个驱动：T002 期间做过逻辑分析仪测量（基线/DWT/SysTick 六组，见联调附录 B），
    其测量入口 main 已删除，当前不可复现；本轮未再测。
  - Usart1：用户 2026-11-04 反馈 USART1 调试已验证、没有问题（未提供配置与日志）。
  - Uart5：T008/V2 有用户构建 0 Error/0 Warning 与 DSH 两段约 60 s 原始日志证据；
    T008-R01（NVIC 分组）修正后未再构建，正式复审待进行。
  - 本文件所述“RTOS 入口下不得用 SysTick 延时”属静态结论（T009/V1），
    未经上板验证；上板验证项见联调 4.1 第 F 段，由用户执行。
  - T011/V1（2026-11-11，DSH）：Gpio/BoardPins/Serial 与 Usart1/Uart5 的基类化改动
    只做了代码核对与工程登记检查（`[xml]` 解析通过、124 条 FilePath 无重复、
    IncludePath 含 ..\Drivers\SYSTEM\gpio），**未编译、未烧录**；该架构已由 T012/V1 取代。
  - T012/V1（2026-11-20，DSH）：删除 gpio/ 与 Serial.c/.h，Usart1/Uart5 改普通 C。
    静态核对：本目录内 `Serial_t|Serial_Ops_t|_Ops|Gpio_Pin_t|BoardPin_|g_usart1|g_uart5`
    零命中；驱动内部不再有 self 参数；UART5 中断转发签名（Uart5_IrqHandler(void)）与
    User/stm32f4xx_it.c 一致。**未编译、未烧录**，构建与回归由用户执行，见联调 4.2 与附录 Z。
  - T021/V1（2026-12-01，DSH）：新增 usart/Usart3.c/.h（USART3 + DMA1_Stream1/Ch4 循环 +
    2048 B FIFO + 512 B 发送环，PB10/PB11 AF7），并配套 Drivers/BSP/ESP01S/ESP01S 与
    User/APP/app_Net。静态核对：全工程无第二处 USART3/DMA1_Stream1 引用，PB10/PB11 此前
    未被任何驱动占用，NVIC 6/0 与既有两个接收驱动一致，it.c 两个向量已转交
    Usart3_IrqHandler() 并唤醒网络任务；uvprojx 已登记（IncludePath 加 ..\Drivers\BSP\ESP01S）。
    **未构建、未烧录、未接模块**（D-029）：Error/Warning 计数、波特率误差、DMA/IDLE 搬运、
    FIFO 溢出计数的实际表现全部待用户验证。
  - T021/V1 构建证据（2026-12-01 20:26 用户 Rebuild，日志 Projects/Objects/Demo.build_log.htm）：
    1 Error / 18 Warning。错误为 `app_Net.c(57): #5 cannot open source input file "ESP01S.h"`，
    原因是 DSH 把 `..\Drivers\BSP\ESP01S` 写进了 uvprojx 里不生效的 TargetCommonOption
    IncludePath，C 编译器真正读取的 TargetArmAds/Cads 仍是旧 18 条；已修正为 Cads 节点
    （19 条），未重新构建。18 条告警全部来自 LVGL 第三方，与本轮代码无关。

================================================================================

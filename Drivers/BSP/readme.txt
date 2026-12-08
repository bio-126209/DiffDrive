工业物联网边缘网关（Demo 工程）— Drivers/BSP 模块说明
================================================================================
更新日期：2026-11-30（T020/V1：电机逻辑路由 A/D 改名 B/C，MCU 引脚与 TIM9 不变；T019/V1：IMU USART6 循环 DMA 与 YIS 协议解析；T018：LVGL v8.3.11 界面任务；T017/V2：TFTLCD 屏幕驱动与上电自检任务；T015/V1：四键电机开环测试任务与 KeyUp；T014/V1：Motor B/C 双路、双编码器、PID 公共模块）
适用范围：本目录下当前实际存在、且已实现的模块。

说明
  本文件只描述磁盘上确实存在的模块。T025/V1 起 RMC/GGA 解析与 GNSS 接收任务已有
  代码（Drivers/BSP/GNSS/ 与 User/APP/app_Gnss.c），但按 D-029 未构建、未烧录、
  未上板，属“已实现未验证”。仍未实现、只作为后续计划：G60 配置命令下发（协议文档里的
  CASIC 部分 G60 不支持，不据此实现）、屏幕与服务器对 GNSS 数据的接入。DHT11 自 T003 起已实际
  存在（Drivers/BSP/DHT11/），并已由用户上板验证（737 帧 0 失败，见第四节）。
  FreeRTOS 自 T009/V1 起已接入（配置在 User/FreeRTOSConfig.h，任务在 User/APP/），
  当前 main 入口为 RTOS 双灯任务；T018 起另有一个 LVGL 界面任务（见第十一节）。
  2026-11-20（T012/V1）起取消 T011 的静态对象 + 操作表：设备基类、首成员继承、
  self 参数与运行时分派全部删除，本目录回到“模块 .c/.h + 公开函数 + 文件内 static 状态”。
  引脚、端口时钟、复用号与有效电平重新写在各模块自己的 .c 内，读写直接用标准外设库；
  各节原有的接口名与返回语义不变，只是不再经过实例指针与操作表。


  例外说明：UART5 接收驱动属 SYSTEM 层，文件在 Drivers/SYSTEM/usart/，
  但复用本目录的 CircleBuffer，接口与接线见第九节。

--------------------------------------------------------------------------------
一、模块清单
--------------------------------------------------------------------------------

  模块            位置                                        类型
  --------------------------------------------------------------------------
  Led1            Drivers/BSP/Led/Led1.c  Led1.h              GPIO 驱动
  Led2            Drivers/BSP/Led/Led2.c  Led2.h              GPIO 驱动
  Key0            Drivers/BSP/Key/Key0.c  Key0.h              按键输入驱动
  Key1            Drivers/BSP/Key/Key1.c  Key1.h              按键输入驱动
  Key2            Drivers/BSP/Key/Key2.c  Key2.h              按键输入驱动
  KeyUp           Drivers/BSP/Key/KeyUp.c  KeyUp.h            按键输入驱动（PA0，高电平有效）
  CircleBuffer    Drivers/BSP/Circle Buffer/CircleBuffer.c/.h  纯软件字节 FIFO
  DHT11           Drivers/BSP/DHT11/DHT11.c  DHT11.h          单总线传感器驱动
  Motor           Drivers/BSP/Motor/Motor.c  Motor.h           直流电机 B/C 双路开环驱动（TIM9_CH1/CH2 PWM）
  EncoderB        Drivers/BSP/Motor/EncoderB.c  EncoderB.h    B 路增量编码器测速（TIM4 编码器模式，T020/V1 由 EncoderA 改名）
  EncoderC        Drivers/BSP/Motor/EncoderC.c  EncoderC.h    C 路增量编码器测速（TIM3 编码器模式，T020/V1 覆盖旧 EncoderC）
  PID             Drivers/BSP/PID/PID.c  PID.h               位置式 PID 公共算法（纯软件，无实例）
  LCD             Drivers/BSP/LCD/lcd.c  lcd.h      FSMC 16 位 8080 屏驱动（含 lcd_ex.c/lcdfont.h）
  Imu             Drivers/BSP/IMU/Imu.c  Imu.h                 YIS 协议解析（纯软件，无硬件依赖，T019）
  Gnss            Drivers/BSP/GNSS/Gnss.c  Gnss.h              NMEA0183 RMC/GGA 解析（纯软件，无硬件依赖，T025）
  ESP01S      Drivers/BSP/ESP01S/ESP01S.c/.h           ESP-01S 流式 AT 解析 + 单事务 + RAW 发布（T021）
  LVGL            Middlewares/LVGL/LVGL/（拍平树）          第三方 GUI 库 v8.3.11（不是本目录模块，见第十一节）

  工程分组：以上源文件属于 Keil 分组 Drivers/BSP。
  Include Path：..\Drivers\BSP\Led、..\Drivers\BSP\Key、..\Drivers\BSP\Circle Buffer、
  ..\Drivers\BSP\DHT11、..\Drivers\BSP\Motor、..\Drivers\BSP\PID、..\Drivers\BSP\IMU、
  ..\Drivers\BSP\LCD、..\Drivers\BSP\ESP01S

  【模块形态与文件内状态（T012/V1）】

  模块            公开接口（头文件只放这些声明）              文件作用域 static 状态
  ------------------------------------------------------------------------------------------
  Led1/Led2       Led1_Init/On/Off/Toggle/IsOn              无（灯态由 IDR 读回，不缓存）
  Key0/1/2        KeyN_Init/Scan/IsPressed/ReadRaw             s_keyN_pressed
  KeyUp           KeyUp_Init/ReadRaw                         无（电平直读，不缓存）
  DHT11           DHT11_Init/Read/GetStats                   s_dht11_stats
  Motor           Motor_Init/SafeOff/Enable/Disable/AllOff/IsReady/IsEnabled + MotorB_*/MotorC_*  s_motor_b_duty/c_duty/pwm_ready/enabled
  EncoderB        EncoderB_Init/ReadSpeed                     s_enc_b_last_cycles/last_cnt/have_base
  EncoderC        EncoderC_Init/ReadSpeed                     s_enc_c_last_cycles/last_cnt/have_base
  PID             PID_Init/Reset/Calculate                    由调用方传入 PID_t
  LCD             lcd_init/lcd_clear/lcd_draw_point/line/rectangle/circle/fill/show_string/show_num  lcddev、g_point_color/g_back_color（源例程保留的全局，见第十节）
  LVGL            lv_init/lv_disp_drv_register/lv_timer_handler 等（库自带，非本工程命名）  库内 lv_mem 池 32 KB + s_lvgl_buf（见第十一节）
  CircleBuffer    CircleBuffer_Init/Reset/Write/Read/GetUsed  由调用方传入 CircleBuffer_t
  Imu             Imu_Init/Reset/Feed/GetLatest/GetStats/SelfTest  s_buf/s_len/s_latest/s_stats/tid（见第十三节）

  规则：
    - 头文件只给 typedef、标定宏与函数声明；端口、脚号、复用号、上下拉、速度、
      初始电平和消抖/超时参数只写在对应 .c 的局部宏里。
    - 运行状态（按键确认态、占空比缓存、编码器基准、传感器统计）是 .c 内的 static，
      不导出、不提供 getter/setter 之外的入口，因此同名模块之间互不影响。
    - GPIO 初始化一律“先置初始电平、再 GPIO_Init”，只配置本模块用到的脚；
      读引脚用 GPIO_ReadInputDataBit（IDR），写用 GPIO_SetBits/ResetBits（BSRR 单位位）。
    - 新增同类通道：复制对应模块 .c/.h 并改局部宏，不引入基类或描述层。

--------------------------------------------------------------------------------
二、Led1 / Led2
--------------------------------------------------------------------------------

【映射关系】软件编号与板上丝印不同，不要混用：
  Led1 -> 板上丝印 DS0 -> 红色 LED -> PF9
  Led2 -> 板上丝印 DS1 -> 绿色 LED -> PF10

【有效电平】低电平点亮，高电平熄灭。
  VCC3.3 -> 510R 限流电阻 -> LED -> 引脚，因此引脚输出低电平时导通点亮。
  板上蓝色 PWR/SYS 电源灯由硬件常亮，不受软件控制，也不属于本模块。

【资源占用】只用 GPIOF 的两个引脚（PF9、PF10）与 GPIOF 的 AHB1 时钟。
  两灯共享 GPIOF 时钟，重复使能无害；各自只配置自己的引脚。写入隔离按接口区分，
  Init/On/Off/Toggle 都只操作自身引脚：Toggle 先回读自身输出位，再用 GPIO_SetBits/
  ResetBits 只写自身 BSRR 位，不整端口回写 ODR（T001-R01/P2 已修正并于2026-11-05通过Codex复审）。

【文件与职责】
  Led1.c/.h  只负责 PF9；Led2.c/.h 只负责 PF10。
  两组驱动互不 include、互不调用，可以独立初始化与使用。
  .h 只暴露接口声明与契约，不暴露端口、引脚、时钟或寄存器宏。

【依赖】仅依赖标准外设库（stm32f4xx.h 提供 GPIO_Init / SetBits / ResetBits /
  ReadOutputDataBit / RCC_AHB1PeriphClockCmd）。不依赖 main.h、串口、printf、
  SysTick、DWT、FreeRTOS 或 LVGL，驱动内不延时、不打印、不启动任务。

【初始化与调用顺序】
  1) 先调用各自 Init（可重复调用，重复 Init 会重新配置并回到“熄灭”）
  2) 再调用 On / Off / Toggle
  Init 会先把输出锁存预置为高电平（熄灭），再切换到输出模式，
  以避免初始化瞬间出现一次意外点亮。

【公开接口】共 8 个，两灯各 4 个，语义完全对称：

  void Led1_Init(void);     使能 GPIOF 时钟，配置 PF9 为推挽输出；返回时 DS0 熄灭
  void Led1_On(void);       点亮 DS0（PF9 输出低电平）；连续调用保持点亮
  void Led1_Off(void);      熄灭 DS0（PF9 输出高电平）；连续调用保持熄灭
  void Led1_Toggle(void);   翻转 DS0；连续调用两次恢复原状态

  void Led2_Init(void);     使能 GPIOF 时钟，配置 PF10 为推挽输出；返回时 DS1 熄灭
  void Led2_On(void);       点亮 DS1（PF10 输出低电平）
  void Led2_Off(void);      熄灭 DS1（PF10 输出高电平）
  void Led2_Toggle(void);   翻转 DS1

  以上接口均为 void、无参数、无返回值。
  On/Off 是幂等的；Toggle 回读自身输出位后用 BSRR 单脚写入，不保存软件灯态。
  单引脚写入隔离按联调第 7 节 T001/V2 已修正；同一引脚的并发 Toggle 仍由调用方串行化。

【已验证 / 未验证】
  Led1/Led2 的 GPIO 驱动与 7 阶段灯效演示已由用户于 2026-11-01 烧录上板确认，
  结论为“没问题”（未逐阶段给出细节记录）。
  2026-11-04 起 User/main.c 曾精简为 DHT11 采样演示，两灯不再被调用；
  2026-11-05 T004/V1 又把 main 改为按键控制 LED，两灯重新被 main 调用（只调 On/Off）；
  2026-11-06 T005/V1 把 main 改为按键控 Motor-C，两灯再次不被调用，驱动实现未改动；
  模式 1/2（延时测量、FIFO 自检）的 main 编排早已按用户要求删除。
  2026-11-05 T001-R01 修正了 Toggle 的写入方式（回读自身输出位 + BSRR 单脚写入），
  Codex已复审通过，R01关闭。用户烧录隔离测试固件、DSH采集约5.079 s，
  PF10共50789个边沿；Codex复算相邻翻转间隔99~101 us，未发现漏翻转迹象。
  PF9相邻翻转间隔约20.88 us，同向边沿周期约41.76 us；验证配置与原始证据见联调附录D。
  新构建Error/Warning计数未提供；同一引脚并发、Init/On/Off和两次Toggle恢复的
  本次独立上板记录未补充，相关源码语义已静态核对，既有历史测试按原范围保留。

【在 FreeRTOS 任务中使用（T009/V1）】
  驱动本身仍不 include 任何 OS 头文件、不加锁、不阻塞，任务化只在应用层完成：
    - 红灯任务（500 ms）：Led2_Off() 后 Led1_Toggle()
    - 绿灯任务（200 ms）：Led1_Off() 后 Led2_Toggle()
  两次调用整体放在 taskENTER_CRITICAL()/taskEXIT_CRITICAL() 之间，因此
  “关另一灯 + 翻转自身”对两灯是原子的，任意时刻至多一颗可控灯亮。
  500/200 ms 是动作触发周期；互斥会使当前灯提前熄灭，单次亮灯时长由两次动作的
  交互决定，不是固定 500/200 ms 的亮灯时间。
  Toggle 依赖驱动读回自身输出位（无软件灯态），所以“被对方关掉后再翻转”不会出现
  灯态与任务私有状态失配的问题。
  本批两任务同优先级（1），同刻到期时按调度顺序执行，最终灯态依实际顺序记录。

--------------------------------------------------------------------------------
三、CircleBuffer（纯软件字节 FIFO）
--------------------------------------------------------------------------------

【定位】存放在 Drivers/BSP 下的纯软件组件，没有 GPIO、没有引脚、不占用任何
  外设或中断。只 include 标准 C 头文件（stdint.h / stddef.h / string.h），
  不 include main.h、STM32 库、DMA、串口、LED、延时或 OS 头文件。
  便于单独阅读、单独验证，也便于以后被 DMA 适配层调用。

【本轮范围】只实现可独立验证的内存 FIFO。DMA 适配层（把 GetWriteSpan 得到的
  区域交给硬件、传输完成后调用 CommitWrite）属于后续任务。
  本模块不追踪 DMA 状态、不启动传输、不做缓存维护，也不声明 DMA 链路已打通。

【容量模型】
  调用方提供 N 字节存储和长度 N，预留 1 个槽用于区分“满”和“空”，
  因此有效容量 = N - 1。要求 N >= 2，不要求是 2 的幂。
  恒有：GetUsed() + GetFree() == N - 1。

【实例与存储的生存期】
  实例对象（CircleBuffer_t）与字节存储都由调用方提供，模块内部不做任何
  动态内存分配，也没有单例全局缓冲。存储可以放在静态区、栈或指定的内存段，
  其生存期必须覆盖实例的使用期；模块不会释放、也不会清零整块存储。
  实例结构体为了支持静态分配而公开，但其字段属于模块内部状态，
  调用方不得直接读写 head/size/tail 等字段，只能通过接口访问。

【满 / 空 / 部分读写的行为】
  空：读返回 0。满：写返回 0，且不覆盖尚未被读走的旧数据。
  部分完成：Write / Read 允许只处理一部分并返回实际字节数，
  不会因为空间不足或可读数据不足而报错。
  需要“整帧原子写入”的调用方，必须先查询 GetFree 并自行拆帧，
  本模块不提供帧边界、不校验内容、不加分隔符。

【DMA 提交边界（接口契约，不是现有功能）】
  GetWriteSpan 返回当前头部连续可写区域的指针与长度，不移动写索引。
  调用方只应向该区域写入不超过返回长度的有效数据，然后在数据真正就绪
  （若是 DMA，则等传输完成）之后调用 CommitWrite 公布。
  DMA 未完成就提交会读到未就绪数据。本模块不追踪 DMA 状态，
  也不承诺事务式预留；同一生产者不能在 GetWriteSpan 与 CommitWrite 之间
  交叉调用 Write / Reset，或启动第二个写入。

【并发限制】
  非线程安全。生产者与消费者的互斥、以及“何时可以 Reset”都由调用方负责。
  模块不加锁、不关中断，也不因为字段是普通变量就宣称支持任务/ISR/DMA
  无锁并发。禁止在中断和任务中同时无保护地访问同一个实例。
  将来若要求单生产者单消费者或多任务访问，需要另行审查索引发布顺序、
  临界区与内存屏障。

【源/目标缓冲限制】
  Write 的 src、Read 的 dst 都不得与实例内部存储重叠，否则结果未定义。

【公开接口】
  uint8_t  CircleBuffer_Init(CircleBuffer_t *cb, uint8_t *storage, uint32_t size);
      绑定实例与外部存储。cb/storage 为 NULL 或 size < 2 时返回 0，
      并把实例置为“不可用”。成功返回 1。可重复调用（会丢弃原有数据）。
  void     CircleBuffer_Reset(CircleBuffer_t *cb);
      清空索引，不释放、不清零存储。仅在生产者、消费者和 DMA 都停止时调用。
  uint32_t CircleBuffer_GetUsed(const CircleBuffer_t *cb);
      当前可读字节数；不可用返回 0。
  uint32_t CircleBuffer_GetFree(const CircleBuffer_t *cb);
      当前可写字节数 = (N-1) - GetUsed()；不可用返回 0。
  uint32_t CircleBuffer_Write(CircleBuffer_t *cb, const uint8_t *src, uint32_t len);
      写入并返回实际写入字节数（可能小于 len，满时 0）。可能分两段跨数组尾部。
  uint32_t CircleBuffer_Read(CircleBuffer_t *cb, uint8_t *dst, uint32_t cap);
      按 FIFO 顺序读取并返回实际读出字节数（可能小于 cap，空时 0）。
  uint8_t *CircleBuffer_GetWriteSpan(CircleBuffer_t *cb, uint32_t *span_len);
      返回头部连续可写区首地址并写回长度；满 / 不可用 / span_len 为 NULL 时
      返回 NULL 且 *span_len 置 0。不移动写索引。
  uint8_t  CircleBuffer_CommitWrite(CircleBuffer_t *cb, uint32_t len);
      公布已写入区域的字节。成功 1；不可用、或 len 超出当前连续可写范围时 0
      且不改变索引。len == 0 视为成功且不做改动。

  长度与容量统一用 uint32_t。零长度操作不读写内存；
  空指针或不可用实例一律安全返回 0 / NULL，不会进临界区崩溃。

【最小用法】
  static uint8_t        store[64];
  static CircleBuffer_t cb;

  if (CircleBuffer_Init(&cb, store, sizeof(store)) == 0U) { /* 初始化失败 */ }

  (void)CircleBuffer_Write(&cb, data, len);          /* 生产者：写入 */
  n = CircleBuffer_Read(&cb, buf, sizeof(buf));      /* 消费者：读取 */

  多条生产者/消费者同时访问时，先在调用方加好互斥再使用。

【已验证 / 未验证】
  2026-11-05 Codex 已审当前八个接口，约定串行访问与缓冲不重叠条件下静态通过。
  接口与边界用例已编写；53 项自检曾于 2026-11-02 由用户上板跑通（Watch
  done=1/checks=53/fails=0，证据见联调附录 B）。
  该自检代码随后按用户要求从 User/main.c 删除（main 现状见第十二节），
  工程里不再有可运行的 FIFO 自检入口；模块本身与接口未改动。
  DMA 相关能力仅提供内存侧接口，未接硬件、未验证。

--------------------------------------------------------------------------------
四、DHT11（PG9 单总线温湿度传感器）
--------------------------------------------------------------------------------

【定位】单实例、同步、有界读取的驱动。端口/引脚、协议与时序细节只在 DHT11.c，
  DHT11.h 只暴露类型与两个接口。驱动只依赖标准外设库与 Dwt.h；不 include main.h、
  串口、LED、OS 或 LVGL，不用 malloc，不做多实例框架或通用总线抽象。

【接线（按实物丝印）】VCC -> 3.3V；GND -> 开发板 GND；I/O -> PG9（P9.12 或 U19
  的 DQ 网络）；NC 悬空。
  PG9 网络已有板载 R75 = 4.7k 上拉到 3.3V，不需要再外加；不安装 P3 摄像头/OLED
  （PG9 与 OV_PWDN 共用网络）。不要按早先裸件的 1/2/3/4 脚序直接插 U19。

【电气方式】PG9 配成开漏输出 + 上拉，只用 BSRR 置位/复位操作自己这一个引脚：
  复位 ODR = 拉低总线；置位 ODR = 释放（高阻，由 R75 上拉）。
  全程没有推挽主动拉高的时刻，不会与传感器对顶。
  开漏输出模式下 GPIO 的输入通路仍然有效，直接读 IDR 就是总线真实电平，
  因此接收期间不需要来回切换输入/输出模式（少一次模式切换与切换窗口）。
  初始化先预置“释放”再切输出模式，不会在初始化瞬间主动拉低；
  只配置 PG9，不整端口写 GPIOG 的其他引脚。

【时序依据与超时（2026-12-06 重做：TIM6 硬件定时 + EXTI9 边沿捕获）】
  数据手册 V1.3（PDF 第 5~8 页）：起始低电平 18~30 ms（实现取 20 ms）；
  响应低/高典型 80/80 us；每位起始低 50 us，位高 23~27 us 记 0、68~74 us 记 1；
  位判定阈值取 50 us（DHT11_BIT_ONE_MIN_US = 50），落在两者中间。
  实现：
    1) 起始低电平不靠任何软件延时：任务上下文拉低 DQ 后启动 TIM6 一次性计时
       （分频到 1 MHz，预分频由 RCC_GetClocksFreq 现算，不写死 84 MHz），
       到点由 TIM6 中断释放总线。物理脉宽只由定时器决定，任务抢占与 tick
       抖动都改变不了它。
       现场教训：过渡版本改成“挂起调度 + DWT 忙等”，在 IMU/WiFi 打开后实测
       起始低电平被拉到 29~40 ms（面板 W=28997~30000+），DHT11 按协议直接
       不应答（A=12000），且“只开 IMU 就复现”。这是改用硬件定时的直接原因。
    2) 40 bit 由 EXTI9 双边沿捕获：中断里只读 DWT 时间戳、写边沿表、推进状态机，
       不做解析、不打印、不调用 FreeRTOS API。帧尾用 600 us 静默看门狗判定
       （帧内边沿间距最大约 90 us），末位为 0 时第 42 个下降沿即收尾。
    3) 不再关中断 3~5 ms：UART5 是 RXNE 接收，9600 8N1 约 1.04 ms 一个字节，
       整帧关中断会让它硬件溢出（T026-R02）。现在的接收窗口中断全程照常响应。
    4) DHT11_Read() 只发起 + 轮询：每 1 ms 通过 SetWaitFn 让出 CPU
       （RTOS 下传 vTaskDelay 包装），总上限 60 ms，没有 vTaskSuspendAll、
       没有忙等循环。事务期间寄存器默认全部在 600 us 看门狗内自愈。
    5) 超时是“终止”而不是“继续解析”（T026-R03，2026-12-06）：
       总超时或帧内静默超时发生时，先把状态置 TIMEOUT，再停 EXTI、
       停 TIM6，并由 D11_StopCapture() 主动释放 DQ；返回 DHT11_STATUS_TIMEOUT，
       不调用解析、不改写 *out、不计 ok_count，只记 error_count 与 stage=4。
       旧版本只置状态仍继续解析，会把半帧当帧解析、也可能让 MCU 一直拉住总线，
       下一次事务必然失败。
    6) W（start_low_us）的测点在“真正放开 DQ 之后”（T026-R03）：
       TIM6 中断里先 D11_ReleaseBus() 再取 DWT 时间戳。
       ISR 与 GPIO 写入之间仍有几个周期的中断/写口延迟，如实计入，
       不宣称是硬件比较输出；60 ms 总上限也只是检查截止，不是返回时间的保证。
    7) A（ack_delay_us）只在“应答的那个下降沿”记录一次（T026-R08）：
       条件是 nfall==1 且 nrise==0。旧写法只判 nfall==1，
       紧随其后的应答上升沿会再覆盖一次，使 A 变成约 98 us 而不是真实的 ~15 us。
  中断优先级：EXTI9_5 与 TIM6_DAC 都取抢占 3 / 子 0；UART5 是抢占 1（更高），
  因此 DHT 的短中断不会顶掉串口接收。
  失败诊断（DHT11_GetStats，面板/Watch 可见）：
    stage 1 = 12 ms 内没有任何下降沿（模块未接/无供电/损坏）；
    stage 2 = 边沿不足或应答低电平不在 30~200 us；
    stage 3 = 40 bit 收齐但校验和不符；
    stage 4 = 事务超时（总超时或帧内静默超时），未解析，DQ 已释放。
    fall_count/rise_count：41/41 或 42/42 表示收齐 40 bit；
    ack_delay_us：释放到应答下降沿的实测延迟（=12000 表示没等到）；
    start_low_us：TIM6 中断里记录的起始低电平实测宽度（正常 20000）；
    ack_low_us/ack_high_us：应答低/高宽度（正常约 80/80）。
  critical_us_last/max 两个字段保留但恒为 0：本版本不再屏蔽中断，值已无意义。
  统计的写入者与读者（T026-R05，2026-12-06）：中断只写 s_isr_start_low_us /
  s_isr_ack_delay_us 两个工作字段；DHT11_Stats_t 只由任务在事务收尾时写；
  DHT11_GetStats() 读的是一份“收尾后整块发布”的副本，
  拷贝放在极短的 PRIMASK 临界区里（几十字节，不解析、不格式化、不等待），
  所以屏幕不会看到“本帧 fall_count + 上帧 ack_delay_us”这种跨事务拼接。

【帧与解析】5 字节 / 40bit，MSB 先行：
  [0] 湿度整数  [1] 湿度小数  [2] 温度整数  [3] 温度小数  [4] 校验和。
  校验和 = 前 4 字节之和的低 8 位（不是 CRC），不符即整帧丢弃。
  本版手册：温度小数字节 bit7 为负号、低 7 位为小数；湿度小数固定为 0。
  例：35 00 18 04 51 -> 53.0 %RH、24.4 ℃；35 00 0A 81 C0 -> 53.0 %RH、-10.1 ℃。

【公开接口】
  void           DHT11_Init(void);
      只配置 PG9（开漏+上拉）、EXTI9 与 TIM6；可重复调用；不采样、不打印、
      不清零共享 DWT。
  void           DHT11_SetWaitFn(Dht11_WaitMsFn_t fn);
      注册轮询点的让出函数；传 NULL 恢复内部 DWT 忙等（仅裸机调试）。
  DHT11_Status_t DHT11_Read(DHT11_Data_t *out);
      发起事务并等待结束；60 ms 是判定截止（不是返回时间的硬保证），
      超期一律按 TIMEOUT 终止并释放总线；所有退出路径都释放总线。
      状态：OK / TIMEOUT / CHECKSUM / INVALID_ARG / NOT_READY（DWT 未初始化或
      上一次事务未结束）/ PROBE（无应答）/ BITFLOW（边沿异常）。
      只有 OK 会改写 *out，失败时保持调用方原值。
  void           DHT11_GetStats(DHT11_Stats_t *stats);
      取统计与最近一帧证据的副本。
  uint8_t        DHT11_BusSelfTest(uint8_t *low_level, uint8_t *high_level);
      只回读电平，不发起协议交互；供上电诊断，不应在采集期间调用。
  void           DHT11_ExtiIrqHandler(void);
  void           DHT11_TimIrqHandler(void);
      由 stm32f4xx_it.c 的 EXTI9_5_IRQHandler / TIM6_DAC_IRQHandler 转交，
      不要在其他地方重复定义同名向量。
  typedef struct { int16_t temperature_x10; uint16_t humidity_x10; } DHT11_Data_t;
      定点整数：244 -> 24.4 ℃，-101 -> -10.1 ℃，530 -> 53.0 %RH；不依赖浮点打印。

【调用前提与限制】
  1) 先 Dwt_Init()，再 DHT11_Init()；
  2) 上电后至少等 1 s 才发起第一次读取；
  3) 相邻两次读取间隔大于 2 s（失败后的重试同样遵守），由调用者负责；
  4) 单实例、不可重入，不能在 ISR 里调用；
  5) 读到的是传感器【前一次】测量结果，不是当场转换的新值；
  6) TIM6 与 EXTI9_5 在本工程中归 DHT11 独占，不要再分配给其它模块。

【已验证 / 未验证】
  裸机时期（2026-11-04 用户串口日志）：DHT11 演示 main 连续 737 帧 OK、fail=0，
  读数稳定 RH=57.0% / T=21.5 ℃（737 帧 × 3 s ≈ 37 min）；拔掉 I/O 后连续两帧
  TIMEOUT、ok 停住、fail 递增，插回后恢复——说明帧格式、校验与负温度以外的小数
  解析在裸机主循环下长期稳定。
  RTOS 阶段（用户实测，2026-12-05/06）：
    阶段 14（屏幕+DHT）正常；加电机正常；加 IMU 后 DHT 立刻失败（A=12000）；
    关 IMU 开 GNSS 正常；再加 WiFi 正常；再开 IMU 又失败 —— 由此定位到起始低电平
    被 tick 延时拉到 30 ms 以上。
    改用本版本的 TIM6 + EXTI9 结构后，全量业务（电机双路 PI + IMU + WiFi + GNSS）
    下用户回报“现在很稳”，面板 ok 持续增长、W 恒定 20 ms、A 约 15 us。
  逻辑分析仪（2026-12-05，1 MS/s，CH0=PF9、CH1=PG9）：模块排针侧实测起始
  19.999 ms → 13 us → 应答 83 us 低 + 87 us 高 → 40 bit（低 53~56 us，高 25/72 us），
  整帧 4 ms，解码 3E 00 16 07 5B = 62.0 %RH / 22.7 ℃、校验通过。
  仍未验证：负温度路径、校验失败路径的实机触发、长线缆与多人共用排针的可靠性、
  本版本在全量业务下的逻辑分析仪波形（改结构后尚未复测）、DHT11 的绝对精度
  （无参考仪器对比）。构建的 Error/Warning 计数以用户构建日志为准，不在此处写成 0。

--------------------------------------------------------------------------------
五、Key0 / Key1 / Key2 / KeyUp（板载四键：三路低有效 + KEY_UP 高有效）
--------------------------------------------------------------------------------

【映射关系】软件编号与板上丝印一致；极性与编号各自独立，不要互相推导：
  Key0  -> KEY0    -> PE4（低电平=按下）
  Key1  -> KEY1    -> PE3（低电平=按下）
  Key2  -> KEY2    -> PE2（低电平=按下）
  KeyUp -> KEY_UP  -> PA0（高电平=按下）

【有效电平】KEY0/KEY1/KEY2 一端接 GND、另一端接 MCU 引脚：内部上拉，**低电平=按下**，
  高电平=松开。松开时由内部上拉拉高，按下时被按键拉到 GND。
  KEY_UP（PA0）接 VCC3.3：内部下拉，**高电平=按下**，松开时被下拉电阻拉到 GND。
  两种极性各自写在本模块的局部宏与解析函数里，不复用、不参数化（T015/V1）。

【资源占用】只用 GPIOE 的 PE2/PE3/PE4、GPIOA 的 PA0 与两个端口各自的 AHB1 时钟。
  四个驱动共享时钟，重复使能无害；各自只配置自己的引脚（MODER/PUPDR），
  不读不写其他脚，与 Led1/Led2 的 PF9/PF10 无交集。

【文件与职责】
  Key0.c/.h 只管 PE4，Key1.c/.h 只管 PE3，Key2.c/.h 只管 PE2，KeyUp.c/.h 只管 PA0。
  四个驱动互不 include、互不调用，可独立初始化与读取。
  .h 只暴露接口（Key0/1/2 各 3 个、KeyUp 2 个），不暴露端口、引脚、时钟或寄存器宏。

【依赖】仅依赖标准外设库（GPIO_Init / GPIO_ReadInputDataBit /
  RCC_AHB1PeriphClockCmd）；只有 KeyN_Scan 的消抖用 Dwt_DelayMs，KeyN_ReadRaw 与
  KeyUp_ReadRaw 不依赖 DWT。不依赖 main.h、LED、串口、SysTick、FreeRTOS 或 LVGL；
  驱动内不打印、不等待松手。

【公开接口】Key0/1/2 各 3 个、KeyUp 2 个，共 11 个：
  void    KeyN_Init(void);      配置 PEx 为输入+内部上拉；可重复调用；返回后状态视为“未按下”
  uint8_t KeyN_Scan(void);      1 = 刚确认一次新的按下；0 = 本轮无新事件（内部阻塞消抖 20 ms）
  uint8_t KeyN_ReadRaw(void);   1 = 当前按下（已按低有效换算）；不消抖、不延时、不改 Scan 状态
  void    KeyUp_Init(void);     配置 PA0 为输入+内部下拉；可重复调用
  uint8_t KeyUp_ReadRaw(void);  1 = 当前按下（高电平=按下）；不消抖、不延时、无内部状态

【消抖与事件语义（KeyN_Scan）】
  1) 具名常量 KEYN_DEBOUNCE_MS = 20；一旦读到与已确认状态不同的候选电平，
     用 Dwt_DelayMs(20) 等待后再读同一脚，两次一致才接受这次变化。
  2) 按下与松开都要确认：按下确认返回一次 1；松开确认只重新放行，不返回事件。
  3) 按住期间不连发：后续 Scan 一直返回 0，必须先确认松开才能再次触发。
  4) 每次 Scan 最多做一次 20 ms 等待，不阻塞等待松手，所以按住一个键时其他三个键
     仍能在本轮或下一轮被扫描；短于采样/消抖窗口的脉冲会被滤掉。
  5) Init 把内部状态置为“未按下”，因此上电时已按住也会在第一次 Scan 触发一次。
  6) Scan 的 20 ms 是阻塞等待，不适合放进 RTOS 任务；T015/V1 的电机测试任务改用
     KeyN_ReadRaw / KeyUp_ReadRaw + 10 ms 周期扫描，在任务里按 tick 判定 20 ms 稳定，
     只在“稳定松开 -> 稳定按下”沿产生一次事件（见第十二节与联调 4.2），不复用 Scan。

【调用前提】KeyN_Scan 要求 DWT 已就绪（内部用 Dwt_DelayMs）；ReadRaw 无此前置条件。
  都是同步、串行调用：未做 EXTI/中断、长按短按、双击、连发与 RTOS 事件；同一引脚
  被多处并发读取时由调用方串行化。

【已验证 / 未验证】2026-11-06 Codex代码审查通过。用户11-05构建0 Error/0 Warning并烧录。
  三次采集见联调附录G，当前C独立复算为8次按下，7次灯变化延迟20.000~20.004 ms，
  另一次全灭按KEY2无边沿。按住单次事件由源码保证，灯态无额外边沿保留为功能证据。
  多键同轮碰撞、按住一键期间操作另一键、人为毛刺无独立采集覆盖，详见代码审查附录G。
  KeyUp.c/.h 与 KeyN_ReadRaw 属 T015/V1：只做静态核对，**未构建、未烧录、未上板**（D-029）。
--------------------------------------------------------------------------------
六、Motor（D24A B/C 双路开环，TIM9_CH1/CH2 双路 PWM + 共享 STBY）
--------------------------------------------------------------------------------

【定位】一套 TIM9 + 一份共享 STBY 状态、同步、无中断的双路开环驱动，由原单路
  MotorC 改造而来（T014/V1）。只负责两路 PWM、方向与共享使能，不含按键策略、
  编码器、PID、加速斜坡或 RTOS；占用比由上层决定，本模块不建控制任务、不自动试转。
  共享资源（TIM9 时基、STBY、就绪/使能标志）只在本模块管理一次，B/C 两路各自
  只有自己的方向脚、CCR 与占空比缓存。

【接线（PROJECT D.5.12 / T014/V1；T020/V1 只把 D24A 侧通道改接 B/C，MCU 引脚未变）】
  PE5  / P8.5   -> PWMB / J4.4   TIM9_CH1，AF3，10 kHz 硬件 PWM（B 路）
  PE6  / P8.8   -> PWMC / J6.3   TIM9_CH2，AF3，10 kHz 硬件 PWM（C 路）
  PG6  / P9.34  -> BIN1 / J4.7   B 方向 1
  PG7  / P9.33  -> BIN2 / J4.5   B 方向 2
  PC10 / P9.23  -> CIN1 / J6.8   C 方向 1
  PC11 / P9.22  -> CIN2 / J6.6   C 方向 2
  PD7  / P9.13  -> STBY / J4.2   两路共用驱动使能，低 = 待机
  T020/V1 改接要点：MCU 侧一根不动，只把 J4/J6 上的控制线从原 A/D 位置挪到 B/C 位置
  （逐根表见联调 AR.2）；原 A/D 通道不再由本板驱动。编码器线同步改为 B2A/B2B
  （J4.9/J4.11 -> PB6/PB7）与 B3A/B3B（J6.10/J6.12 -> PB4/PB5）。
  B/C 只是驱动板通道名，左右轮对应与正占空比是否等于前进需上板实测校准。
  原 Motor-C 的 PF6/TIM10 已释放，PF6 不再作电机 PWM。
  开发板 GND 与 D24A GND 共地；两侧电源正极分开（D24A 独立 12 V）。
  接外部 PD7 前必须拔掉 D24A 上 STBY 与 3V3 之间的跳帽，禁止 GPIO 与固定 3V3 短接。
  PC10/PC11 与 TF/SDIO 共享：须拔出 TF 卡并停用 SDIO；U16 NRF24L01、P3 摄像头/OLED 空置。

【时基与占空比】SYSCLK 168 MHz、APB2 /2，APB2 定时器时钟 168 MHz：
  PSC=167 -> 1 MHz；ARR=99 -> 每周期 100 个计数 = 10 kHz，两路同频、占空比独立。
  PWM1 + 高有效：CCRx=0 -> 恒低（0%）；CCRx=100 > ARR -> 恒高（100%）。
  因此 CCRx 数值直接等于该路占空比百分数，0 与 100 都是硬件边界值。

【生效时机】运行期只写 CCRx（两路各开预装载）与方向 GPIO，新值在下一个更新事件
  （UEV）进入活动寄存器，延迟不超过 1 个 PWM 周期（100 us）。运行期不重配 TIM9、
  不调 TIM_Cmd、不手动 TIM_GenerateEvent，因此不会复位计数器、不打断另一路。

【方向与换向】正转暂定义 IN1=高 / IN2=低，反转相反；物理前进方向待架空确认。
  单路必须先经 0 再反向：由非零正转直接切非零反转会被拒绝并返回 MOTOR_ST_REVERSE，
  原输出保持不变（不加阻塞延时、不做调速斜坡）。停止 = 该路 CCR=0 + 该路方向脚全低。

【共享与隔离】单路设置与单路停机只动本路，不拉低共享 STBY、不改另一路 CCR/方向/
  状态（不照搬旧单路 MotorC_SetDuty 历史文件每次先拉低 STBY 的写法）。只有 Motor_Disable()、
  Motor_AllOff()（禁用/全停/故障）才统一拉低 STBY 并清两路输出。
  初始化与使能分离：Motor_Init() 只到“可工作但不输出”（STBY 低、两路 CCR=0、
  四个方向脚低）；非零输出必须先显式调用 Motor_Enable()，本模块不自动使能。

【Init / SafeOff】Init：STBY 低 -> 四个方向脚低 -> PE5/PE6 复用 AF3 -> TIM9 时基
  -> OC1/OC2 -> 两路预装载 + ARR 预装载 -> 一次 Update 提交 -> TIM_Cmd ENABLE；
  返回时 STBY 低、两路 CCR=0、未使能。SafeOff：先停 TIM9，再只开 GPIO 时钟把 STBY、
  四个方向脚、PE5/PE6 全部配成推挽输出低并清状态（此后 SetDuty 只记值不写寄存器）。

【依赖】标准外设库（GPIO/RCC/TIM）+ 自身头文件；不依赖 main.h、Key、Led、Dwt、
  串口、ISR、FreeRTOS 或动态内存；不新增中断，不建任务。

【公开接口】
  void Motor_Init(void);                      配置 GPIO/TIM9，返回时两路停机、未使能
  void Motor_SafeOff(void);                   停 TIM9 并把全部控制脚钉低（不产生 PWM）
  uint8_t Motor_Enable(void);                 硬件就绪时拉高 STBY 返回 1；未初始化返回 0
  void Motor_Disable(void);                   拉低 STBY + 清两路 CCR/方向
  void Motor_AllOff(void);                    全停：已初始化走 Disable，否则重新钉安全电平
  uint8_t Motor_IsReady(void);                1 = TIM9 已配置
  uint8_t Motor_IsEnabled(void);              1 = STBY 已显式拉高
  Motor_Status_t MotorB_SetDuty(int16_t pct); B 路 正=正转/负=反转/0=停止，±100 限幅
  Motor_Status_t MotorB_Stop(void);           B 路停止（等于 SetDuty(0)）
  int16_t        MotorB_GetDuty(void);        B 路最近生效的占空比
  C 路三个同名接口：MotorC_SetDuty / MotorC_Stop / MotorC_GetDuty
  Motor_Status_t：MOTOR_ST_OK / MOTOR_ST_NOT_READY（未 Init）/ MOTOR_ST_DISABLED
  （未 Enable 就要求非零）/ MOTOR_ST_REVERSE（未过零直接反向，已拒绝）。

【调用约定】须先 Motor_Init() 并显式 Motor_Enable() 才会有非零输出；本驱动非线程安全，
  同一实例的多处并发调用由调用方串行化（跨任务加锁或只在单任务内使用）。

【周期打印（T020 追加；T023/V1 改格式并改异步，USART1 115200 8N1）】app_MotorCtrl 任务
  每 100 ms 输出一行（10 次 10 ms 控制拍累加，不补发），字段全部取自本拍已采样的快照：
    [MOTOR] ms=123456 tick_ms=123450 target_rpm=30 actual_rpm=28.4 error_rpm=1.6 duty_pct=18
            i_pct=7.2 sample_valid=1 dt_us=10020 dt_max_us=11340 overrun=0 fault=0 en=1
  ms/tick_ms 分别是 DWT 实测累计与 RTOS tick 换算值，两者差值即 DHT 关中断等造成的 tick 少计；
  actual_rpm/error_rpm/i_pct 为 0.1 精度，无有效样本时显示 `--`；duty_pct 为已被驱动接受的
  占空比（%）；sample_valid=0 表示本轮 EncoderB 窗口无效（未到 1 ms/断档/半量程歧义）；
  dt_us 为本拍实测周期，dt_max_us/overrun 为累计最大周期与超限计数；fault 见 app_MotorCtrl.h
  的 MOTOR_CTRL_FAULT_*，en 为 Motor_IsEnabled() 实时值。
  启停/目标/故障只在变化时各打一行 evt=init|start|target|stop|fault；焦点切换与改增益打
  evt=tune（含 focus=当前项名、kp/ki/kd 生效值、tune_count 累计改动次数）。
  【按键（焦点模型）】KEY_UP 切焦点 TGT -> Kp -> Ki -> Kd -> TGT，KEY0 加一步、KEY1 减一步，
  KEY2 停止并解除故障锁存。同拍优先级 KEY2 > KEY_UP > KEY0/KEY1；KEY_UP 有事件时同拍加减作废；
  KEY0 与 KEY1 同时按住互相抵消。焦点在 TGT 时步进 10 RPM（限 0..60），在 Kp/Ki/Kd 时按量级选
  步长（|值| < 1 用 0.02，否则 0.1），限幅 Kp <= 5.0 (%/RPM)、Ki <= 10.0 (%/(RPM*s))、Kd <= 2.0 (s)；
  每次改增益都走 PID_Init 重建 -> 积分清零 -> 占空比短暂下掉，属预期。长按不连发，必须松开重按。
  屏幕：app_Lvgl 只建一个 7 行标签（屏上无其它控件），每 200 ms 读同一个快照刷新：
    TARGET 30.0 rpm / ACTUAL 27.4 rpm / ERROR 2.6 rpm / PWM 9% INT 8.1 / KP 0.50 KI 0.80 /
    KD 0.00 EDIT TARGET / 状态行。EDIT 后是当前焦点项，最后一行三种取值：
    FAULT n（故障码）、PRESS KEY0 START（目标为 0，等按键起步）、RUNNING 或 NO SIGNAL。
  LCD 只读快照，不碰编码器、不算 PI；按键在 LCD 上不可操作，只作显示。
  开关：`APP_MOTOR_CTRL_LOG_ENABLE`（app_MotorCtrl.h，默认 1；置 0 只静默文本，闭环照常）。
  文本经 App_Log_Raw 异步投递（日志任务独占 USART1），PI 路径不阻塞、不直写串口。
  任务首拍会先做 `Dwt_Init()` + `EncoderB_Init()` + `EncoderC_Init()`，因此：
  (a) 编码器随电机控制任务一起启用，TIM4 看 B 路、TIM3 看 C 路，不额外建采集任务；
  (b) `EncoderC_Init()` 会把 AFIO_MAPR 的 SWJ_CFG 置 010（关 JTAG-DP、留 SW-DP），
      此后只能用 SWD 下载调试；需要 JTAG 时把本开关置 0。
  (c) 单行约 200 B 进 12 条日志队列，队列满则丢弃并计数（App_Log_GetDropped），不阻塞任务。
  **验证状态（2026-11-30，对应旧日志格式）**：用户已自行 Rebuild + 烧录，反馈"打印没问题"；只读核对产物
  （时间戳 23:41:32）0 Error / 18 Warning（全 LVGL），Code=221660 RO=18852 RW=936 ZI=90056。
  转速数值正确性、CPR 适用性、栈余量、两路日志交错均未测。

【已验证 / 未验证】用户 2026-11-28 23:28 全量 Rebuild Demo 工程 0 Error/0 Warning，
  Motor.c 已编入镜像（map 命中 Motor_Init/SafeOff/AllOff/Enable 与 MotorB_/MotorC_SetDuty）；
  DSH 侧只做静态核对，未烧录、未上板。PWM 波形、方向互补、STBY 时序、实际转向与转速、两路
  互不干扰、3.3 V 直连 D24A 的输入识别可靠性均未实测；D.5.3 的电平门限依据仍保留。

--------------------------------------------------------------------------------
七、EncoderB / EncoderC（B=TIM4 / C=TIM3 增量编码器测速）
--------------------------------------------------------------------------------

【定位】两路独立、同步、无中断的测速模块（两个 .c，各自一份文件内 static 基准）。
  只做“读计数器 + 按实际时长换算转速”，不做速度环、不做滤波平滑、不打印、不依赖
  按键或电机命令，也不建采集任务。B 路由原 EncoderA 改名而来；C 路由 T020/V1 以原
  EncoderD 的当前实现覆盖旧 EncoderC（旧版为 500 ms 固定窗口，已废弃，不得恢复）。

【接线（PROJECT D.5.12 / T014/V1；T020/V1 起 D24A 侧编码器线同步改接到 B/C）】
  B 路：B2A(E2A) / J4.9  -> PB6 / P9.4  TIM4_CH1，AF2
        B2B(E2B) / J4.11 -> PB7 / P9.3  TIM4_CH2，AF2
  C 路：B3A(E3A) / J6.10 -> PB4 / P9.6  TIM3_CH1，AF2
        B3B(E3B) / J6.12 -> PB5 / P9.5  TIM3_CH2，AF2
  PB14 / P9.43 F_CS -> 输出高，保持板载 SPI Flash 失能（PB4/PB5 与 Flash 共享，
  只在 EncoderC_Init() 内处理）。编码器由 D24A 侧供电，5 V 反馈须经电平转换再进 MCU，
  共享网络与上拉在接入前核对（D.5.3）。

【PB4 的 JTAG 前提（T015/V1 修正）】复位后 PB4 是 JTAG 的 NJTRST，JTAG-DP 未关闭时
  TIM3_CH1 拿不到引脚（表现为 C 路 CNT 恒为 0）。EncoderC_Init() 先把 AFIO_MAPR 的
  SWJ_CFG[26:24] 置 010（关 JTAG-DP、留 SW-DP），PA13/PA14 仍可下载调试，
  PA15/PB3/PB4 交还 GPIO；该操作只改调试脚分配，不动任何复用号。Boot 工程不涉及 PB4。

【标定参数】（唯一定义在 EncoderB.h / EncoderC.h）
  ENCODERB_CPR / ENCODERC_CPR = 1364  每输出轴一圈计数
        1364 是旧电机 2026-11-07 手转输出轴一圈的实测值（11 PPR × 四倍频 × 31:1），
        对新 B/C 两路只作【暂定参考】，尚未标定；不采用宣传减速比推定的 1320。
  ENCODERB_SIGN = -1 / ENCODERC_SIGN = +1  方向修正，仅 +1 / -1
       （B 路 2026-12-04 上板实测：给正占空比时计数为负，取反；C 路仍未标定）
  ENCODERB_MIN_WINDOW_US / ENCODERC_MIN_WINDOW_US = 1000  最小有效采样窗口（1 ms）

【换算】rpm_x10 = delta × 600 × SystemCoreClock / (CPR × elapsed_cycles)
  （= 圈数 × 60 s/min × 10，单位 0.1 RPM），按 DWT 实测窗口时长归一，不用名义周期，
  因此 10 ms / 20 ms 周期调用都可直接使用；中间量 64 位，分母为 0 时该样本无效。
  时间用 DWT 原始周期的 uint32 无符号差，回绕安全；不新增 SysTick 时基。
  采样周期与最大速度须保证每次位移绝对值小于 32768 计数。

【公开接口】
  void EncoderB_Init(void);                       PB6/PB7 复用 AF2 -> TIM4 编码器 -> 建基准
  uint8_t EncoderB_ReadSpeed(EncoderB_Data_t *o); 有效样本返回 1 并填 o，否则返回 0
  void EncoderC_Init(void);                       PB14 片选高 -> PB4/PB5 复用 AF2 -> TIM3 -> 建基准
  uint8_t EncoderC_ReadSpeed(EncoderC_Data_t *o); 同上
  EncoderB_Data_t / EncoderC_Data_t：raw_count（CNT 原值）、delta_count（已乘 SIGN）、
  elapsed_us（本次实际窗口）、rpm_x10（0.1 RPM；delta=0 时是有效零速 0）

【调用约定】须先 Dwt_Init()（本模块只读 DWT、不清共享时基）；NULL、时基未就绪、
  窗口未到（小于 1 ms）、断档、半量程歧义均返回 0 且不填 o。无延时、无阻塞、无中断，
  由调用方按需轮询。

【已验证 / 未验证】C 路沿用 T006/V1 已静态核对的回绕/半量程/换算逻辑，B 路为新增；
  两路已随 Demo 工程 2026-11-28 全量 Rebuild 编译通过（0/0），但 TIM4/TIM3 组合从未运行，
  未烧录、未上板。CPR 未在 B/C 新电机上标定，转向符号、低速抖动、停机惯性、最高计数与
  窗口余量均待上板验证。

--------------------------------------------------------------------------------
八、PID（公共位置式算法，Drivers/BSP/PID）
--------------------------------------------------------------------------------

【定位】纯软件公共组件，与 CircleBuffer 同类：只依赖标准 C，不 include STM32/FreeRTOS/
  Motor/Encoder，不访问硬件、不打印、不延时、不采样、不调度，也不持有实例或全局单例。
  实例由使用方静态分配或放栈上。T014/V1 只交付“参数结构体 + 状态结构体 + 初始化/复位/
  计算”，不建 B/C 电机 PID 实例，不增 app_pid/app_motor 调用层，不连 PWM、不安排调用
  周期、不调参。

【公式与单位】位置式：
  e = target - measured
  P = Kp * e
  积分增量 = Ki * e * dt_s（累加后限幅到 [i_min, i_max]）
  D = -Kd * (measured - prev_measured) / dt_s（微分作用于测量值；首拍或 Reset 后为 0）
  u = clamp(P + I + D, out_min, out_max)
  dt_s 单位【秒】；积分保存输出单位的 I 项，故 i_min/i_max 与 out_min/out_max 同量纲。

【抗饱和】输出限幅 + 积分限幅 + 条件积分：输出已饱和且本次积分增量继续推向饱和方向时
  丢弃该增量（保留原积分）；误差反号时照常累加，因此反向误差可以卸掉饱和期攒下的积分。

【参数校验】（PID_Init 返回 0）空指针、增益或限值含 NaN/Inf、out_min >= out_max、
  i_min > i_max、有效输出范围不含 0（要求 out_min <= 0 <= out_max）。
  重复初始化 = 重配 + Reset；初始化失败时实例被置为不可用，直到下一次 Init 成功。

【失败语义】PID_Calculate 返回 PID_ST_OK / PID_ST_ERR_PARAM（NULL）/ PID_ST_NOT_READY
  （未初始化）/ PID_ST_ERR_DT（dt_s 非有限或 <= 0）/ PID_ST_ERR_INPUT（target 或 measured
  为 NaN/Inf）/ PID_ST_ERR_OVERFLOW（中间量或输出溢出）。失败不推进状态，并把输出出参
  置 0；失败后可原样重试，不传播 NaN/Inf、不污染实例。

【公开接口】
  uint8_t PID_Init(PID_t *pid, const PID_Params_t *param);   1=成功，0=参数被拒
  void    PID_Reset(PID_t *pid);                             清积分/历史测量/首拍/输出
  PID_Status_t PID_Calculate(PID_t *pid, float target, float measured,
                             float dt_s, float *out);
  PID_Params_t：kp / ki / kd / out_min / out_max / i_min / i_max
  PID_t：param（副本）、integral、prev_measured、out、has_prev、ready
  条件编译自检：PID_SELFTEST_ENABLE=1 时编入 uint32_t PID_SelfTest(void)
  （0=通过，否则位掩码：1 P、2 I、4 D、8 输出限幅、16 积分限幅、32 饱和恢复、
   64 Reset 首拍、128 非法 dt、256 实例独立、512 参数校验）。

【自检方法】把 Drivers/BSP/PID/PID.c 顶部的 PID_SELFTEST_ENABLE 置 1 重新构建，在调试器
  Watch 里调用 PID_SelfTest()，或由临时测试入口读返回值；自检只用函数内局部实例，
  不建全局实例、不驱动硬件、不自动运行。默认 0，不参与产品路径。

【已知限制】普通 float、无浮点 printf、无动态内存、无 RTOS 锁；同一实例的并发保护由
  使用方负责。未提供任何调好的电机增益，也未与编码器/PWM 联调。
  已随 Demo 工程 2026-11-28 全量 Rebuild 编译通过（0/0，自检默认关闭时不参与镜像）；但
  自检未在目标板执行，静态推演不等于算法测试通过；未烧录、未上板。

--------------------------------------------------------------------------------
九、UART5（G60 GNSS 原始 NMEA 接收，PD2）
--------------------------------------------------------------------------------

【位置与分组】不在 BSP 目录，属 SYSTEM 驱动：
  Drivers/SYSTEM/usart/Uart5.c、Uart5.h；Keil 分组 Drivers/SYSTEM。
  Include Path 只需已有的 ..\Drivers\SYSTEM\usart；接收缓冲复用
  Drivers/BSP/Circle Buffer 的 CircleBuffer。

【接线】按 PROJECT D.5.6，G60 外接口为 SH1.0 6PIN（Type-C 在上、正对插座时
  从左到右为 6..1），按插座/丝印逐脚核，不按线色：
  G60 1 / GND    <-> 板 GND（可取 P9.44）
  G60 2 / VIN    <-  板载稳压 5V（上电前测 VIN 对 GND 约 5V）
  G60 3 / PPS    悬空（后续授时另分配）
  G60 4 / RESET  悬空（后续复位控制另分配）
  G60 5 / TX     ->  PD2 / P9.20  UART5_RX，AF8
  G60 6 / RX     ->  PC12 / P9.21 UART5_TX，AF8（首阶段纯接收，可悬空）
  首接模块 Type-C 留空，由板端单路 5V 供电；MCX 天线置室外开阔处。

【参数】9600 / 8N1 / 无流控，只开接收（USART_Mode_Rx）。G60 出厂默认 1 Hz 输出
  NMEA 文本；本阶段只转发原始字节，不解析 RMC/GGA，也不判断定位有效性。

【资源占用】UART5（APB1 时钟）+ PD2/PC12（AF8）；NVIC 通道 UART5_IRQn=53，
  抢占优先级 1、子优先级 0，NVIC IP 字节 0x10。全局分组由 main 在首次 NVIC_Init
  之前设为 NVIC_PriorityGroup_4（PRIGROUP=3：4 位抢占/0 位子优先级），驱动不自行
  改分组；本入口不调用 SysTick_Init，1 ms 节拍未启动。1024 字节静态存储交给
  CircleBuffer，有效容量 1023 字节；不占用 DMA、不占用任何定时器。
  PD2/PC12 与 TF/SDIO 共用：TF 卡必须拔出、SDIO 停用，P3 摄像头/OLED 空置。

【接口】Uart5.h 的四个公开接口：
  void     Uart5_Init(uint32_t baudrate);           初始化，baudrate 传 0 时用 UART5_BAUDRATE，
                                                    RXNE 中断放到最后开放
  uint16_t Uart5_Read(uint8_t *dst, uint16_t cap);  非阻塞批量读，cap 超过 64 按 64 截断
  void     Uart5_IrqHandler(void);                  ISR 入口，由 stm32f4xx_it.c 的
                                                    UART5_IRQHandler 转交
  void     Uart5_GetStats(Uart5_Stats_t *stats);    诊断快照
  公开宏：UART5_BAUDRATE=9600、UART5_FIFO_SIZE=1024、UART5_READ_MAX=64。
  T025/V1 起字节不再由 main 轮询转发，改由 app_Gnss 的任务每 10 ms 有界读取后交给
  Gnss_Feed() 解析（见第十五节）。

【并发契约】CircleBuffer 本身非线程安全。ISR 只做「取字节 + 入 FIFO + 计数」，
  不发送、不打印、不延时；主循环的读取与计数快照都在 Uart5_Read /
  Uart5_GetStats 内部用「保存并恢复 PRIMASK」的短临界区完成，USART1 发送在
  临界区外。主循环每轮最多取 64 字节，按实际长度 Usart1_SendBuf 原样转发，
  保留 CR/LF 与任意分批边界。

【满与错策略】
  FIFO 满：丢弃新字节并计入 drop_full，已有数据保持 FIFO 顺序，不覆盖、不丢旧数据。
  硬件错误：按「读 SR 再读 DR」的清除序列处理 ORE/FE/NE/PE；该字节整体丢弃、
  不进 FIFO 并计数，处理后继续接收后续字节，不因一次错误停止接收。

【诊断计数】Uart5_Stats_t（Watch 观察，或经 Uart5_GetStats 读取）：
  buffered     读取快照瞬间 FIFO 内的可读字节数
  rx_total     正常从数据寄存器读出的字节总数 = rx_buffered + drop_full
  rx_buffered  实际写入 FIFO 的字节数
  drop_full    FIFO 满被丢弃的字节数
  err_ore / err_fe / err_ne / err_pe  各类硬件错误的次数
  err_bytes    因硬件错误被丢弃的字节总数；一次错误可同时置多个标志，
               故 err_ore+err_fe+err_ne+err_pe 不一定等于 err_bytes
  正常稳定接收期间应只有 rx_total / rx_buffered 增长，drop_full 与 err_* 不增长。

【入口变化】main 已不再包含按键调速与编码器测速编排：启动顺序为
  Motor_SafeOff()（APP_BSP_MOTOR_ENABLE=0 时，只把 B/C 七线钉低）或 Motor_Init()（=1 时，配 TIM9 但 STBY 低）-> Usart1_Init(115200) -> 一次性提示 -> Uart5_Init。
  T006 入口及其构建/测量证据见联调附录 N，不能当作当前 main 的验证结果。

【验证步骤（构建/烧录/接线由用户执行）】
  1. 断电接好 5V/GND/TX 三线，先测 VIN 对 GND 约 5V 再上电；TF 卡拔出。
  2. Rebuild 并烧录后，USART1（115200/8N1，P10 跳线）只出现三行启动提示。
  3. 串口助手按纯文本保存至少 60 秒：应连续出现 $GNRMC / $GNGGA 等原始行，
     保存内容可按原字节还原（无插入、无删改）。
  4. Watch 观察 Uart5_Stats_t：rx_total 与 rx_buffered 增长，drop_full 与
     err_* 保持 0；出现满/错时应如实计数且能继续接收。
  5. 断线/恢复测试：**只拔 G60 第 5 脚 TX**（模块侧杜邦线或 P9.20 一端），
     5V 与 GND 保持不动（拔电源等于模块重启，TTFF 重算，结果不可用）。
     断开 10~30 s 期间：串口不再出新语句、`rx_total` 停止增长、`drop_full`
     不增长，且启动横幅不得再次出现（出现即说明板子复位，本次测试作废）。
     接回 TX 后 1~2 s 内应恢复输出；接回瞬间的首行可能是残缺半句，
     从下一个 `$` 起应完整，按实际日志原样记录，不修正、不隐瞒。
     接触抖动可能带来少量 `err_ne`，如实记录数值，不当作通过或失败的单点判据。
     重复 2~3 次（含一次长断 60 s）确认可重复恢复。
  6. 上电/复位后 B/C 两路保持停机（STBY 低、两路 PWM 无输出、电机不转）。

--------------------------------------------------------------------------------
十、LCD（TFTLCD MCU 屏：FSMC 16 位 8080 + 上电自检）
--------------------------------------------------------------------------------

  【来源与适配】
  文件来源：正点原子《实验13 TFTLCD（MCU屏）实验》标准例程（HAL 库版本），
  原路径 F:\...\2，标准例程-HAL库版本\实验13 TFTLCD（MCU屏）实验\Drivers\BSP\LCD。
  移植原则：屏幕协议、读 ID 顺序、各 IC 初始化序列、字库、绘制算法全部沿用原例程，
  只把平台层替换成本工程的标准外设库与 DWT 延时，适配点如下：
    1) 头文件 "./SYSTEM/sys/sys.h" -> "stm32f4xx.h"；"../SYSTEM/delay/delay.h" -> "Dwt.h"。
    2) GPIO 时钟 __HAL_RCC_GPIOx_CLK_ENABLE() -> RCC_AHB1PeriphClockCmd(..., ENABLE)；
       FSMC 时钟 __HAL_RCC_FSMC_CLK_ENABLE() -> RCC_AHB3PeriphClockCmd(RCC_AHB3Periph_FSMC, ENABLE)。
    3) HAL_SRAM_MspInit + HAL_SRAM_Init -> FSMC_NORSRAMInit/FSMC_NORSRAMCmd（标准库），
       引脚复用用 GPIO_PinAFConfig(port, pin, GPIO_AF_FSMC)，只配本模块用到的脚，
       不对 GPIOD/GPIOE/GPIOF/GPIOG 做整端口 DeInit（会波及四键、STBY、TIM9 PWM 与 PF9/PF10 灯）。
    4) delay_ms/delay_us -> Dwt_DelayMs/Dwt_DelayUs；驱动内不再 printf，ID 由 app_LcdTest 上报。
    5) 原例程初始化末尾“提速”段（FSMC_NORSRAM_Extended_Timing_Init 三处）本轮不移植，
       读写时序全程保持保守值，便于先确认屏与接线正确。
  文件：lcd.c（含 #include "lcd_ex.c"，工程只登记 lcd.c）、lcd.h、lcd_ex.c、lcdfont.h。

  【接线（FSMC Bank1 NOR/SRAM4，16 位 8080 并口，复用 AF12）】
    信号     MCU 引脚        说明
    ----------------------------------------------------------------------
    D0~D3    PD14/PD15/PD0/PD1      数据低 4 位
    D4~D12   PE7~PE15               数据中 9 位
    D13~D15  PD8/PD9/PD10           数据高 3 位
    CS       PG12                   FSMC_NE4（片选）
    RS       PF12                   FSMC_A6（命令/数据选择）
    RD       PD4                    FSMC_NOE
    WR       PD5                    FSMC_NWE
    BL       PB15                   背光，GPIO 推挽输出，高亮
    另需共地；屏幕模块的 3.3V/5V 供电按模块丝印接。

  【地址与时序】
    Bank4 基址 0x6C000000；RS 走 A6，16 位总线下偏移 0x40*2 = 0x80：
      命令寄存器 0x6C00007E，数据寄存器 0x6C000080（宏 LCD / LCD_RAM）。
    警告：写成 0x6C000040 是 8 位总线的算法，会导致命令与数据错位（花屏/读不到 ID）。
    FSMC 配置：MemoryType=SRAM、MemoryDataWidth=16b、ExtendedMode=Enable、WriteOperation=Enable；
    读时序 ADDSET=0x0F、DATAST=60，写时序 ADDSET=9、DATAST=9，AccessMode=A，
    BusTurnAround/CLKDivision/DataLatency 均 0。

  【读 ID 与支持芯片】
    顺序：0xD3 读 0x9341 -> ILI9341；否则 0x04 读 0x8552 -> 记为 ST7789；
    否则 0xD4 -> NT35310；否则 0xD3 -> ST7796；否则写 F000~F004 密钥读 0xC500/0xC501 -> NT35510；
    否则 0xD3 -> ILI9806；否则 0xA1 读 0x5761 -> 强制 SSD1963。
    读回 0x0000/0xFFFF 或不在支持表内即视为“屏未接好/接线错误”，自检任务报失败且不进入绘图。

  【公开接口（lcd.h）】
    lcd_init、lcd_display_on/off、lcd_scan_dir、lcd_display_dir、lcd_clear、
    lcd_draw_point、lcd_draw_line、lcd_draw_hline、lcd_draw_rectangle、lcd_draw_circle、
    lcd_fill_circle、lcd_fill、lcd_color_fill、lcd_set_window、lcd_set_cursor、
    lcd_show_char/num/xnum/string、LCD_BL(x) 宏。
    注意 lcd_show_xnum 只支持十进制（内部 lcd_pow(10,...)），显示十六进制 ID 需先格式化字符串
    再走 lcd_show_string；坐标越界由调用方负责，本模块不做裁剪。

  【形态例外说明】
    本模块是原厂例程移植，保留文件级全局 lcddev（宽/高/ID/方向/读写命令）与
    g_point_color/g_back_color，没有改成 static + getter 的写法：改动面太大且与后续
    LVGL 移植的资料一致性更重要。因此它不符合第 1 节“运行状态是文件内 static”的约定，
    属明确记录的例外；模块之间互不影响的前提改为“同一时刻只有一个任务操作屏幕”。

  【依赖】
    只依赖标准库（RCC/GPIO/FSMC）与 Drivers/SYSTEM/delay 的 DWT 接口
    （Dwt_Init/Dwt_IsReady/Dwt_DelayMs/Dwt_DelayUs）；不 include APP/main.h，不含 FreeRTOS 调用。

  【上电自检任务（User/APP/app_LcdTest.c/.h，T017/V2）】
    开关：APP_LCD_TEST_ENABLE（默认 1）。为 0 时完全不初始化 LCD、不建任务、不碰 FSMC。
    初始化：在 App_Init 内、App_PrintBootInfo() 之后、调度启动之前调用 App_LcdTest_Init()；
            先确认 Dwt 可用（未就绪则 Dwt_Init），再 lcd_init() 读 ID，受支持才置 ok=1。
    任务：名字 "LCD"，栈 512 字，优先级 1（与双灯同级），与电机测试任务互斥使用（默认电机宏为 0）。
    阶段：1 五色清屏（红/绿/蓝/白/黑，各约 1 s）-> 2 竖屏 240x320 图案 3 s ->
          3 横屏 320x240 图案 3 s -> 4 停在横屏静态画面（不再重绘）。
    图案：蓝色边框、四角红色方块、标题/ID/分辨率/方向文本、两条水平线 + 一条斜线、
          红绿蓝三个实心色块、黄色空心圆、洋红实心圆、绿色空心矩形。
    失败：ID 不受支持或读回 0x0000/0xFFFF 时关背光、串口打印支持列表、任务只空转，
          不影响双灯与其它任务，也不进入绘图循环。
    Watch：g_app_lcdtest_task/create_ret/id/width/height/dir/ok/stage/scan_count。

  【已验证 / 未验证】
    已验证：T017/V2 只做静态核对（HAL 依赖清零、FSMC 地址与时序、工程登记、括号与编码）；
    随后用户 2026-11-29 自行 Rebuild（0 Error / 0 Warning）并烧录上板：读 ID、五色、竖屏/横屏图案均正常。
    未验证：实物读回 ID 的具体值（用户未回报）、读写时序余量、背光亮度等级、
    长时间刷屏稳定性、未接屏时启动是否按预期报失败、APP_LCD_TEST_ENABLE=0 路径。

--------------------------------------------------------------------------------
十一、LVGL（v8.3.11 拍平树 + 单缓冲 + GUI 任务，T018）
--------------------------------------------------------------------------------

  【来源与位置】
    上游：LVGL v8.3.11（lvgl-release-v8.3，原样保留在
    Middlewares/LVGL/lvgl-release-v8.3/，不参与编译）。
    在用：Middlewares/LVGL/LVGL/ —— 把上游 src/ 的内容（core、draw、extra、font、hal、
    misc、widgets）整层拍平后与 config/、porting/、demos/ 并列，工程登记指向这里。
    移植参考：正点原子 LVGL 教程（用户按 CSDN 教程放入文件），显示后端改用本工程
    Drivers/BSP/LCD 的 lcd.c，不引入 lv_port_disp/lv_port_indev 模板。

  【按教程放好文件后，仍必须补齐的四件事（T018 已处理）】
    1) 拍平树缺根头文件：config/lvgl.h 是上游根版内容（内部写 "src/xxx.h"），而拍平树
       没有 src/，任何 #include "lvgl.h" 都会失败。现在
       Middlewares/LVGL/LVGL/lvgl.h 是去掉 "src/" 前缀的根头（35 个包含全部可解析），
       config/lvgl.h 退化为转发头（守卫用 LVGL_FORWARD_H，不能复用 LVGL_H，
       否则会把真头整体挡掉）。
    2) 上游有 30 个文件（core/lv_theme.c、font/lv_font_*.c 等）写 #include "../../lvgl.h"：
       在官方 src/ 树下两级上跳正好回到仓库根；拍平后指向 Middlewares/LVGL/ 这一层。
       已在该层放 Middlewares/LVGL/lvgl.h 作为转发头（守卫 LVGL_ROOT_FORWARD_H，
       内容只有 #include "LVGL/lvgl.h"）。另 37 个文件写 "../../../lvgl.h"，
       在拍平树里正好落到 LVGL/LVGL/lvgl.h，无需额外文件。
    3) config/lv_conf.h 首行原为 #if 0（整份配置未生效）。已改 #if 1，并按本工程取值：
       LV_COLOR_DEPTH=16、LV_COLOR_16_SWAP=0、LV_MEM_SIZE=32 KB（库内静态池）、
       LV_TICK_CUSTOM=1 + LV_TICK_CUSTOM_INCLUDE="lv_tick_freertos.h" + 时基表达式
       xTaskGetTickCount()*portTICK_PERIOD_MS（本工程 1 tick = 1 ms；不能直接写 "task.h"，
       FreeRTOS 要求 FreeRTOS.h 先行，否则编译报 #35，包装头见 User/lv_tick_freertos.h）、
       默认字体只用 lv_font_montserrat_14、DEMOS 全 0、THEME_DEFAULT/BASIC/MONO=1、FLEX/GRID=1。
    4) 工程必须定义 LV_CONF_INCLUDE_SIMPLE。AC5 没有 __has_include，
       lv_conf_internal.h 会走 #include "../../lv_conf.h" 分支并失败；
       定义该宏后改为 #include "lv_conf.h"，靠 Include Path 命中 config/。

  【构建注意（2026-11-30 首次 Rebuild 反馈，T018）】
    1) 首次构建 1 个错误：#35 "include FreeRTOS.h must appear in source files before
       include task.h"（Middlewares/OS/inc/task.h:35）。原因是 lv_conf.h 的
       LV_TICK_CUSTOM_INCLUDE 直接写 "task.h"，而 LVGL 在包含它之前没有 FreeRTOS.h。
       已新增 User/lv_tick_freertos.h（先 FreeRTOS.h 再 task.h）并把配置指过去，
       该头已登记进 User 分组备查。
    2) 首次构建 45 条告警：多数是 #1-D「文件末行无换行」，来源是本工程 User/main.c、
       User/APP/APP.c 与两个转发头（Middlewares/LVGL/lvgl.h、config/lvgl.h），已补换行；
       其余约 17 条来自 LVGL 上游源码在 AC5 下的已知差异：#188 枚举与整数混用、
       #546 跳转跨越初始化、#111 不可达语句、#68 整型符号变化。未修改第三方源码，
       如需静默可在 C/C++ 的 Misc Controls 追加 --diag_suppress=188,546,111,68
       （默认不加，保留告警可见）。

  【工程登记（Projects/Demo.uvprojx）】
    Include Path 追加：..\Middlewares\LVGL\LVGL、..\Middlewares\LVGL\LVGL\config、..\Middlewares\LVGL\LVGL\porting。
    Define 追加：LV_CONF_INCLUDE_SIMPLE。
    Drivers/LVGL 分组只保留：core、draw(sw 后端)、extra(lv_extra.c + widgets 19 个 +
    themes 3 个 + layouts 2 个)、font(仅 montserrat_14 及其依赖)、hal、misc、widgets。
    已删除 demos 全部、draw 的 sdl/nxp/arm2d/renesas/stm32_dma2d/swm341 后端、
    extra/libs/*、extra/others/* 七个子项、除 montserrat_14 之外的 40 多个字库、
    porting 的 indev/fs 两个模板（触摸与文件系统尚未接）；demos/widgets/assets/img_clothes.c
    这类文件不受 LV_USE_* 保护，留着会白占 Flash，必须移出工程。
    porting 的 lv_port_disp.c/.h 已按教程启用并登记（见下一条【显示端口】）。

  【显示端口（Middlewares/LVGL/LVGL/porting/lv_port_disp.c，2026-11-30 按教程启用）】
    官方模板原本是 #if 0 的空壳，本工程按教程改了六处后启用：
      1) #if 0 -> #if 1（模板默认不参与编译）；
      2) include 改为 lv_port_disp.h（官方模板里写的是带 _template 后缀的旧头名，本工程已
         不使用该名字；端口目录内也不存在 *_template.h 文件）；
      3) 分辨率不再用固定的 320×240 宏，改取 LCD 驱动读回的 lcddev.width/height
         （竖屏 240×320），宏 LV_PORT_DISP_HOR_RES/VER_RES 只作缓冲分配与回退值；
      4) 三套互斥缓冲示例只保留一套：单缓冲 40 行，240×40×2 = 19200 B；
      5) disp_init() 留空——屏幕初始化仍由 App_Lvgl_Init() 调 lcd_init() 完成，
         端口层不重复初始化 GPIO/FSMC；
      6) disp_flush() 填入本工程的写屏实现（见下）。
    分层：端口层向上只被 app_Lvgl 调用，向下依赖 Drivers/BSP/LCD 的
    lcd_set_window/lcd_write_ram_prepare/lcd_wr_data 与 lcddev，因此工程 IncludePath
    必须含 ..\Drivers\BSP\LCD（已含）。disp_enable_update()/disp_disable_update()
    保留模板的 flush 使能开关，当前无人调用。

  【显示链路（单缓冲，阻塞式 flush）】
    缓冲：lv_port_disp.c 内 static lv_color_t disp_buf_1[240 * 40] = 19200 B
    （40 行，240×320 整屏分 8 块刷完）。
    方向：固定竖屏 lcd_display_dir(0)，240×320；lv_disp_drv 的 hor_res/ver_res 取自 lcddev。
    flush 回调 disp_flush()（端口层）：
      lcd_set_window(x1, y1, w, h) -> lcd_write_ram_prepare() ->
      逐像素 lcd_wr_data((uint16_t)color_p[i].full) -> g_lv_port_disp_flush_count++ ->
      lv_disp_flush_ready()（必须调用，否则 LVGL 认为刷新未完成、不再触发下一块）。
    LV_COLOR_DEPTH 与 LV_COLOR_16_SWAP 与屏不一致时 app_Lvgl.c 用 #error 拦下，
    避免“能编译但颜色全错”。

  【GUI 任务（User/APP/app_Lvgl.c）】
    App_Lvgl_Init()：Dwt 就绪 -> lcd_init() -> 校验读回 ID（0x9341/0x7789/0x5310/0x7796/
    0x5510/0x9806/0x1963）-> lcd_display_dir(0) 且要求 240×320 -> lv_init() ->
    lv_port_disp_init() 注册显示驱动（失败判据 lv_disp_get_default() == NULL）-> 建首屏 UI -> lv_refr_now()。
    App_Lvgl_Create()：xTaskCreate("LVGL", 1024 字栈, 优先级 2)，把返回码写
    g_app_lvgl_create_ret；创建失败由 APP.c 走 App_Tasks_Fault -> 全板关断。
    App_LvglTask()：就绪才 lv_timer_handler()，vTaskDelayUntil 固定 5 ms 周期
    （不忙等、不重配 SysTick）。lv_timer_handler 不是线程安全的，全部 LVGL 调用只在此任务里做。
    首屏内容：深色底 + 标题 + 屏 ID/分辨率标签 + 周期动画的 lv_bar + lv_spinner +
    运行时长与 lv_mem_monitor 余量标签（都在左下角），另有 LVGL 自带 perf monitor 叠在
    右下角的“xx FPS / xx% CPU”；500 ms 的 lv_timer 刷新文本并采样帧率。
    Watch：g_app_lvgl_task/create_ret/lcd_id/width/height/ok/handler_count/flush_count/ui_value/
    fps/flush_per_s；handler_count 与 flush_count 同步增长说明任务在跑且刷新链路通，
    fps 是 lv_refr_get_fps_avg() 的累计平均值（自 LVGL 初始化或上次
    lv_refr_reset_fps_counter() 以来，本工程不重置；不是 1 s 窗口），flush_per_s 是每秒 flush
    块数（不是帧数）。
    handler_count 与 flush_count 同步增长说明任务在跑且刷新链路通。

  【帧率观测（2026-11-30 追加）】
    LVGL v8.3 的帧率接口是 uint32_t lv_refr_get_fps_avg(void)（core/lv_refr.h），返回自
    lv_init（或上次 lv_refr_reset_fps_counter()）以来的累计平均帧率，不是最近 1 s 窗口；
    配套 lv_refr_reset_fps_counter() 可清零。两者都在
    #if LV_USE_PERF_MONITOR 内编译，因此必须 LV_USE_PERF_MONITOR=1，否则函数根本不存在
    （调用会链接失败，不是“返回 0”）。本工程已置 1，于是同时得到 LVGL 自带的角标显示：
    “xx FPS / xx% CPU”（LV_USE_PERF_MONITOR_POS = BOTTOM_RIGHT），CPU 百分比即刷新耗时占比。
    自绘的 uptime / mem 标签因此移到左下角（BOTTOM_LEFT，x=12），避免与角标重叠。
    程序侧读法：g_app_lvgl_fps（累计平均帧率，运行越久越平滑，不能当最近一秒性能）与
    g_app_lvgl_flush_per_s（每秒 flush 块数）由 500 ms 的 lv_timer 采样；帧率上限
    ≈ 1000 / LV_DISP_DEF_REFR_PERIOD = 33 fps，界面静止时更低属正常。
    注意事项：角标本身也在刷新里绘制，会略微增加 CPU 占比；这个数是“渲染耗时占比”，
    不是 MCU 总占用率。
    【实测】用户 2026-11-30 01:41 Rebuild 0 Error / 18 Warning（告警集合与上一版一致）并烧录：
    右下角 FPS/CPU 角标正常显示、与自绘标签无遮挡、界面无异常。开 perf monitor 相对上一版
    增加 Code 688 B、RW 20 B、ZI 28 B；此时 ER_IROM1 0x37F58/0x60000（约 224 KB/384 KB），
    RW_IRAM1 0x156E0/0x20000（约 85.7 KB/128 KB）。

  【开关与互斥】
    APP_LVGL_ENABLE 定义在 User/APP/APP.h（不能定义在被它包住的头里，见 T017 的 R01）：
      = 1（当前值）：初始化 LVGL 并建 GUI 任务，屏幕归 LVGL；
      = 0         ：完全不碰 LVGL，同时应把 APP_LCD_TEST_ENABLE 置回 1 才有人初始化屏幕。
    APP_LCD_TEST_ENABLE 当前为 0（app_LcdTest.h）：整个 app_LcdTest.c 体不参与编译，
    只保留源码与上板步骤，作为“怀疑 LVGL 时回退到裸驱动自检”的对照路径。
    两者同时非零由 User/APP/APP.c 顶部的编译期检查（#if 两个宏同时 != 0 -> #error）拒绝构建；
    两个都为 0 合法（没人初始化屏幕）；不设运行时互斥锁（T018-R01/P2）。
    app_Lvgl.c 整个文件体由 #if (APP_LVGL_ENABLE != 0) 包裹，关掉时连 static 缓冲都不占 RAM。
    本开关与 APP_BSP_MOTOR_ENABLE 无关：LVGL 不会使能电机。

  【RAM / Flash 口径（按用户 2026-11-29 的构建结果推）】
    LVGL 静态池 32 KB + 单缓冲 19.2 KB + GUI 任务栈 4 KB 是新增 RAM 的大头；
    字库与 lv_conf 常量表落 Flash。之前一次“0 Error 但 lcd.o 为 0 字节”的构建
    就是 R01 的翻版（宏在被包含的头里定义），改宏位置后才真正编进来。

  【已验证 / 未验证】
    已验证（2026-11-30）：用户 Rebuild 0 Error / 18 Warning（剩余告警全部为 LVGL 上游
    #188/#546/#111/#68，未改第三方源码）；烧录后 LVGL 界面正常显示（深色背景、标题、
    屏 ID/分辨率、进度条动画、spinner、运行时长、池余量）；程序体积 Code=209936 B、
    RO=18584 B、RW=744 B、ZI=86984 B，map 的 ER_IROM1 用 0x37CA8 / 0x60000（约 228 KB /
    384 KB），RW_IRAM1 用 0x156B0 / 0x20000（约 85.7 KB / 128 KB）。
    未验证：刷新观感与撕裂、lv_timer_handler 5 ms 周期内的 CPU 占用、GUI 任务栈余量
    （1024 字是否够 lv_refr 峰值）、32 KB 池在长时间 spinner 动画下的余量、长时间运行
    的内存稳定性、宏 0 回退路径、未接屏时的失败路径。


--------------------------------------------------------------------------------
十二、User/main.c 的当前流程（T018：双灯 + LVGL 界面任务，电机默认关闭）
--------------------------------------------------------------------------------

【结构】main 只做三件事——板级初始化、创建任务、启动调度器，没有编译期模式开关：
  NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4)（全局分组 4 位抢占/0 位子优先级，
                                                   必须先于任何 NVIC_Init；留在 main
                                                   因为它是内核级公共前提）
  ->  App_Init()          （User/APP/APP.c 编排 -> app_Bsp.c 的 App_Bsp_Init）
  ->  App_CreateTasks()   （创红 500 ms、绿 200 ms 两任务；APP_LVGL_ENABLE 非 0 时再创 GUI 任务，
                             APP_BSP_MOTOR_ENABLE 非 0 时再创 10 ms 电机测试任务，全部成功才 pdPASS）
  ->  vTaskStartScheduler()（此后不返回）
  ->  App_SchedulerExited()（仅在调度器意外返回时执行：记录故障、全板关断、停机）

【User/APP 下的模块划分（2026-11-09 起；T015/V1 增电机任务，T023/V1 更名 app_MotorCtrl 并转为 B 路 PI 闭环；T017/V2 增 app_LcdTest，T018 增 app_Lvgl）】
  APP.c/.h            只做编排：Init / CreateTasks / SchedulerExited，不含外设细节
  app_Bsp.c/.h        App_Bsp_Init() = 电机初始化 + 四键初始化 + 两灯灭（四键仅宏非 0）；
                      App_Bsp_SafeOff() 全板关断，App_Bsp_LedsOff() 只关灯
  app_Tasks.c/.h      故障记录 + 全板关断 + 停机 + Malloc/StackOverflow/vAssertCalled 三个钩子
  app_Led.c/.h        App_Led_Create() + 红 500 ms / 绿 200 ms 两个任务
  app_MotorCtrl.c/.h  App_MotorCtrl_Create() + 四键 10 ms 采样任务（消抖、焦点调参、B 路 PI 计算、限幅、保护锁存；C 路保持零输出）
  app_Lvgl.c/.h       App_Lvgl_Init()（读 ID、lv_init、注册显示、画首屏）+ App_Lvgl_Create()
                      + GUI 任务（优先级 2、1024 字栈、5 ms 周期调 lv_timer_handler）
  app_LcdTest.c/.h    T017/V2 的裸驱动自检任务；T018 起 APP_LCD_TEST_ENABLE=0，整份不编译，
                      留作“怀疑 LVGL 时回退到裸驱动”的对照路径
  (LVGL 端口)         Middlewares/LVGL/LVGL/porting/lv_port_disp.c/.h
                      lv_port_disp_init() 注册显示驱动；disp_flush() 写屏（按教程启用）；
                      缓冲 disp_buf_1[240*40]、flush 计数 g_lv_port_disp_flush_count

【app_Bsp 做什么】
  Motor_Init() / Motor_SafeOff()   宏非 0 走 Init（TIM9 就绪、STBY 低、两路 CCR=0、四个方向脚低，
                     但不自动使能）；为 0 走 SafeOff，完全不碰按键
  Key0/1/2_Init + KeyUp_Init       仅宏非 0：四键配成输入（三路上拉、PA0 下拉）
  Led1_Init() / Led2_Init()        DS0 红灯 PF9、DS1 绿灯 PF10，推挽输出，返回时熄灭
  故障路径 App_Bsp_SafeOff() = Motor_AllOff() + App_Bsp_LedsOff()，初始化前调用也安全
  只做"聚合"：不碰寄存器、不 include main.h/FreeRTOS、不设 NVIC 分组、不建任务、不打印、
  不延时；可重复调用并回到"电机停、两灯灭"。
  app_MotorCtrl 直接读按键、直接写 Motor，不经 app_Bsp；app_Bsp 只管上电安全状态。
  驱动不反向 include 应用头文件；app_Led 的两个任务在运行期仍直接调用 Led1/Led2。

【任务参数】红/绿两任务栈各 256 字（1024 字节）、优先级 1；GUI 任务 "LVGL" 1024 字、优先级 2；
  电机控制任务 "MTR" 448 字（1792 B）、优先级 4（高于 GUI(2)/IMU(3)，避免 10 ms 拍被界面重绘挤占）、B 路闭环 PI。
  日志任务 "LOG" 320 字、优先级 3（低于 MTR(4)、高于 GUI(2)，否则串口行排不空会持续丢条）。
  网络任务 "NET" 512 字、优先级 3（2026-12-04 由 1 提到 3：原来低于 LOG(3)，[MOTOR] 每 100 ms
  阻塞发一行就把「发 AT → 收 OK」的整个事务切开，应答落在无人处理的窗口里被后续 URC 覆盖，
  现场表现为「卡在探测模块（AT）、收=0」；改后与 GUI/IMU/LOG 同级轮转，仍低于 MTR(4)）。
  遥测任务 "TLM" 512 字、优先级 1；DHT 任务优先级 4（与 MTR 同级，整帧关中断见 R16）。
  节拍：MTR 用 DWT 定拍（App_MotorCtrl_Pace：vTaskDelay(1) 轮询到 DWT 满 10 ms，落后超 4 个周期直接重对齐），
  不再用 xTaskDelayUntil + pdMS_TO_TICKS —— 实测 tick 粒度可能远大于 1 ms，会把 10 ms 一拍放大成 30~50 ms，
  直接触发 30 ms 超限保护锁存成 fault=2。其余任务仍用 xTaskDelayUntil + pdMS_TO_TICKS，等待都在临界区之外。
  idle 任务由内核按 configMINIMAL_STACK_SIZE = 128 字创建。

【时基】SysTick 已整套交给 FreeRTOS 端口：User/FreeRTOSConfig.h 把
  xPortSysTickHandler 直接映射为 SysTick_Handler，端口在 xPortStartScheduler() 内
  配置 LOAD = 168000000/1000 - 1 = 167999（1 tick = 1 ms）。因此：
  - User/stm32f4xx_it.c 不再定义 SVC/PendSV/SysTick 三个处理函数，也不再调 SysTick_ISR()；
  - 不得再调用 SysTick_Init()/delay_init()，也不得在 RTOS 入口里用 SysTick_DelayMs/Us
    或 delay_get_ms()（它们依赖被接管的 SysTick 节拍）；
  - 需要等待一律用 vTaskDelay/pdMS_TO_TICKS；仅需微秒忙等时可用 Dwt_Init() +
    Dwt_DelayUs（DWT 与内核节拍无关），但忙等会占住 CPU，需自行评估。

【可观察量（Keil Watch 加这些名字）】
  g_app_red_task / g_app_green_task        任务句柄（非 0 表示已创建）
  g_app_red_create_ret / g_app_green_create_ret   xTaskCreate 返回码（pdPASS=1，失败=-1）
  g_app_red_count / g_app_green_count      两任务动作次数，应持续增长
  g_app_lvgl_task / _create_ret            GUI 任务句柄与创建返回码（宏 0 时为 0/pdFAIL）
  g_app_lvgl_ok / _lcd_id / _width / _height   初始化结果、读回屏 ID 与分辨率
  g_app_lvgl_handler_count / _flush_count  lv_timer_handler 调用次数与 flush 次数（都应增长）
  g_app_lvgl_ui_value                      lv_bar 当前值（动画在跑则持续变化）
  g_app_fault                              故障码：0 正常 / 1 任务创建失败 / 2 调度器返回 /
                                           3 栈溢出 / 4 堆失败 / 5 断言 / 6 电机控制路径失败
  g_app_motor_ctrl_task / g_app_motor_ctrl_create_ret   电机控制任务句柄与创建返回码
  g_app_motor_ctrl_b_duty / _c_duty         B/C 两路“已被接受”的有符号占空比（%）
  g_app_motor_ctrl_b_status / _c_status     最近一次 MotorB/MotorC_SetDuty 返回码（0=OK）
  g_app_motor_ctrl_scan_count / _event_count  扫描轮数与接受的按键事件数
  g_app_motor_ctrl_motor_on                 1 = 已显式 Motor_Enable() 成功
  [T023/V1 追加] g_app_motor_ctrl_b_target_rpm / _b_error_x10 / _b_integral_x10 / _sample_valid /
                 _dt_us / _dt_max_us / _overrun_count / _resync_count / _pi_fail / _fault：闭环目标、
                 误差、积分项（0.1 精度）、样本有效标志、实测周期、最大周期、超限与重同步计数、
                 PI 失败次数与锁存故障码
  [焦点调参] g_app_motor_ctrl_focus / _kp / _ki / _kd / _tune_count：当前焦点项（0=TGT/1=Kp/
                 2=Ki/3=Kd）、三个当前生效增益与改动次数；LCD 面板与遥测只读这些快照
  g_app_fault_file / g_app_fault_line      故障位置（断言与钩子传入）
  g_app_fault_task                         栈溢出钩子记录的任务名
  xTaskGetIdleTaskHandle()                 读 idle 任务句柄，确认内核已创建
  uxTaskGetStackHighWaterMark(handle)      读任务栈余量（单位：字，越大越空闲）

【不再保留】G60 原始 NMEA 转发主循环、USART1 提示、Uart5_Init 调用均已从 main 移出；
  Uart5.c/Usart1.c/DHT11.c 与 EncoderB.c/EncoderC.c/PID.c 虽已登记在工程内，本入口不调用其
  初始化，UART5 接收中断保持关闭。Key0/1/2 + KeyUp + Motor 由 app_MotorCtrl 使用（宏非 0 时），
  但只用即时读接口，不调旧的 KeyN_Scan。编码器测速、PID 闭环、DHT11 采样、延时测量、FIFO
  自检的历史编排都已从 main 删除，复现需另建测试入口。

【接线】本入口用板载 LED（PF9/PF10）、B/C 停机七线（见第六节）与四个按键（PE4/PE3/PE2 低有效、
  PA0 高有效，见第五节）；G60 见第九节；TFTLCD 屏走 FSMC Bank4（D0~D15/CS/RS/RD/WR/BL，
  接线与地址见第十节），LVGL 界面见第十一节，调试串口见 Drivers/SYSTEM/readme.txt。

--------------------------------------------------------------------------------
十三、IMU（USART6 循环 DMA + YIS 协议解析，T019/V1）
--------------------------------------------------------------------------------

  【定位】分三层："把字节搬进 FIFO"（Usart6，Drivers/SYSTEM/usart）、"把字节流解析成帧"
  （Imu，本目录）、"任务 + 超时 + 快照"（User/APP/app_Imu）。Imu.c 不 include 任何
  STM32/FreeRTOS 头，可脱离硬件单测；Usart6.c 不依赖 RTOS，ISR 只返回"是否有新数据"，
  是否唤醒任务由上层决定。

  【硬件占用】USART6：TX=PC6（AF8，首版不初始化）、RX=PC7（AF8，内部上拉）；DMA2_Stream1
  Channel5，外设→内存、字节宽度、内存自增、循环模式；NVIC 中 USART6 与 DMA2_Stream1 均
  抢占优先级 6、子优先级 0（PriorityGroup_4）。全工程 grep 确认此前无第二处引用。

  【缓冲与容量】DMA 循环缓冲 512 B（.bss，主 SRAM，不进 CCM）；软件 FIFO 复用
  CircleBuffer，2048 B 存储（可用 2047 字节）。512 B 满线速约 11.1 ms 一圈，FIFO 从空到满
  约 44.4 ms；100 Hz × 79 B 对 460800 8N1 的占用约 17%。

  【中断分工】USART6 向量只处理 IDLE 与 ORE/FE/NE/PE；DMA2_Stream1 向量处理 HT/TC/TE/
  DME/FE。两个向量共用同一个"已消费位置" s_rx_pos：先算跨度、再搬运，同时到达或重复进入
  都不会重复拷贝。ISR 内只做清标志、算跨度、有限拷贝、计数、返回是否有新数据；解析、
  浮点、printf、LVGL、动态分配一律不在 ISR。FromISR 通知由 App_Imu_IsrNotify() 完成，
  且只在 IMU 任务首次运行后生效（避免调度器启动前调用内核接口）。

  【已知限制】NDTR 只反映当前写指针。若一整圈（约 11.1 ms）内两个中断都没被服务，首次
  进入时只能看到"位置未变"，这段数据会丢失且不计数；正常调度下不会发生，长时间关中断的
  调试场景需自行注意。

  【协议要点】帧 59 53 | TID(2) | LEN | payload | CK1 CK2，总长 LEN+7、上限 262。校验是从
  TID 低字节起的 8 位累加和 a/b（不覆盖 59 53 与两个校验字节）。payload 为重复的
  ID(1)+LEN(1)+DATA(LEN)。本轮解析 0x01/0x10/0x20/0x30/0x31/0x40/0x41/0x51/0x52；欧拉角
  0x40 的三个分量顺序是 pitch、roll、yaw；0x41 是四元数 q0~q3。未知 ID 按长度安全跳过，
  已知 ID 长度不符或 TLV 越界判整帧无效；校验正确的空 payload 只计入 frames_valid，
  不刷新姿态。

  【接口】Usart6_Init(baud)/IsReady/Read/GetStats/ResetStats/IrqHandler；
  Imu_Init/Reset/Feed/GetLatest/GetStats/SelfTest；App_Imu_Init/Create/IsrNotify/
  GetSnapshot。快照含 online、age_ms、frames、rx_bytes、stack_min、frame、parse、uart。

  【一致快照（T026-R05，2026-12-06）】IMU 任务每轮采集收尾时，把 online、
  frames、rx_bytes、stack_min、frame、parse、uart 与按当拍时间戳算好的
  age_ms/rx_age_ms 组装成一块，在短临界区内整体发布；App_Imu_GetSnapshot()
  只拷这份副本，不再分次读全局量、也不在读者侧重算年龄。代价是最旧年龄差
  一个采集周期（APP_IMU_WAIT_MS = 20 ms），换来的是“数值/有效性/时间”同源。

  【可观察量】g_usart6_stats（dma_bytes/fifo_bytes/drop_full/ev_ht/ev_tc/ev_idle/
  err_ore/err_fe/err_ne/err_pe/dma_te/dma_dme/dma_fe/dma_restart）；g_imu_stats
  （frames_total/frames_valid/err_crc/err_len/err_tlv/err_empty/resync_drop/tid_*）；
  g_app_imu_frames/online/rx_bytes/stack_min/gyro_z/yaw/selftest/selftest_fail。

  【自检】APP_IMU_SELFTEST_ENABLE=1 时在 App_Imu_Init() 内跑 7 组用例（整帧、逐字节、
  重叠帧头、坏校验后重同步、两帧粘包、未知 ID + 零长度 TLV、空 payload），结果写
  g_app_imu_selftest 与 g_app_imu_selftest_fail，并打印一行；默认 0，不占启动时间。
  自检代码本身始终参与编译（约 1 KB Flash：95 B 示例帧常量 + 校验/比对函数），
  宏只控制是否在初始化时执行。

  【串口日志】APP_IMU_LOG_ENABLE=1（默认；用户 2026-11-30 要求用串口助手直接看数据，
  偏离 AP.5 的"日志默认关闭"）。APP_IMU_LOG_CN=1（默认，中文文案）。每 100 ms 一行，
  走 USART1 115200 8N1：

  【IMU】在线=1 帧=12345 序号=37440 字段=01F 欧拉角 -0.727 0.638 -155.831 角速度 0.172 0.373 0.053 加速度 -0.122 -0.119 -9.790 温度=25.10

  【编码】中文以 UTF-8 字节存进 Flash（源文件本身是 UTF-8），串口助手的编码必须选
  UTF-8，否则中文显示为乱码。只支持 ANSI/GBK 显示的助手把 app_Imu.h 的
  APP_IMU_LOG_CN 改 0，输出换成同义的 ASCII 英文（`[IMU] on=1 fr=… tid=… mask=…`），
  语句结构与参数完全一致，只是标签不同。

  - 欧拉角顺序 pitch/roll/yaw（度）；角速度单位 deg/s；加速度单位 m/s²；温度单位 ℃。
  - 字段是本帧有效字段位图（bit0 加速度、bit1 角速度、bit2 欧拉角、bit3 四元数、
    bit4 温度、bit5 磁场、bit6/7 时间戳、bit8 导航状态）。未出现的字段打印 "--"，
    不会显示成 0。
  - 尚未解析出帧时打印链路诊断：`【IMU】在线=0 帧=0 字节=… 缓冲=… 校验错=… 长度错=…
    字段错=… 待收=…`，用来区分"没接线"与"协议不匹配"。
  - 单行约 175 字节（中文标签每字 3 字节），10 Hz 约 1.75 kB/s，115200 下占约 15%，
    一行阻塞发送约 15 ms。要更快：提高 USART1_BAUDRATE（Usart1.h，须与实际串口助手
    一致），或加大 APP_IMU_LOG_PERIOD_MS 降频。100 Hz 实时打印在 115200 下带宽不够。
  - 打印只在 IMU 任务（优先级 3）里做，不在中断里；期间 DMA 继续搬运，
    2 KB FIFO 提供约 44 ms 余量。

  【开关】APP_IMU_ENABLE（APP.h，默认 1）。为 0 时 APP.c 不再包含 app_Imu.h、不调用
  App_Imu_Init/App_Imu_Create；it.c 的两个向量与三个驱动文件仍在工程内参与编译（符号被
  引用），但 Usart6_Init 从未执行，中断不会到来。要彻底剔除需把 Usart6.c/.h、Imu.c/.h、
  app_Imu.c/.h 与 it.c 的两个 handler 一并移除。

--------------------------------------------------------------------------------
十四、ESP-01S（USART3 AT/MQTT 适配，T021/V1）
--------------------------------------------------------------------------------

  位置：Drivers/BSP/ESP01S/ESP01S.c 与 ESP01S.h（工程分组 Drivers/BSP）。
  这一层只做“字节流 -> 完整行 -> 结果/URC”的解析与“同一时刻只有一条 AT 命令在途”
  的事务控制；串口字节由 SYSTEM 层的 Usart3 提供，业务流程（入网/MQTT/发布）在
  User/APP/app_Net.c。

  公开接口
    Esp01s_Init(tx, cb)          绑定发送回调与事件回调，清空解析状态
    Esp01s_Reset()               丢半行/半包与事务状态（模块重启、重新入网前）
    Esp01s_IsBusy()              是否有命令在途（WAIT/PROMPT）
    Esp01s_GetState()            IDLE/WAIT/PROMPT/DONE_OK/DONE_FAIL/DONE_TIMEOUT/NEED_RESET
    Esp01s_Begin(cmd)            发一条 AT 命令（自动补 CRLF），成功即进入在途
    Esp01s_BeginPubRaw(topic,payload,len)  RAW 发布三段式，收到 '>' 后自动写数据
    Esp01s_Timeout()             上层判定超时：WAIT -> DONE_TIMEOUT；PROMPT -> NEED_RESET
    Esp01s_Cmd_*()               Probe/EchoOff/Gmr/SysStoreOff/CwModeStation/CwJap/
                                 CipStaQuery/CwJapQuery/MqttUserCfg/MqttConnCfg/MqttConn/
                                 MqttSub/MqttConnQuery/MqttClean/Raw
    Esp01s_Feed(data,len)        喂入串口原始字节（长度任意，可跨行边界）
    Esp01s_GetLine/GetTopic      最近一条完整行 / 最近一次 SUBRECV 主题（诊断用）
    Esp01s_GetStats/ResetStats   统计快照与清零
  回调：void cb(Esp01s_Event_t evt, const char *topic, const uint8_t *payload, uint16_t len)
    事件 OK/FAIL/READY/PROMPT/WIFI_UP/WIFI_DOWN/MQTT_UP/MQTT_DOWN/SUBRECV/PUB_OK/PUB_FAIL/
    UNKNOWN；UNKNOWN 时第二个参数是整行文本，SUBRECV 时是主题名。

  解析规则（与 AT.3 对应）
    - 只认 CR/LF 作为行结束，IDLE 不是报文边界；半行跨 Feed 调用保留。
    - 结果判定用整行/行首前缀匹配，不用 strstr("OK")：payload、主题、SSID 里出现
      “OK”“ERROR”“+MQTTCONNECTED”都不会被误判。
    - +MQTTSUBRECV:<id>,"topic",<len>,<data> 按声明长度精确消费数据段，数据里可含
      逗号、引号、CRLF、甚至 “OK”；长度 0 时立即回调；数据后固定跟的 “\r\nOK” 被吞掉
      并计入 swallow_ok。
    - RAW 发布：前缀命令的 OK 不算成功，必须等到 '>' 后写完 payload、再等
      +MQTTPUB:OK/FAIL；payload 中途超时软件无法自救（模块仍在等数据），进入
      NEED_RESET 等人工复位，不无限重发。
    - 超时后打开的“迟到应答隔离窗口”只丢弃结果行，URC 仍照常分发。
  缓冲（全部文件作用域 static，主 SRAM）
    行 320 B、SUB 头 192 B、主题 96 B、payload 384 B、命令构造 256 B、回显暂存 256 B；
    超长行丢弃到行尾并计数，超长主题/payload 按声明长度整段丢弃并计数 sub_drop。
  参数安全
    SSID/密码/主题/客户端 ID 里的 CR、LF、引号、反斜杠一律拒绝（返回 0 并计数
    bad_param），从根上防止把一条命令注入成两条；密码类命令不打印、不进日志。

  一致快照（T026-R05，2026-12-06）
    App_Net_GetSnapshot() 的 20 多个字段由网络任务在不同时刻刷新（状态机推进、
    AT 应答、发布/确认各有各的时机），旧实现分次逐个读会把“旧状态 + 新计数”
    拼在一起。现在整块拷贝放在一个短临界区里：不解析、不格式化、不访问串口，
    拷完立即退出。ip 本来就是按值带出去的（uint32 数值），读者不再持有指针。

  接线（P2 隔离板载 RS232，必须走 MCU 的 TTL 侧）
    STM32 PB10(USART3_TX, AF7) -> ESP-01S RX
    STM32 PB11(USART3_RX, AF7) <- ESP-01S TX
    115200-8N1、无硬件流控；ESP-01S 的 CH_PD/EN 需上拉（本板未接 GPIO，无法软复位），
    VCC 3.3 V 且供电能力要够（发射瞬间峰值电流大，掉压会导致复位）。

--------------------------------------------------------------------------------
十五、GNSS（G60 NMEA0183 RMC/GGA 解析 + 接收任务，T025/V1）
--------------------------------------------------------------------------------

  位置与分组：解析层 Drivers/BSP/GNSS/Gnss.c 与 Gnss.h（工程分组 Drivers/BSP，
  IncludePath 需 ..\Drivers\BSP\GNSS）；接收与快照层 User/APP/app_Gnss.c 与
  app_Gnss.h（分组 User/APP）。串口字节仍由第九节的 UART5 提供，本模块不新增
  中断入口、不改 NVIC、不启用 DMA。

  接线与参数：同第九节（G60 5/TX -> PD2 UART5_RX；G60 6/RX -> PC12 保留不发；
  9600 / 8N1 / 无流控；G60 出厂 1 Hz 输出 NMEA 文本）。模块 3/PPS、4/RESET 悬空。

  解析范围（首版）
    RMC：UTC 时间、状态 A/V、纬度/经度、地面速度、真航向、日期、模式（可缺省）。
    GGA：UTC 时间、定位质量因子、参与解算卫星数、HDOP、海拔。
    不解析 GSV/GSA（无卫星列表、无 PDOP/VDOP），不做融合、滤波、航位推算，
    不下发任何配置命令（协议文档中的 CASIC 段 G60 不支持，故不实现）。
    标准 talker（GP/GN/BD/GL/GA/GB…）不受限，按语句类型 RMC/GGA 分发；
    其他类型（GSV/GSA/VTG/GLL/ZDA…）整句跳过并计入 drop_unknown。

  帧处理
    - 以 '$' 起始、CR 或 LF 结束；半帧跨 Feed 调用保留，遇到新的 '$' 或非可打印
      字节即放弃当前帧并重新同步，绝不把半帧拼成一句。
    - 单帧上限 GNSS_SENTENCE_MAX=120 B，超限丢弃并计入 drop_overlong，之后仍能
      同步到下一句。
    - 校验和为 '$' 与 '*' 之间所有字节的异或，后跟两位十六进制；'*' 不在帧尾倒数
      第三位、十六进制非法或异或不符都计 drop_checksum/drop_format，且不刷新定位。
    - 字段按逗号切分且保留空字段（连续逗号产生长度为 0 的字段），不用“吞空”的
      分词器；RMC 前 10 段、GGA 前 10 段为必需，其余可缺省（兼容不同 NMEA 版本）。

  数值与单位
    经纬度：ddmm.mmmm / dddmm.mmmm，小数点前必须 4 位（纬）或 5 位（经），分必须
      < 60，纬 ≤90、经 ≤180；转十进制度并带符号（南纬、西经为负）。存 double，
      分辨率优于 1e-9 度；float 的 ~7 位有效数字不足以表达 0.1 m 级坐标。
    地面速度：RMC 节 -> m/s，乘 1852/3600（1 节 = 0.514444… m/s），存 float。
    真航向：0~360 度，存 float；与车体姿态角无关，不可当作 yaw 使用。
    海拔：GGA 第 10 段，单位 M，存 float；HDOP 无量纲，存 float。
    空字段一律判“不可用”，不会被当成合法 0：例如 RMC 速度为空的句子里
    speed_valid=0，而不是 0 m/s。

  定位有效性与新鲜度（快照字段级）
    link_alive   最近 3000 ms 内收到过校验通过的语句（断线判据）。
    fix_valid    最近一次解析判为真实卫星解、且坐标年龄未超阈值。
    position_valid / historical  位置可立即用于导航 / 位置只是历史缓存。
    fix_kind     GNSS_FIX_NONE / SATELLITE / ESTIMATED：GGA 质量 6、RMC 模式 E
                 归为 ESTIMATED（推算），GGA 质量 8（仿真）与 0 归 NONE，
                 绝不把任何非零质量当作正常定位。
    rmc_status / rmc_mode / quality / satellites 原样保留供显示与排障。
    *_age_ms     rx / position / time 三个年龄，无有效数据时为 0xFFFFFFFF。
    过期阈值默认 GNSS_STALE_MS=3000（1 Hz 下连续 3 个周期），可用 Gnss_SetStaleMs
    调整；超阈值后 fix_valid=0、historical=1，坐标保留但明确标为历史，不清零伪造新值。
    坏校验/未知语句不刷新定位时间——所以“连续无解语句”与“线路断开”在快照上可区分：
    前者 link_alive=1、fix_valid=0，后者两者都为 0。
    协议 UTC 与日期原样提供（hh:mm:ss + 毫秒、dd/mm/20yy），不改系统时钟。

  公开接口（Gnss.h，纯软件，无 UART/RTOS 依赖，时间戳由调用方传入）
    Gnss_Init()                              清状态与统计，恢复默认过期阈值
    Gnss_Reset()                             只清解析状态（丢半帧/重启解析前）
    Gnss_Feed(data, len, now_ms)             喂入任意切分的字节流，可一次多句
    Gnss_GetSnapshot(out, now_ms)            取字段级快照并算好各年龄，1=成功
    Gnss_GetStats(out)                       解析统计快照
    Gnss_SetStaleMs / Gnss_GetStaleMs        过期阈值读写
    Gnss_SelfTest(&fail_mask)                12 个用例的解析器自测，默认不自动运行

  app_Gnss（User/APP）
    App_Gnss_Init()       Gnss_Init + Uart5_Init(9600)，不建任务、不打印
    App_Gnss_Create()     xTaskCreate("GNSS", 优先级 2、栈 384 字、10 ms 超时轮询)
    App_Gnss_GetSnapshot(out)  其他模块唯一读取入口（短临界区拷贝 + 现取 UART 统计）
    App_Gnss_SelfTest()   转发 Gnss_SelfTest，结果写 g_app_gnss_selftest/_fail
    任务单轮最多读 APP_GNSS_PASS_BYTES_MAX=256 B（每次 Uart5_Read 最多 64 B），
    9600 8N1 实际约 960 B/s，单轮上限远高于 10 ms 内的到达量；读完即发布快照并
    让出 CPU，不做整句阻塞等待，也不清空 FIFO 才算结束。
    快照用“单写多读 + 短临界区拷贝”发布，解析与浮点换算都在临界区之外。
    UART5 的 RXNE 中断保持第九节写法，本模块不注册任何 ISR 回调。

  统计（Gnss_Stats_t + Uart5_Stats_t，Watch 观察）
    rx_bytes / sentences / rmc_ok / gga_ok / rmc_invalid / gga_invalid；
    drop_checksum / drop_format / drop_overlong / drop_field / drop_unknown / resync；
    pending（当前半帧长度）；UART 侧另有 drop_full 与 err_ore/fe/ne/pe。
    默认不打日志（APP_GNSS_LOG_ENABLE=0），不把原始 NMEA 转发到 USART1。

  定位状态镜像（2026-12-04 上板排查时新增，Watch 直接读，无需限定语法）
    g_app_gnss_fix_valid / _fix_kind / _satellites / _hdop_x100 / _lat_deg /
    _lon_deg / _alt_m / _rmc_ok / _rmc_invalid / _gga_ok / _drop_checksum /
    _position_age_ms；由 App_Gnss_Publish() 在发布快照后同步，只供观察，
    不参与任何业务判断。判读：fix_valid=1 才有当前坐标；satellites>0 但
    fix_valid=0 是“有星未收敛”；rmc_ok 增长说明 RMC 状态 A，rmc_invalid
    增长说明状态 V；position_age_ms=0xFFFFFFFF 表示从未拿到有效位置。

  资源与阶段开关
    静态 RAM：帧缓冲 120 B + 快照/统计约 200 B + 任务栈 1536 B；无 DMA、无定时器。
    堆预算：正常业务全开时任务栈字数和约 4224 字，加 GNSS(384 字)与各 TCB 后
    接近 configTOTAL_HEAP_SIZE=20 KB，余量约 1 KB，属“需首次构建后核对”的开放项
    （xTaskCreate 失败会走全板关断故障，不会静默）。
    APP_GNSS_ENABLE（APP.h，默认 1）只在“正常业务（APP_TIMING_TEST_ENABLE==0）”与
    “阶段 13”下接线；阶段 1~12 的既有行为与串口占用不变。
    阶段 13 = PF9 定拍任务 + GNSS 任务 + Idle，电机 SafeOff，其余业务全部不启动；
    切法见 app_Bsp.h 的阶段说明（把 12 改成 13 重新构建，切回改 12）。
    2026-12-04 22:00 用户授权后将 APP_TIMING_TEST_ENABLE 切到 13 供上板自测，
    测试完改回 12 即恢复本轮前的配置。

  看不到 g_app_gnss_* 符号时的排查（走通过一次，2026-12-04）
    现象：Keil Watch 里没有 g_app_gnss_sentences，或显示未定义。
    原因：阶段宏仍是 12 时，App_Gnss_Init/Create 没有调用点，链接器 --remove 会把
    app_gnss.o 与 gnss.o 的每个函数段连同 .data/.bss 全部剔除，符号根本不进 axf。
    判据：Projects/Listings/Demo.map 里出现 `Removing app_gnss.o(i.App_Gnss_Init)`
    与 `Removing gnss.o(i.Gnss_Feed)` 即为未接入；改宏并 Rebuild 后这些行应全部消失。
    Watch 使用：程序停下或勾 View→Periodic Window Update 才有刷新值；static 的
    s_pub 用 `\\app_Gnss\\s_pub` 限定访问；正常运行 1 s 应看到 sentences +10、
    rx_bytes +270 左右。

  位置上报到服务器（2026-12-04 新增，配合云端，属 app_Telemetry 职责）
    落点：User/APP/app_Telemetry.c（不新增文件，复用已有的主题拼装、seq、
    单槽等待确认与重发）。GNSS 层只提供快照，不做网络。
    主题：devices/{id}/gnss（与 devices/{id}/telemetry、/status 并列），
    id 仍由订阅主题 devices/{id}/ack 反推。
    频率：每 APP_TELEMETRY_GNSS_PERIOD_S=5 s 一拍（v2，2026-12-04 晚修正）。
    原设计的“位移超 30000 微度补发一拍”已删除：30000 微度 = 0.03°，纬度方向约
    3.3 km，与注释里写的 3 m 差了 1000 倍（Codex 复审第 2 条）。按米做位移触发要
    按纬度换算、经度还要乘 cos(lat)，且静止时定位抖动会误触发，留到下一轮单独做。
    定点整数，不使用 %f（Keil 的 vsnprintf 默认不带浮点格式化）：
      lat/lon 微度 int32（南纬/西经为负，四舍五入到微度）、alt_cm、spd_cms、
      cog_mdeg（毫度）、hdop×100、sats、age_ms、link、fix、kind。
    未定位（fix=0）时不发坐标字段，只发 link/fix/sats/hdop/age_ms：这样服务器能
    区分“模块在线但没星”和“模块断线”，也不会把 (0,0) 画到几内亚湾。
    与遥测共用单槽的调度（v3，2026-12-04 按 Codex UP-R02/R06 重定）：
      每一拍只发一条。顺序：先在心跳/网络/忙任何分支之前维护 GNSS 到期标记
      （用真实 RTOS 时间 uptime_s 判 5 s 周期），再发心跳；心跳那一拍只发心跳，
      GNSS 与遥测顺延一秒——待发标记不会因为心跳占拍而丢（修正前标记在
      “空闲且心跳未发”的分支里置位，第 15/45/75 秒整拍漏掉，无法顺延）。
      非心跳拍：槽空闲且有待发标记 → 发 GNSS（读最新快照，不补发历史报文）；
      槽被占 → gnss_skip++ 并保留标记，下一秒再试；真正发出去才清标记。
      GNSS 之后不再等 ACK：那一秒的普通遥测自然少一条（tx_skip++），慢 ACK 由
      既有有界重发兜住。已删除 200 ms 专用等待循环与 gnss_ack_wait 指标
      （UP-R06：不为“保住同秒遥测”引入阻塞等待，也不要求该计数为 0）。
    开关：APP_TELEMETRY_GNSS_ENABLE（app_Telemetry.h，默认 1）；它与
    APP_GNSS_ENABLE 的组合在编译期用 #error 检查，避免“遥测要发 GNSS 但 GNSS
    模块没编进去”变成链接错误。
    报文示例（典型有定位，242 B）：
      {"schema_version":1,"device_id":"f407dev01","boot_id":"8F3A2B1C9D0E4F57",
       "seq":117,"uptime_s":1815,"type":"gnss","link":1,"fix":1,"kind":1,
       "sats":12,"hdop":120,"age_ms":35,"lat":32647832,"lon":116242532,
       "alt_cm":4500,"spd_cms":0,"cog_mdeg":0}
    主题内版本号独立：gnss 报文 schema_version=1，与 telemetry 的 3 互不影响；
    两条主题各自冻结字段表（本小节 + 下一小节），各自回溯验版本。
    最坏长度 286 B < APP_TELEMETRY_PAYLOAD_MAX(384)，不会超长。
    本机实测（2026-12-04 上板，阶段13）：fix=1、sats=12、hdop=120、
    lat=32647832、lon=116242532，与 Watch 的 g_app_gnss_* 镜像一致。
    统计：App_Telemetry_Stats_t 新增 gnss_tx / gnss_skip / gnss_nofix，由
    App_Telemetry_GetStats() 读出，Watch 也可直接看。
    云端侧（订阅、入库、地图）属 DC 域任务，需要单独登记后再联调。

  遥测报文 v4 契约与长度核算（2026-12-05 冻结，替代 v3；v3 又替代 v2 的 compact/trunc）
    版本：schema_version=4（宏 APP_TELEMETRY_SCHEMA_VERSION）。v4 相对 v3 的变化：
      (1) B、C 两路都闭环，闭环三件套由一组扩成两组：新增 c_tgt / c_flt / c_vld；
      (2) 为了压进 384 B，电机实测五字段改短名：motor_b_rpm/motor_b_pwm/motor_b_en/
          motor_c_rpm/motor_c_pwm -> b_rpm / b_pwm / b_en / c_rpm / c_pwm。
      字段语义不变，只是名字变短；服务端过渡期必须同时接受 2、3、4 三个版本，
      按 schema_version 分支解析，不能按字段名猜。
    字段（顺序即报文顺序，名字区分大小写；device_id/boot_id 取满 16 字符）：
      schema_version u8   固定 4
      device_id      str  与主题第二段一致，≤16 字符
      boot_id        str  16 位十六进制，冷启动重取；服务端按 (boot_id,seq) 判重
      seq            u32  单调递增，心跳与 GNSS 也占号；回绕由 (boot_id,seq) 兜住
      uptime_s       u32  RTOS 开机秒数（tick/configTICK_RATE_HZ）
      b_rpm          i32  B 路实际转速 r/min，负=反转，clamp ±32767
      b_pwm          u32  B 路占空比百分点 0..100
      b_en           u8   驱动使能 0/1；两路共用一个 STBY，故只有一份使能
      c_rpm          i32  C 路实际转速 r/min，范围同上
      c_pwm          u32  C 路占空比百分点 0..100
      b_tgt          i32  B 路闭环目标转速 r/min，-1000..1000
      b_flt          u8   B 路闭环锁存故障码（App_MotorCtrl_Fault_t，0=无，1..6 见枚举）
      b_vld          u8   1=B 路编码器样本有效，0=反馈无效/超时（区分正常停车与编码器断线）
      c_tgt          i32  C 路闭环目标转速 r/min，范围同 b_tgt
      c_flt          u8   C 路闭环锁存故障码，语义同 b_flt
      c_vld          u8   C 路编码器样本有效
      dht_ok         u8   1=本拍温湿度有效，此时必带 dht_t/dht_h
      dht_t/dht_h    i32  温度 ℃、湿度 %RH，都是整数（DHT11 原生 1℃/1%RH；
                          固件里 temperature_x10/10 取整后上报，不是 0.1 单位）
      dht_age_s      i32  距上次成功采集的秒数 0..3600（>300 s 时 dht_ok 强制 0）
      iage           i32  IMU 姿态年龄 ms：-1=从未收到帧，否则 0..3600000；
                          与 imu_ok 平级、每拍都发（UP-R04：不能藏在 imu_ok=1 分支里）
      imu_ok         u8   1=本拍姿态有效，此时必带三个姿态角
      imu_pitch/roll i32  0.1°，-1800..1800
      imu_yaw        i32  0.1°，0..3599
    长度核算（2026-12-06 按 .c 真实字段名与 clamp 值逐段实测复算，UP-R06/T026-R06）：
      信封 118（"schema_version":4 + 16 字符 device_id + 16 字符 boot_id +
                seq/uptime_s 各取 4294967295）
      + 电机 63（b_rpm/c_rpm 取 clamp 极值 ±32767，b_pwm/c_pwm 取 100）
      + 闭环 68（b_tgt/c_tgt 取 ±1000，b_flt/c_flt 取 6，b_vld/c_vld 取 0）
      + 温湿度 52（dht_t 取 -40、dht_h 取 100，这是 Tlm_Clamp 的实际极值，
                  不是传感器量程；dht_age_s 取 3600）+ iage 15（3600000）
      + 姿态 61（pitch/roll 取 -1800，yaw 取 3599）
      + "}" 1  =  378 B。
      极端组合只在参数被打到上下限时出现；典型帧（id=esp01s-01、seq 5 位、
      两路转速 0、温度 24 ℃/53 %RH）实测 316 B；有定位的 GNSS 帧约 258 B。
      上限 APP_TELEMETRY_PAYLOAD_MAX=384 是 payload 字节数，不含 NUL；s_buf=385。
      余量 6 B —— 再想加字段必须先升版本并抬高上限（见下条），不要挤余量。
    超长处理：Tlm_BuildTelemetry 返回 -1 时整条放弃并 too_long++（可配日志），
      不发半帧、不截短、不改写 ok 语义；seq 不前进，下一拍重来。
    若要继续加字段：必须同时升版本号、抬高 APP_NET_PUB_PAYLOAD_MAX 与
      ESP01S_PAYLOAD_MAX(384) 并实测 AT 固件接受度，不能只在 telemetry 侧放宽。
    屏幕与串口（T026/V1）：面板每 200 ms 只读快照刷新；串口 1 只保留 app_Net 日志，
      电机/IMU/GNSS/遥测/屏幕的日志开关全部为 0（宏见各模块头文件）。

--------------------------------------------------------------------------------
十六、app_MotorCtrl（B/C 双路 PI 闭环）与 LVGL 总览面板（T026/V1）
--------------------------------------------------------------------------------

【定位】app_MotorCtrl 从“B 路单路闭环 + 焦点调参”改成“B、C 两路各自闭环、参数同源、
  按键直接加减速”。PID 算法仍是 Drivers/BSP/PID 的公共实现，本模块只管：
  取编码器样本、喂 PID、算占空比、管保护与锁存、把快照暴露给屏幕与遥测。

【为什么两路参数完全一致】用户要求 C 路与 B 路“算法参数一致”，因此头文件不新增
  一套 C 路增益，而是用别名把 C 路指向 B 路的宏：
    APP_MOTOR_CTRL_C_KP = APP_MOTOR_CTRL_B_KP = 0.5 %/RPM
    APP_MOTOR_CTRL_C_KI = APP_MOTOR_CTRL_B_KI = 0.8 %/RPM·s
    APP_MOTOR_CTRL_C_KD = APP_MOTOR_CTRL_B_KD = 0.0
  两路共用同一组 s_motor_ctrl_kp/ki/kd，改一处两路同时生效（不引入“两路不同参数”的
  可能性，避免以后整定时出现两个真值）。输出同样限 0..30%，周期 10 ms。
  口径提醒：这组增益是 B 路此前整定的初值，C 路只是沿用，**没有做过 C 路实测整定**
  （B/C 电机、编码器 CPR、负载都不同）。C 路表现异常时先按 C 路单独整定，不要当成
  参数已经验证过的默认值。

【键位（T026/V1 起）】
  KEY0    B 路加速（+10 r/min，夹在 0..60）
  KEY_UP  B 路减速（-10 r/min）
  KEY1    C 路加速（+10 r/min）
  KEY2    C 路减速（-10 r/min）
  规则：同一路的加/减同拍按下互相抵消；减到 0 即该路停车（清目标、清积分、停占空比）；
  某路已锁存故障时，按该路任一键先解除锁存、本拍不改目标（与 T023 的 KEY2 语义一致）；
  两路互不影响：B 路故障不影响 C 路继续跑，反之亦然。
  原“焦点调参（Kp/Ki/Kd 在线改）”整段删除：新键位下没有空闲键，且用户要的是
  直接加减速；要改增益就改宏重新构建。

【结构（app_MotorCtrl.c）】
  App_MotorCtrl_Path_t 每路一份：pid、target_rpm、measured_x10、error_x10、duty、
  sample_valid、fault、start_us、invalid_run_us、overrun_run、nofb_run_us、rev_run_us。
  共享项只有三个：STBY 使能（Motor_Enable 一次管两路）、增益、DWT 时基。
  每个 10 ms 节拍：四键转发 -> 两路各取一次编码器样本（Sample）-> 两路各跑 9 步
  闭环（PathCycle）-> 周期日志（默认关）。
  9 步闭环与 T023 完全同构，只是把“全局 s_pid/s_target_rpm”换成“该路 path->*”：
  目标为 0 停车 / 故障锁存立即停机 / 周期异常与无反馈样本的累计计时 / PID 输出夹到
  0..30% / 起动宽限后做反向与无反馈判定。

【保护（每路独立）】六种，触发条件互不相同，不要合并描述：
  1) SAMPLE_INVALID：连续 100 ms 拿不到有效编码器样本（读失败/时基异常），累加的是
     无效持续时间，与转速无关，用于发现编码器断线或采样被饿死。
  2) NO_FEEDBACK：有样本但转速上不去——占空比 ≥5% 且 |转速| <1 r/min 累计 1500 ms，
     用于发现电机未转、堵转、驱动未使能。
  3) LOOP_OVERRUN：连续 3 拍控制周期 >30 ms（任务被饿死/中断风暴），是时序看门狗。
  4) DIRECTION：起动宽限后见到 ≤-1 r/min 累计 300 ms（正占空比反拖），用于发现接线
     反相或编码器符号错。
  5) PID：参数非法或计算失败。
  6) DRIVER：驱动层返回非 OK（含反转未过零）。
  任一路锁存只会停该路，另一路照常。30 ms 是故障阈值，不是允许的控制抖动预算。

【对外快照】两套并存：
  (a) 一致快照（推荐，2026-12-06 起）：`App_MotorCtrl_GetSnapshot(App_MotorCtrl_Snapshot_t*)`
      在临界区内整块拷出 B/C 两路的目标/实际/占空比/状态/故障/有效位 + seq，值、有效性
      与时间戳同批，不会拼出跨拍数据；控制拍末由任务发布，屏幕与遥测都读它。
  (b) 逐字段全局量：B 路沿用 T023 的 g_app_motor_ctrl_b_*，C 路同名一套（c_duty /
      c_status / c_rpm_x10 / c_target_rpm / c_error_x10 / c_integral_x10 /
      c_sample_valid / c_fault）。这些是 Watch 用的观察量，**读取时可能跨拍**，
      业务判断请用 (a)。focus / tune_count 已删除。
  时基提醒：`Dwt_Init()` 会清零 CYCCNT 并把就绪标志置位，**不是幂等操作**；谁先调用谁
  建立时基，后调用者会重置计数，短时影响以 DWT 计算的时间差。当前启动顺序（电机任务
  里 Dwt_Init → 编码器 Init → 各模块读）未发现运行中被重复重置，作为维护约束记录：
  不要在运行期再次调用 Dwt_Init。

--------------------------------------------------------------------------------
【LVGL 总览面板（T026/V1）】
--------------------------------------------------------------------------------
  T017/T018 只有一个演示标签；T026 换成一块多行面板（仍是 240×320、Montserrat 14、
  单缓冲、GUI 任务优先级 2、栈 768 字），每 200 ms 只读各模块快照刷新，不做任何
  总线访问、不触发采样：
    第 1 行  B 路：目标/实际 r/min + 占空比百分点
    第 2 行  C 路：同上
    第 3 行  Wi-Fi / MQTT 状态（初始化中 / 连 Wi-Fi / 连服务器 / 已连接 / 退避重试）
    第 4 行  IP（未拿到时 --）
    第 5 行  DHT11：xx.x℃ xx.x%RH（无效显示 --）
    第 6 行  GNSS：FIX 或 NOFIX，卫星数与 HDOP
    第 7 行  经纬度（微度转度.五位；未定位显示 --）
    第 8 行  海拔 m + 地面速度 m/s
    第 9 行  IMU：pitch/roll/yaw（无有效帧显示 IMU --）
    第 10 行 故障/告警摘要（任一路故障码或 GNSS 断线）
  读数来源：App_MotorCtrl_GetSnapshot()（一致快照）、App_Net_GetSnapshot()、
  App_Telemetry_GetEnv()、App_Gnss_GetSnapshot()、App_Imu_GetSnapshot()、
  DHT11_GetStats()。全部是只读快照，屏幕任务不碰总线、不发起采样、不做自检。

  DHT11 诊断（2026-12-06 随驱动重做更新；屏幕只读统计，不碰总线）
    总览面板底部两行：
      "DHT ok<成功数> er<失败数> st<最近一次返回码>"
      "DHT E<下降沿数>/<上升沿数> K<应答低电平us> W<起始脉宽ms> A<应答延迟us> T<1/0>"
    返回码：0 OK、1 TIMEOUT、2 CHECKSUM、3 INVALID_ARG、4 NOT_READY(DWT 未初始化
            或上一事务未结束)、5 PROBE(12 ms 内无应答下降沿)、6 BITFLOW(边沿异常)。
    判读：
      E=41/41               -> 40 bit 已收齐，末位为 1（末位高电平 70 us 后没有收尾沿）
      E=42/41               -> 40 bit 已收齐，末位为 0（末位高 26 us 后跟一个收尾下降沿，
                               实测该模块确实有，2026-12-06 现场值）
      E 小于 41 或 42/42    -> 边沿丢失/多出，见 st=6 BITFLOW
      K 约 80                -> 应答低电平正常（合法范围 30~200 us）
      W 恒为 20 ms           -> 硬件定时正常；若明显偏大说明 TIM6 被改写或时钟配置被改
      A 约 10~50 us          -> 应答及时；A=12000 表示 12 ms 内没有任何下降沿
      st=1 且 stage=4        -> 事务超时被终止（含“完成时刻越过截止”），未解析
    st=5 且 A=12000        -> 模块未接/无供电/损坏，或线没到模块那一脚
      st=6 且 E<41           -> 收到部分边沿，多为接线接触不良或强干扰
      ok 增长但屏幕仍 "--"   -> 缓存/超时逻辑问题，不是传感器
      ok/er 长期为 0 且 T=0  -> 采集任务没建起来（堆不足）
    DQ 电平探针与 DHT11_BusProbe 已删除（T026-R02：探针要关中断采样 4 ms，与 UART5
    的 RXNE 接收抢时间）。需要确认“线是否通到模块那一脚”时，用 DHT11_BusSelfTest
    在初始化阶段回读电平，或临时用万用表配合驱动拉低（诊断代码不要留在业务路径）。
    万用表量到模块 I/O 恒为 3.3 V 不能说明什么：应答低电平只有 80 us，DC 档看不见，
    3.3 V 是板上 R75 4.7k 上拉的结果。

  DHT11 起始脉宽根因与最终修法（2026-12-05 定位，2026-12-06 改结构）
    现象：最小系统（阶段 14）下温湿度正常；只打开 IMU 就立刻失败，面板 A=12000；
          关 IMU 即恢复，再开 WiFi/GNSS 无影响。
    证据：DHT11_Stats_t.start_low_us 实测起始低电平 W>30000 us。
    机理：起始 20 ms 由 vTaskDelay 产生，tick 延时只会多不会少；IMU/WiFi 打开后 tick
          处理被拖，18~20 tick 实际落到 29~40 ms。DHT11 对超长起始低电平直接不应答。
    过渡修法（已废弃）：vTaskSuspendAll() + DWT 忙等把脉宽钉在 20 ms——能读，但会
          挂起调度 20 ms，撞上电机 10 ms 控制周期（T026-R01），且复位调度的时机
          仍在释放 DQ 之前（T026-R03），不是真正的物理保证。
    最终修法：起始段交给 TIM6 一次性计时，到点由中断释放 DQ；40 bit 交给 EXTI9
          双边沿捕获，任务侧只轮询让出 CPU。脉宽由硬件决定，与调度无关，也不再
          关中断（T026-R02）。
    验证：全量业务（APP_TIMING_TEST_ENABLE=0，电机双路+IMU+WiFi+GNSS 同开）下用户
          回报“现在很稳”，W=20 ms、A 约 15 us、ok 持续增长。该次是本结构改完后的
          用户实测；编译与烧录由用户执行，DSH 只做静态核对，改结构后尚未复测波形。

    新结构首次上板回退（2026-12-06，用户实测面板 W=65 ms、K=0、无数据）
      现象：改成 TIM6+EXTI9 后温湿度又变 "--"，面板 W=65 ms、K=0。
      根因一（必然失败）：D11_TimerArmUs 里 ticks = us * s_tim_per_us，而 s_tim_per_us
        记的是“分频前的定时器时钟 84 MHz”，于是 20 ms 被放大成 20000*84=1,680,000，
        超过 16 位 ARR 上限被截断到 65535 ticks = 65.535 ms —— 与面板 W=65 ms 完全吻合。
        DHT11 只接受 18~30 ms 的起始低电平，65 ms 直接不应答，所以 K=0、边沿为 0。
        修法：预分频之后先把“计数频率 Hz”再除 1e6 才是“每 us 的计数”：
        s_tim_per_us = (tim_clk / presc) / 1000000U（1 MHz 时=1），起始 20 ms = 20000 ticks。
        第一次修错成 tim_clk / presc（=1000000），ticks 又放大 1e6 倍并溢出，w 仍是 65 ms
        （2026-12-06 用户复测 W=65 ms、K=0 即此），第二次才改对；同时 D11_TimerArmUs
        改成先判上限再相乘，避免乘法溢出后悄悄落进 16 位范围。
      根因二（修好根因一后才会暴露）：TIM6 到点释放总线这一下本身就是上升沿，EXTI
        已经在监听，会被当成“应答上升沿”写进 s_rise[0]，导致 ack_low = rise[0]-fall[0]
        回绕成天文数字、判 BITFLOW。修法：TIM6 中断里释放后立即 EXTI_ClearITPendingBit，
        EXTI 中断里再加一层兜底——还没见到任何下降沿就来的上升沿一律丢弃并重挂 12 ms。
      判读：W 应恒为 20 ms；W 明显大于 20 说明 TIM6 计数换算或时钟配置有问题，与传感器无关。
      复测结果（2026-12-06，用户实测）：换算改对后面板 W=20 ms、K=83 us、E=42/41 ——
        起始脉宽 20.000 ms、应答低电平 83 us、40 bit 边沿收齐（末位为 0 的形态），
        TIM6 与 EXTI9 两条硬件通路确认工作；用户随后确认屏幕温湿度正常显示。
        该结果只证明本模块的收发与解析；整机时序（电机最坏间隔、UART 无丢字节、
        GUI 耗时与栈余量）仍按 T026 审查要求另行复测，不能由本条推定。
        面板新增 P 字段即 DHT11_Stats_t.tim_per_us，正确值恒为 1，用于下次
        一眼确认换算（曾出现 P=1000000 导致 W=65 ms 的错）。

十七、验证状态与覆盖限制
--------------------------------------------------------------------------------
  - T026 返工（Codex 4.3 的 2 项 P1 + 6 项 P2，2026-12-06，DSH）：
    DHT11 驱动改为 TIM6 硬件定时释放 + EXTI9 双边沿捕获，删除整帧 PRIMASK 与
    DHT11_BusProbe（R01/R02）；app_Dht.c 与 app_Telemetry.c 的 20 ms 挂起调度/忙等
    全部删除（R03 的一部分）；屏幕删除总线自检与电平探针，只读统计（R04）；
    新增 App_MotorCtrl_GetSnapshot 一致快照，遥测与屏幕改读它（R05）；长度口径改为
    378 B 最坏（R06）；四个 APP_MIN_ADD_* 恢复默认 0（R07）；云端 _hint_version 放到 1..4。
    证据：DSH 只做静态核对（九个文件括号/大括号净差 0、#if 配平、无 NUL），**未编译、
    未烧录**；编译与烧录由用户执行，面板实测 W=20 ms、K=83 us、E=42/41、温湿度正常
    显示（用户 2026-12-06 提供）。整机时序与 UART 丢字节仍待复测，不能据此判 T026 整机通过。
  - T026/V1（C 路 PI + 键位重分配 + 全模块业务模式 + LVGL 总览面板 + 遥测 v4，
    2026-12-05，User/APP/app_MotorCtrl.c/.h、app_Lvgl.c、app_Telemetry.c/.h、app_Bsp.h）：
    DSH 完成实现与静态核对，**未构建、未烧录、未上板**（D-029）。
    改动：app_MotorCtrl 双路闭环（每路独立 PID/目标/保护/锁存，共用 STBY 与增益，
    栈 448->512 字，删焦点调参与 tune_count）；键位改为 KEY0=B+、KEY_UP=B-、
    KEY1=C+、KEY2=C-；app_Lvgl 换单块多行面板、200 ms 只读刷新；app_Telemetry 升
    schema_version=4（新增 c_tgt/c_flt/c_vld，电机五字段改短名）并新增
    App_Telemetry_GetEnv() 供屏幕读温湿度；app_Bsp.h 阶段宏 13 -> 0（正常业务）。
    静态核对：app_MotorCtrl.c 1278 行、.h 164 行、app_Lvgl.c 610 行、app_Telemetry.c
    1967 行、.h 212 行；五文件剥离注释与字符串后 `{}`/`()` 净差 0、`#if` 与 `#endif`
    配平（1/1、3/3、10/10、25/25、8/8）、UTF-8 无 BOM + CRLF、无 NUL；旧符号
    g_app_motor_ctrl_focus / tune_count / Lvgl_MotorTimerCb / LVGL_MOTOR_TIMER_MS /
    s_ui_motor / MOTOR_CTRL_FOCUS / TUNE_STEP 残留计数 0；遥测最坏 382 B（脚本复算），
    余量 2 B。
    构建结果（2026-12-05 01:47，用户首次 Rebuild）：12 Error / 20 Warning。12 个错误全在
    app_Lvgl.c（GNSS 快照按单参数调用、字段在 gps.gnss.* 之下），已修；警告中 18 个为
    LVGL 第三方源码历史警告，另 2 个已修（app_MotorCtrl.c 的 s_log_acc_us 死变量、
    main.c 注释块缺 */ 导致 NVIC_PriorityGroupConfig 被吞）。修复后尚未重新构建。
    未做：编译（Error/Warning 数）、烧录、上板验证 C 路跟速与两路独立保护、按键手感、
    屏幕刷新帧率与任务栈余量、遥测 v4 云端解析（Schema 需同步接受 2/3/4）、
    串口 1 是否只剩 Wi-Fi 日志的实测确认。
  - GNSS 位置上报 + 遥测 v3（2026-12-04，User/APP/app_Telemetry.c/.h）：DSH 完成实现与
    静态核对，**未构建、未烧录、未联调云端**（D-029）。当前源码 1908 行（.h 197 行），
    剥离注释与字符串后 `{}`/`()` 净差 0、`#if` 25 = `#endif` 25、UTF-8 无 BOM + CRLF、无 NUL。
    v3 相对 v2 的修改（按 Codex UP-R01～R06）：schema_version 升到 3；GNSS 到期标记改在
    心跳/网络分支之前用 uptime_s 维护（UP-R02）；删除 200 ms ACK 等待循环与 gnss_ack_wait
    （UP-R06）；删除 trunc=1/2 与只有信封的最小帧，超长整条放弃并 too_long++（UP-R03）；
    iage 提到与 imu_ok 平级、每拍都发，-1=从未收到帧（UP-R04）；删除恒等于 motor_b_en 的
    motor_c_en，并把 mvld/mflt 按来源改名为 b_vld/b_flt（UP-R04，C 路有效性无来源，契约里
    按未知）；长度改为按字段全称逐段核算，最坏 378 B、余量 6 B（UP-R05）。
    核对内容：报文最坏 378 B（信封 118 + 电机 93 + 闭环 35 + 温湿度 52 + iage 15 +
    姿态 64 + 收尾 1），payload 上限 384 不含 NUL；GNSS 帧典型 242 B；坐标回算
    32.647832/116.242532 与 Watch 实测一致；`$GPGGA,…*7B`/`$GPRMC,…*45` 校验与 Python 复算一致。
    未做：编译、烧录、`gnss_tx` 是否按 5 s 增长、15/45 秒碰撞、慢/丢 ACK 与网络恢复、
    超长计数是否恒 0、云端收包与入库。
  - T025（GNSS 接收与 RMC/GGA 解析）：2026-12-04 DSH 完成 Gnss.c/.h、app_Gnss.c/.h、
    APP.c/APP.h/app_Bsp.h 接线、工程登记（IncludePath 加 ..\Drivers\BSP\GNSS；
    Drivers/BSP 加 Gnss.c/.h，User/APP 加 app_Gnss.c/.h）与本文件第十五节。
    静态核对：uvprojx XML 解析通过（256 个 File 条目，新增 4 条）；示例句
    `$GPGGA,…*7B`、`$GPRMC,…*45` 的异或校验与 Python 复算一致；度分转换
    -29.999875 / 120.000150 / 0.009 节 = 0.00463 m/s 与协议文档一致。
    2026-12-04 21:56 用户自行构建一次（阶段仍为12），map 显示 app_gnss.o 与 gnss.o
    所有段被判未引用而移除，该次产物不含 GNSS 代码，不能作为验证证据；22:00 用户
    授权后阶段宏已切到 13，待用户重新 Rebuild 与烧录。
    **未构建、未烧录、未上板**（D-029）：Error/Warning 计数、Gnss_SelfTest 的 12 个
    用例实际运行、真实模块收数与定位对比、断线/无解/恢复、PF9 时序与 FIFO 溢出
    全部待用户验证。本文件不据此宣称“定位通过”。
  - T021（ESP-01S AT/MQTT 适配）：2026-12-01 DSH 完成 ESP01S.c/.h、SYSTEM 层 Usart3、
    User/APP/app_Net 与本文件第十四节、工程登记。2026-12-01 20:26 用户 Rebuild 日志显示
    1 Error / 18 Warning：唯一错误是 `app_Net.c(57)` 找不到 ESP01S.h（IncludePath 被写进
    uvprojx 中不生效的 TargetCommonOption 节点，Cads 仍缺 ..\Drivers\BSP\ESP01S），
    已修正到 Cads 节点，**修正后未重新构建**；18 条告警全部来自 LVGL 第三方文件。
    未烧录、未接模块：AT 探测、入网、订阅、RAW 收发、断线恢复全部待用户验证。
  - T019（IMU：USART6 循环 DMA + YIS 协议解析）：2026-11-30 DSH 完成 Usart6.c/.h、Imu.c/.h、
    app_Imu.c/.h 三个模块与本文件第十三节、工程登记（IncludePath 加 ..\Drivers\BSP\IMU；
    Drivers/SYSTEM 加 Usart6.c/.h，Drivers/BSP 加 Imu.c/.h，User/APP 加 app_Imu.c/.h）。
    静态核对：示例帧 95 B 的校验得 12 F3，0x10/0x20/0x40 分别得 -0.122565、0.373242、
    -155.831760，TLV 恰好消费 88 B；六文件括号与 #if 配平；uvprojx XML 解析通过（19 组）；
    新增文件 UTF-8 无 BOM + CRLF + 无 NUL；全工程无第二处 USART6/DMA2_Stream1 引用。
    **未构建、未烧录、未上板**（D-029）：Error/Warning 计数、字节数、100 Hz 长稳、
    FIFO/ORE/DMA 错误计数、轴向与上位机对比、拔线超时与重连恢复全部待用户验证。

  - T020（电机逻辑路由 A/D → B/C，控制与编码器同步改名）：2026-11-30 DSH 完成
    Motor.c/.h 改名、EncoderB.c/.h（原 EncoderA）、EncoderC.c/.h（原 EncoderD 覆盖旧
    EncoderC）、app_MotorCtrl.c/.h、app_Bsp.c/.h、APP.c/.h、main.c、Boot_Main.c 的同步，
    工程只把编码器两条登记换成 EncoderB/C，本文件第六/七节与 Boot/readme.md 已更新。
    静态核对：源码零残留 MotorA_/MotorD_/EncoderA_/EncoderD_；资源表逐项未变
    （PE5/PE6、PG6/PG7、PC10/PC11、PD7、PSC 167、ARR 99、CH_B=0、CH_C=1；
    PB6/PB7 TIM4、PB4/PB5 TIM3 + PB14 F_CS + SWJ_CFG=010）；XML 19 组无重复登记；
    改动文件 UTF-8 无 BOM + CRLF。
    同日按用户要求（"还是实现之前的按键驱动电机"）把 `APP_BSP_MOTOR_ENABLE` 由 0 改回 1：
    B 逻辑路即原 A 插口、C 逻辑路即原 D 插口，物理接法不变即可四键驱动；上电仍不自转，
    首次非零按键才 `Motor_Enable()`。
    **用户 2026-11-30 已自行 Rebuild、烧录并上板，反馈"没有问题"**。只读核对磁盘产物
    （`Demo.axf`/`Demo.map`/`Demo.build_log.htm` 时间戳 23:26:42）：**0 Error / 18 Warning**，
    18 条全部来自 `Middlewares/LVGL/LVGL` 第三方源码，自有文件无告警；Program Size
    Code=219280、RO-data=18852、RW-data=916、ZI-data=90052；map 中 `app_motortest.o` 已回归
    （App_MotorTestTask/Create/ScanOnce/StepB/StepC/CommandB/CommandC 全部在册），
    `motor.o` 提供 MotorB_/MotorC_SetDuty 与 Motor_Enable/IsReady/IsEnabled。
    **仍未验证**：AR.2 的 D24A 改线未执行，按键实测的是原 A/D 插口通道；B/C 插口对应关系、
    编码器 TIM4/TIM3 计数与 CPR、±100 饱和保持、过零反向逐项表现、松开重按、故障全停、
    宏 0 回退路径的构建、10 ms 扫描实际抖动与 CPU 占用均无测量数据；用户未回报具体按键
    动作与转向。T019 的 IMU 模块已随本次构建编入镜像，但其串口输出、帧率与轴向仍未单独验证。

  - T018（LVGL v8.3.11 移植：拍平树修正 + 显示后端 + GUI 任务）：2026-11-30 DSH 完成
    Middlewares/LVGL/lvgl.h 转发头、config/lv_conf.h 启用与取值、User/lv_tick_freertos.h
    时基包装头、app_Lvgl.c/.h、APP.c/APP.h/main.c 接线、Demo.uvprojx 减负（删除 91 条 File
    与 4 个空分组）与登记、本文件第十一/十二节。当日追加两笔：
    (1) 显示后端按用户要求迁入 porting/lv_port_disp.c（官方模板 #if 0 打开、头名改
        lv_port_disp.h、单缓冲 40 行、分辨率取 lcddev、disp_flush 写屏），app_Lvgl.c 只留
        lv_init + lv_port_disp_init + UI；工程新增 MiddleWares/LVGL/LVGL_porting 分组（2 条）
        与 porting IncludePath。
    (2) 帧率显示：LV_USE_PERF_MONITOR=1 + lv_refr_get_fps_avg 采样到 g_app_lvgl_fps
        （累计平均，非 1 s 窗口）。
    静态核对：包含可达性全解析、括号与编码、工程 XML 解析 235 File/19 组、无重复登记。
    用户 2026-11-30 01:30 Rebuild 0 Error / 18 Warning（仅 LVGL 上游）并上板显示正常；
    01:41 加帧率后再次 0 Error/18 Warning 并测试无问题。迁入 porting 后的版本 2026-11-30 02:35
    由用户 Rebuild：0 Error/18 Warning（告警集合不变），Program Size Code=210672 RO-data=18584
    RW-data=772 ZI-data=87012，随后烧录显示正常（用户转记）。相对 01:41 那版
    （210624/18584/764/87012）为 Code +48 B、RW +8 B，来源是本条 (1) 的 porting 迁移
    （新增 disp_flush_enabled 与 g_lv_port_disp_flush_count），RO/ZI 未变。
    仍未测：刷新观感/CPU 占用/栈与池余量/长稳/宏 0 回退。
    另：2026-11-30 02:5x 用户按 1/1 组合（APP_LCD_TEST_ENABLE=1 + APP_LVGL_ENABLE=1）Rebuild，
    被 APP.c 的编译期 #error 拒绝构建（该次失败日志已被随后成功构建覆盖，未留存原文）；
    改回 0/1 后 02:52:36 重新构建，Program Size 与 02:35 那次逐项相同。

  - T009/V1（FreeRTOS 基础配置 + APP 双灯任务）：2026-11-08 DSH 完成
    User/FreeRTOSConfig.h、User/APP/APP.c/.h、User/main.c 与三异常交接，静态核对通过；
    **未构建、未烧录、未上板**（D-029）。Error/Warning 计数、任务句柄/返回码、
    计数增长、灯态互斥与 500/200 ms 周期全部待用户执行，不得写成已通过。
  - T011/V1（对象化 + GPIO 下沉 SYSTEM）：2026-11-11 DSH 完成基类与静态对象改造，
    只读核对通过（BSP/APP/main 已无 GPIO 配置语句、工程 124 条 FilePath 无重复）；
    **未构建、未烧录、未上板**（D-029）。该架构已由 T012/V1 取代，回归步骤见联调附录 X.6。
  - T012/V1（恢复普通 C）：2026-11-20 DSH 删除 Led.c/.h、Key.c/.h、Motor.c/.h、
    Encoder.c/.h 与 SYSTEM 的 Gpio/BoardPins/Serial，10 个驱动模块改为公开函数 + 文件内
    static 状态，引脚参数内联进各自 .c；APP 改直接调用 Led1/Led2/MotorC（T014 起该电机
    模块已由 Motor B/C 双路取代）；Keil 工程删除
    14 条登记并去 IncludePath 的 ..\Drivers\SYSTEM\gpio。静态核对零残留（详见联调附录 Z），
    **未构建、未烧录、未上板**（D-029），构建与上板待用户执行。
  - UART5 / G60 接收链路（T008/V2）：2026-11-07用户Rebuild为0 Error/0 Warning，
    DSH自采两段约60秒原始日志，Codex复核完整NMEA为658/720条、校验0失败，
    阳台日志有有效定位。来源、计数差异和版本见联调4.2及代码审查J。
  - T008-R01/P2（NVIC 分组初始化缺失）已按联调 4.1 E 修正：main 在首次 NVIC_Init
    之前设 NVIC_PriorityGroup_4，UART5 的 IP 字节静态为 0x10；驱动注释同步分组
    前提、SysTick 状态与 RXNE/ORE 错误入口说明，待 Codex 复审。以上构建与日志
    均对应修正前版本，修正后未构建、未上板。
  - 实际电压数值、9600/8N1波形本轮无新增结果；计数、断线恢复及启动停机观察
    按用户安排暂缓。RMC/GGA自动解析和定位有效性判定列后续阶段。
  - 当前 main 为 T017/V2 的 RTOS 入口（双灯 + 屏幕自检；电机测试任务由 APP_BSP_MOTOR_ENABLE=0 关闭）；
    G60 原始 NMEA 转发的构建与日志证据属 T008/V2 历史范围，该入口已按用户要求移出 main。
  - Motor-C 开环部分（T005/V1，含 R01 修正）已由用户构建 0/0、实测正反转/加减速正常；
    首周期占空比、PWM/方向/STBY 波形与长期带载仍无测量数据。
  - T014/V1（Motor B/C 双路 + EncoderB/EncoderC + PID 公共模块）：2026-11-28 DSH 只做源码
    改造与静态核对，**用户同日 23:28 全量 Rebuild Demo 工程 0 Error/0 Warning**；新模块全部
    编入镜像，map 无 MotorC_/EncoderC_ 残留，ROM 10.28 kB；MotorC.c/.h 与 EncoderC.c/.h 已从
    有效调用与 Keil 登记移除，文件本身保留在磁盘作历史与回滚；目标接线见第六/七节，CPR
    标定、转向符号、两路 TIM 组合与 PID 自检仍待上板验证（未烧录、未上板）。
  - T015/V1（四键电机开环测试任务 + KeyUp）：2026-11-28 DSH 只做源码改造与静态核对；
    **用户 2026-11-29 自行构建、烧录并上板验证：四键控制 B/C 开环调档功能正常**。
    APP_BSP_MOTOR_ENABLE 已按 4.1 D 段由 0 改为 1；Key0/1/2 增加 KeyN_ReadRaw，新增
    KeyUp.c/.h（PA0 高有效），新增 app_MotorCtrl.c/.h（10 ms 扫描、20 ms tick 消抖、±10%
    步进、±100% 钳位、过零须先松开重按），故障码新增 6（电机测试失败 ->
    App_Tasks_FaultStop -> App_Bsp_SafeOff）。**仍未验证**：10 ms 扫描实际周期与抖动、
    20 ms 消抖实际时长、PWM 频率与占空比线性、双灯周期、栈余量、CPU 占用、±100 饱和保持、
    松开重按与过零反向的逐项表现、故障全停、C 路编码器计数；用户未回报本轮 Error/Warning，
    也未说明烧录镜像是否含 EncoderC 的 SWJ_CFG 修正。时序结论一律留空，不以「功能正常」
    推断时间参数正确。
  - T017/V2（TFTLCD MCU 屏驱动 + 上电自检任务）：2026-11-29 DSH 移植正点原子实验13 例程四文件、
    改写为标准库 FSMC 并接入 FreeRTOS 自检任务；**用户 2026-11-29 已构建（0 Error/0 Warning）并上板验证通过**。
    APP_BSP_MOTOR_ENABLE 已按本轮要求改回 0（不建电机测试任务、Motor_SafeOff 保持 STBY 低与两路 CCR=0），
    APP_LCD_TEST_ENABLE=1；FSMC 地址 0x6C00007E/0x6C000080，读写时序 ADDSET 0x0F/DATAST 60 与 9/9，
    未移植原例程提速段；lcd_ex.c 由 lcd.c 内含，工程只登记 lcd.c。
    **实测（用户上板）**：读 ID、五色清屏、竖屏 240×320 与横屏 320×240 图案、最终停在横屏均正常；
    B/C 不转、PD7 低、PE5/PE6 无 PWM、双灯 500/200 ms 保持。**仍未验证**：读回 ID 的具体数值（未回报）、
    时序余量、背光亮度、长时间刷屏稳定性、未接屏失败路径、APP_LCD_TEST_ENABLE=0 的宏 0 路径；代码审查待 Codex。
    **构建**：用户 2026-11-29 21:25 Rebuild 报 0 Error/0 Warning，但 DSH 只读核对 map 发现
    `lcd.o` Code=0、`app_lcdtest.o` 未进镜像（ROM 仍 10.28 kB）——原因是 APP.c 把定义本宏的
    `app_LcdTest.h` 放进了 `#if (APP_LCD_TEST_ENABLE != 0)` 里，宏未定义按 0 裁掉了整段调用（R01）。
    已修为无条件包含该头 + `app_LcdTest.c` 整体加编译开关；修复后用户 21:28 再次 Rebuild，`app_lcdtest.o`
    Code 1758、`lcd.o` Code 14390 且 `.constdata` 12160 B（字库，落在 ER_IROM1，占 Flash 不占 RAM）、
    `stm32f4xx_fsmc.o` 344；Flash 40104 B / 384 KiB 分区、RAM 18940 B / 128 KiB，`app_motortest.o` 缺席符合宏 0。
  - 3.3 V 直连 D24A 控制线的输入识别可靠性未验证（图纸 5 V 供电时门限 3.5 V）；
    本条沿 D.5.3 保留电气依据，D-033 的直连选择待上板实测。
  - 按键控灯的 T004 结论（构建 0/0、三次采集、8 次按下延迟 20.000~20.004 ms）属历史
    证据，当前 main 不直接调用灯（灯由 app_Led 的两个任务驱动）；多键同轮碰撞与毛刺无独立采集覆盖。
  - DHT11 的 737 帧与拔插结论属 T003 历史证据（原 main 已按 T004/V1 删除），构建的
    Error/Warning 计数未提供，不代填，也不代表当前 main 重新测过 DHT11。
  - DHT11 已有用户裸机上板采样/拔插验证，Codex 11-05 当前源码静态通过；
    逻辑分析仪波形、负温度、错误校验拒绝与 RTOS 负载仍未实测。
    PG9 的 R75 数值来自图纸，本轮未测阻值。
  - 延时测量的 6 组机测结果属 T002 历史证据（见联调附录 B），其 main 编排已删除，
    工程里不再有可复现该测量的入口；也不代表当前固件重新测过延时。
  - CircleBuffer 的 53 项自检曾于 11-02 上板通过，自检入口已从 main 删除；
    DMA 适配未实现、未验证。
  - Led1/Led2 的 Toggle 写入隔离已有 11-05 隔离固件 + 逻辑分析仪证据（见第二节），
    按键控灯的用户上板及DSH采集已有记录，具体覆盖范围见第五节及联调附录G。
  - 不得把 T001/T002 的历史结论扩展成“当前固件的延时、FIFO、DMA、DHT11 均已通过”。

================================================================================

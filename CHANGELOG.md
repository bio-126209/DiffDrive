# 变更日志

只记程序本身的改动：**日期 · 做了什么 · 动了哪些文件 · 验证到哪一步**。倒序，最新在最上面。
项目资料、评审记录、任务看板不在本仓库，这里的每一条都能在源码里对上。

验证程度用四个词标：`未编译`（只交源码）、`静态核对`（读过/hash 对比）、`编译通过`、`上板通过`。

---

## 2026-12-09

### 10:00–10:30 · 25Q128 真正启用，文档按代码状态同步

- `Drivers/BSP/SPI/w25q128.c` 的判在位逻辑修正：原写法 `((id >> 16) & 0xFFU) == W25Q_ID_CAPACITY_16MB` 取的是 JEDEC ID 的**厂商字节**（Winbond 0xEF），却拿去比 `0x18`（**容量**字节，在最低 8 位），任何真芯片都会被判「不在位」。改为 `(id & 0xFFU) == 0x18` 且排除全 1（总线悬空），并把各厂商 MID 写进注释：`0xEF` Winbond、`0x0B` XTX、`0x68` Boya、`0xC8` GigaDevice、`0x20` XMC——板载芯片可以是 NM25Q128 / BY25Q128 / GD25Q128 任一，引脚与命令集兼容，驱动不必按型号分支。
- `W25Q128_Init()` 此前**全工程零调用**（`Boot_Main.c` 只用 `GPIO_Pin_14` 把 CS 钉高），Flash 从上电起从未初始化、PB14 悬空。已在 `User/APP/APP.c` 的 `App_CreateTasks()` 里接入并打印 `flash: MID/TID/CAP/present`。
- `User/APP/APP.c`、`APP.h` 里 T023 时代留下的「C 路零输出」注释按实际改正：B/C 两路 PI 都在 10 ms 控制拍里跑（`App_MotorCtrl_PathCycle` 对 B、C 各调一次），`w` 角速度有效，差速左右映射由 `LINK_LEFT_IS_B` 决定。
- 文档：`Agent/CURRENT.md`、`Agent/HANDOFF.md`、`联调.md` 按代码实际状态重写。联调第 3 节改为 12-09 状态并列出 12-08 晚 5 个真 bug；第 4 节登记 T032（USART2 运动控制链路）；4.2 补 T031 上板与 T032 三轮返工、联调排障、探针清理、25Q128 接入；第 5 节索引补 T028~T032 并更新 T027 为「九项全通过」；T027 的 4.1 原文归档到附录 BZ。
- 验证：`静态核对`（读代码确认两路 PI 调用点、`W25Q128_Init` 无其它调用者、`Demo.uvprojx` 内无 eth/rs485 源文件故 PA2/PA3 可作 USART2）；**未编译、未上板**。

## 2026-12-08

### 22:00–次日 00:40 · 链路端到端打通与整机节拍修复

这一轮从「上电就复位」一路查到「上位机看到 20 Hz 反馈、轮子跟着转」，共修 5 个真 bug、2 处资源不足、3 处调度缺陷，最后把调试探针全部清掉。

**复位循环：三个叠加原因**

- 堆不足：12 个任务的栈字合计 5312 字（21248 B）+ TCB 约 1 KB，已超 `configTOTAL_HEAP_SIZE = 20 KiB`，`xTaskCreate` 从某个任务起就失败。`User/FreeRTOSConfig.h` 改 **26 KiB**（RAM 128 KB，RW 约 117 KB，余 ~9 KB）；`APP.c` 在建完任务后打印 `app: 剩余堆 %u B`，实测 3008 B。
- 日志任务压死低优先级任务：`APP_LOG_TASK_PRIORITY` 3→**2**。网络模块每轮写一行 AT 诊断（115200 下约 60 B≈5 ms），日志队列长期非空，优先级 1~2 的红绿灯、遥测、GNSS 全部拿不到 CPU。
- GUI 长圈：面板原为单个 `lv_label` 装 10 行文本、每 200 ms 整段重写。工程是 `-O0` 且 `LV_DRAW_COMPLEX 1`，实测单次 `lv_timer_handler` 耗时 **450~590 ms**（其中 flush 约 140 ms、其余是软件渲染），GUI 任务因此常驻就绪，把 2 级及以下任务永久压住。改法：面板拆成 5 个独立 label、刷新周期 200 ms→**1 s**、文本未变则不 `lv_label_set_text`，每拍重绘面积降一个数量级。改了 `app_Lvgl.c/.h`。

**看门狗：从「200 ms 全员到齐」改为按任务截止时间**

- 原判据要求 7 个任务在 200 ms 内全部报到，但红灯周期本就是 500 ms、GUI 与电机周期差两个数量级，这个判据在大负载下测的是调度运气。`app_Wdg.c` 改 `s_last[]` 时间戳 + `Wdg_Deadline()`：电机 100 ms、GUI 200 ms、IMU 200 ms、网络 600 ms、GNSS 600 ms、其它 1000 ms，逐任务比对自己的截止线才停止喂狗。
- `app_Wdg.h` 期望位去掉 `LED_RED`/`LED_GREEN`（纯装饰，周期大于窗口）。
- 语义变化需记住：GNSS 与网络真卡住不再复位整机（非安全路径）；电机 100 ms、GUI 200 ms 超期仍在 2 s 内复位。

**USART2 发送侧两个真 bug**

- `Usart2_TxKick()` 的优先级扫描写成了 `for (want_hi = 1U; (want_hi > 0U) && (pick == 0xFFU); want_hi--)`——`want_hi--` 变 0 后循环条件已为假，**第二遍「找低优先级」永不执行**。结果是 ACK 能出队、20 Hz FEEDBACK 永远选不中，4 个发送槽被 `QUEUED` 占满，此后所有投递都走「槽满」分支。现场表现极具误导性：`g_usart2_stats.tx_frames` 恒 0、丢帧计数每秒 +50，看上去像串口没通。改为 `for (pass = 0U; pass < 2U && pick == 0xFFU; pass++)` 两遍显式扫描。
- DMA1_Stream6 的 HIFCR 位定义错了 4 位：原写 `1UL<<12/14/15/16/17`，实际应是 **`1UL<<16/18/19/20/21`**（LIFCR 管 stream0~3、HIFCR 管 stream4~7，s4 从 bit0 起、每流 6 位，故 s6 从 bit16 起）。后果是 TC 置位后清不掉，`DMA1_Stream6_IRQHandler` 反复进入形成中断风暴，喂狗任务饿死 → 2 s 周期复位。对照 `Usart6.c` 用 DMA2_Stream1 走 LIFCR `1<<6/8/9/10/11` 写法正确，从那里反推出来的正确值。
- 顺带把 DMA 停流等待从无界自旋改成有界（`USART2_DMA_WAIT_LOOPS = 100000`），超时记 `g_usart2_stats.tx_dma_stuck` 并退回槽位。`Usart2.h` 增加该计数字段。

**协议层一个死锁**

- `Link_CmdClearFault` 原只允许清除 `SOFT_ESTOP` 一位，而「命令失联」(`bit0`) 与「软件急停」(`bit7`) 经常同时置位（`0x81`）。这种组合故障清不掉，ARM 又被 `FAULT` 状态挡住，只能断电。改为允许 `SOFT_ESTOP | CMD_TIMEOUT` 一起清——命令失联是监督类瞬时结果，下一次合法 ARM 本就会清它；反馈无效、堵转、驱动、超限、未就绪、积压这些仍阻止清除。

**GNSS 栈余量（非根因，留余量）**

- `APP_GNSS_TASK_STACK_WORDS` 384→640 字。实测高水位 2.0/2.5 KB，栈不是「任务 1 s 后不再报到」的原因（真因是上面的 GUI 长圈），放大留余量。

**调试手段与清理**

- 加入链路自检日志（见下一条）后，其余探针全部是临时手段：USART1 直发的 `A:`/`l:`/`u2:`/`m:`/`t:`/`w:`/`g:` 阶梯打印、LVGL 三段计时与 flush 计时、DMA 寄存器快照（`HISR`/`NDTR`/`CR`）、GNSS 圈数计数。定位结束后**全部删除**，`Usart2.c/.h`、`app_Link.c`、`app_Wdg.c`、`app_Gnss.c/.h`、`app_Lvgl.c/.h`、`lv_port_disp.c`、`APP.c`、`main.c` 恢复到只留功能代码；`HardFault_Handler` 里那句 `Usart1_SendString("!! HF\r\n")` 保留（真实故障诊断价值）。
- 清理期间 `edit` 工具把 5 个 CRLF 文件写成了 LF（`FreeRTOSConfig.h`、`stm32f4xx_it.c`、`APP.c`、`main.c`、`app_Lvgl.c`），造成 783/634 行假 diff，已按各文件在 HEAD 中的行尾归属逐个改回。

**上位机（`上位机/`）**

- 串口列表改按 COM 编号数字排序（原来 COM11 排在 COM3 前）、「刷新」按钮重新枚举端口、修掉「打开失败后要点两次」的按钮状态问题。
- `dist/BM_Serial_Assistant.exe` 按最新源码重打包（36426776 B）。

**验证**

- 固件：`未编译`（D-029，只交付源码）。上位机：协议自测 12/12、客户端自测 13/13 通过。
- 上板结果（用户实测）：不再复位、屏幕不闪；`t: n=… tx=…/dq=0` 发送计数正常；上位机打开串口即收到 20 Hz FEEDBACK、`反馈年龄` 稳定在几十毫秒；按「持续发送 SET_VEL → ARM」顺序操作后**轮子按指令转动**；QUERY / ARM / BAD_SESSION / SOFT_ESTOP 链路行为符合协议。
- 待上板复测：`Link_CmdClearFault` 的组合故障清除（本轮修复，需重新编译烧录后生效）。

### 21:15–21:20 · USART2 链路自检日志

- `app_Link.c` 启动时向 USART1 打一行：`link: USART2 115200 8N1 ready=1, crc=ok, task=ok, cal=ok, state=0, fault=0x00000000`。四个字段分别是「USART2 外设已配置 / CRC 自测通过 / 链路任务已创建 / 标定已确认」，任何一个不是 ok 都能一眼看出链路卡在哪一步。
- 另加两条一次性日志：收到第一帧合法帧打 `link: 首帧 TYPE=0x.. SEQ=.. LEN=..`；第一条 CRC 不符打 `link: 首帧 CRC 不符 LEN=.. calc=0x.. wire=0x..`。用来区分「MCU 一个字节都没收到」「字节到了但被解析层丢掉」「波特率或线序不对」这三种完全不同的故障。
- 只加日志，协议格式、状态机、控制逻辑均未改；USART2 仍只跑二进制、不混 ASCII 日志。`未编译`（D-029）。

### 19:00–19:16 · 自有代码注释按 Doxygen 规范统一

- 范围：`User/`、`Boot/User/`、`Drivers/BSP/`、`Drivers/SYSTEM/` 共 114 文件 / 690 函数；库函数与移植文件（CMSIS、Middlewares、StartUp、ILI93xx、`stm32f4xx_conf.h`）不动。
- 修 21 个文件 126 个函数的注释缺陷：`@param` 与签名不符（`lcd_ex.c` 的 `reginit` 伪参数、`stm32f4xx_it.c` 的 `@param None`、`app_MotorCtrl.c` 的 `PublishSnapshot` 多出 `dt_us`）、非 void 漏 `@return`（`Gnss`、`HttpClient`、`ESP01S`、`lcd`、`MotorC`、`EncoderA/D` 等）、注释与函数之间空行导致不挂接。
- 补 18 个无注释原型（`Gnss.h`、`Usart1.h`、`app_Gnss.h`、`app_Dht.h`、`boot_usart.h`）与 199 个文件级变量注释（`app_Net.c`、`app_MotorCtrl.c`、`Gnss.c`、`ESP01S.c`、`HttpClient.c` 等），变量统一用 `/**< ... */` 并标注单位/限幅/线程上下文。
- 规范统一：删除无意义占位 `@retval 无`/`@param 无` 426 处；`@param name` 全部改成 `@param[in]`/`[out]`/`[in,out]` 共 325 处（in 659 / out 117 / in,out 32 总量）。
- 动了 77 个文件，纯注释改动：`git diff --shortstat` = 2876 插入 / 2779 删除。验证：去注释后「非空白字符序列」逐文件比对 114/114 一致（0 失败），严格审计 0 问题，行尾风格与 BOM 状态与改前快照完全相同。`未编译`（D-029）。

### 08:16–08:21 · 仓库初始化

- `Demo/` 建本地 git 仓库并推到 `git@github.com:bio-126209/DiffDrive`（SSH，`main`）。
- 只推程序源码：658 文件 / 22.75 MB —— `Boot/`、`Drivers/`、`Middlewares/`（LVGL 8.3 + FreeRTOS，不含 demos 与未参与编译的整包）、`StartUp/`、`User/`、`Projects/*.uvprojx|uvoptx`。
- 新增 `.gitignore`：Keil 产物（`Objects/`、`Listings/`、`*.uvguix.*`、`*.axf`、`*.hex`、`*.map` 等）、资料与文档目录、未编译第三方整包一并排除。
- 验证：`git ls-tree -r origin/main` 658 文件，本地与远程同一 commit。

### 07:05–07:45 · 上位机联调工具（PC 侧，不进固件）

- 新增 `上位机/`：`bm_protocol.py`（BM 协议：组帧、CRC16-CCITT-FALSE、增量解析、ACK/FEEDBACK 逐字段解码）、`main.py`（PyQt5 界面）、`serial_worker.py`、`link_client.py`（令牌/SEQ 管理、反馈超时自停）、`test_client.py`、`smoke_test.py`。
- 打成可双击的 `dist/BM_Serial_Assistant.exe`（PyInstaller 6.6，英文文件名——中文名 onefile 启动即 `0xC0000409`），桌面快捷方式 `BM串口助手.lnk` 挂中文名与图标。
- 验证：协议自测 12/12（含 `"123456789"`→`0x29B1`、BM.9 例帧逐字节一致、半帧拼接、前置 200 B 随机数重同步），链路自测 13/13，exe 连跑 5/5 起窗正常。

### 06:47–07:05 · USART2 运动控制协议层 V1

- 新增 `Drivers/SYSTEM/usart/Usart2.c/.h`：PA2=TX / PA3=RX，115200 8N1 无流控；RX 走 RXNE 中断，**每个字节在中断里取 `DWT->CYCCNT` 连同字节一起进 FIFO**（超时从字节实际到达时刻算）；TX 走 DMA1 Stream6/Channel 4 + 发送槽队列，中断只搬字节，不解析、不组包、不打日志。
- 新增 `User/APP/app_Link.c/.h`：帧边界由 LEN 计算（`0D 0A` 只在算出的偏移上校验）、CRC16/CCITT-FALSE、逐字段编解码（不强转结构体，避 u64 非对齐 HardFault）、ACK 构造、FEEDBACK 58 B 组帧、10 ms 任务（优先级 5）、旧 SESSION 的 `SET_VEL` 回 `BAD_SESSION`、STOP/SOFT_ESTOP 不受令牌约束、零速判据用「编码器计数连续无变化」。
- 新增 `User/APP/app_LinkCfg.h`：超时 500 ms、速度/加速度上限、FIFO 与帧缓冲大小、轮径/轮距/CPR 标定常量集中在此（`LINK_CAL_VALID` 为占位标定开关）。
- 集成改动：`User/stm32f4xx_it.c` 加 `USART2_IRQHandler`/`DMA1_Stream6_IRQHandler`；`User/APP/app_MotorCtrl.c` 加 10 ms 控制拍钩子与目标速度入口（PI 参数与逻辑未动）；`User/APP/APP.c` 调 `Link_Init()`；`User/FreeRTOSConfig.h` 的 `configMAX_PRIORITIES` 5→6（优先级 5 才是合法值）；`Projects/Demo.uvprojx` 加入上述 3 个新文件。
- 过程中修掉两处自己写的 bug：DMA 完成标志用了错误的清标志寄存器、车体 w 反算左右轮速的轮距公式写反。
- 验证：`未编译`、`未上板`（D-029，只交付源码）。8 条验收（CRC 自测、BM.9 例帧、半帧拼接、噪声重同步、超时时刻、旧令牌、故障恢复、双向断线）待上板实测。

### 2026-12-08 · T031 APP 看门狗

- 新增 `User/APP/app_Wdg.c/.h`：IWDG（LSI≈32 kHz、预分频 64、重装 1000 → 标称 2 s），200 ms 定拍喂狗；7 个快节拍任务（红 500 ms、绿 200 ms、电机 10 ms、GUI 5 ms、IMU 20 ms、网络 20 ms、GNSS 10 ms）最近一轮全部报到且 `g_app_fault==0` 才重装。
- 行为变化：`App_Tasks_FaultStop()` 从「关中断永久停机」变为「2 s 内复位」，故障现场（RAM）随之丢失；网络模块缺席会进入复位循环。
- 验证：`编译通过`（APP 0 Error/18 Warning，全 LVGL；`Code=256500`、`RW=1572`、app.bin 276380 B = 384 KiB 的 70.3%）。未上板。

### 2026-12-08 · T030 Doxygen 注释规范化

- 107 个 `.c/.h` 的函数注释统一为 Doxygen 风格（`@brief`/`@param[in,out]`/`@retval`/`@note`），补 93 个文件的 `@author`/`@date` 与 5 个文件头；新增 `Doxyfile`。覆盖 `funcs=620 documented=610`。
- 修回批处理误删造成的 5 处缺符号（`app_Log.c`、`app_Lvgl.c`、`Usart1.c`、`test_http.c`、`HttpClient.c`）。
- 验证：`编译通过`（APP/Boot 0 Error 0 Warning，`test_esp01s` 10/10、`test_http` 16/16）。`doxygen` 未安装，HTML 未生成。

### 2026-12-08 · T029 ESP-01S HTTP 改造

- ESP-01S 固件 1471 无 `AT+HTTPCLIENT`，HTTP 改由 STM32 侧自拼：`ESP01S.c` 加 CIPSTART/CIPSEND/CIPCLOSE/CIPMODE 与 `+IPD` 二进制流式解析（`Esp01s_SetRxSink`），新增 `Drivers/BSP/HTTP/HttpClient.{h,c}`（定长 / chunked / 206 / 3xx / 断开收尾）。
- 验证：`编译通过` + 主机自测（ESP 10 项、HTTP 16 项全过；APP `Code=256056`、app.bin 275940 B）。**上板未测**。

### 2026-12-08 · T027 IAP 上板九项实测

- 上板九项全通过：无请求启动、有效安装、超长/错哈希/非法向量表三条拒绝且不擦运行区、64 B 残缺记录走兼容路径、progress=0 重装三扇区、progress=131072 只补 S6/S7、候选与运行区双损坏进维护并 SafeOff 常驻。
- 实测暴露并修复两处缺陷：擦除扇区号未移位导致等价整片擦除；运行区长度误取候选记录导致拒绝后旧 APP 被判死。
- 重建 Boot：0 Error/0 Warning、`Code=10988`、boot.bin 12792 B。分区：S4 元数据、S5–S7 运行（0x08020000，384 KB）、S8–S11 候选（0x08080000，512 KB）；直接覆盖安装、无换位、无自动回滚。
- 验证：`上板通过`（真实擦写过程中拉电仍未做，用预置 INSTALLING 记录模拟）。

## 2026-12-07 · T028 编码器改脚 + 板载 Flash 驱动

- C 路编码器 TIM3 由 PB4/PB5 迁到 PA6/PA7，PB3/PB4/PB5 交还 SPI1；新增 `Drivers/BSP/SPI/w25q128.c/.h` 驱动板载 25Q128（21 MHz），PB14 改作 F_CS。
- 验证：`编译通过`（APP 0 error/18 warning、ROM 275232 B；Boot 0/0、ROM 12412 B）。`W25Q128_Init()` 尚未接入 APP、`ENCODERC_SIGN` 待重标定，未上板。

## 2026-12-05 · BM 上位机串口底盘控制 V1 设计草案

- 定稿协议草案：外层 T/L/V 帧格式（`AA 55 | VER | TYPE | LEN | SEQ:u32 | SESSION:u64 | VALUE | CRC16 | 0D 0A`）、指令表、控制权与防旧指令恢复、车体速度与双轮 PI、58 B 反馈、调度与失联规则、例帧与验收清单。后续实现（见 2026-12-08 USART2 一节）以此为准。

## 2026-12-05 · T024 时序实验收口 / T025 GNSS 上云 / 云端正向审查

- T024/V1 隔离固件做到阶段 12（只留 PF9 灯 + WiFi 任务），结论收口到 USART6 的 IDLEIE；T023 后续扩展暂停。
- T025 按 G60 协议实现 UART5 接收与 RMC/GGA 解析；GNSS 上云 v2 静态实施后返工。
- 云端快照 v3、v3b 定向复审：指纹 20/20，R02/R04/R05 关闭，R01/R03/R06 未关闭。

## 2026-12-06 · T026 往返工

- T026 全量业务复审后返工，旧 2 项 P1 由代码原因关闭；R03/R05/R08 共 3 项 P2 继续返工。

## 2026-12-04 · T024 隔离固件 / T025 下发

- T024/V1 隔离固件进入阶段 12；T025 GNSS 上云任务下发并开始实施。

---

## 怎么加一条

改动落地（能编译或有实测结论）后，在顶部新开一节：

```markdown
## YYYY-MM-DD · 一句话标题

- 做了什么：新增/修改了哪些文件，关键行为。
- 集成改动：动了哪个已有文件、为什么。
- 验证：`未编译` / `静态核对` / `编译通过` / `上板通过` + 具体数字（Code/RW/bin 大小、自测项数）。
```

未编译、未上板的改动也要写，但必须标出验证程度——别把「写完了」写成「验证过了」。

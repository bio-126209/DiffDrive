# 变更日志

只记程序本身的改动：**日期 · 做了什么 · 动了哪些文件 · 验证到哪一步**。倒序，最新在最上面。
项目资料、评审记录、任务看板不在本仓库，这里的每一条都能在源码里对上。

验证程度用四个词标：`未编译`（只交源码）、`静态核对`（读过/hash 对比）、`编译通过`、`上板通过`。

---

## 2026-12-08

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

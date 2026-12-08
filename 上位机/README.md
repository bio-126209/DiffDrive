# BM V1 串口助手（上位机）

给 STM32F407 差速底盘做的 PC 端调试上位机：**参数可选、指令可选、自动组帧、收发都看得见**。
不写位姿积分、不跑 ROS，只做「BM V1 协议」这一条链路的对拍与联调。

- 串口参数：端口 / 波特率 / 数据位 / 停止位 / 校验 / 流控，全部可在界面选（固件固定 115200 8N1 无流控）。
- 指令可选：ARM、DISARM_STOP、SOFT_ESTOP、CLEAR_FAULT、QUERY、SET_VEL，另加自定义 TYPE/VALUE。
- 自动组帧：选完参数点发送，程序按 BM.3 组帧、按 BM.2 算 CRC、按 BM.5 管 SEQ，不用手算校验。
- 发送面板：每条发出的帧显示时间、指令名、SEQ、SESSION、长度、原始十六进制。
- 接收面板：解析出 ACK / FEEDBACK，逐字段解码后填右侧表格，同时保留原始字节。
- 事件面板：只写人话（取得令牌、ARM 成功、令牌不符、反馈超时……）。

![界面](界面截图.png)

## 运行

环境已经具备（Python 3.10.11 + PyQt5 5.15.9 + pyserial 3.5），不需要额外安装：

```bat
cd D:\VScode\STM32F407\Demo\上位机
python main.py
```

启动时会先跑一遍协议自测（CRC 与 BM.9 例帧逐字节），过不了直接弹框不启动——
这样「发出去对不上」时，第一嫌疑永远是固件而不是 PC 端的 CRC 算错。

## 典型联调流程

1. **选串口**：插好 USB 转 TTL（PA2/PA3 ↔ RX/TX 交叉，共地），点「刷新」，选口，点「打开串口」。
   打开后程序会自动发一次 QUERY。
2. **取令牌**：QUERY 的反馈 ACK 里带 SESSION，程序自动填进「令牌」框并记住。
3. **ARM**：点 ARM（SEQ 固定 1）。成功即 `state=REMOTE owner=REMOTE`，事件面板会写「已取得控制权」。
4. **发速度**：拖 v / w 滑块或点预设（前进 200 / 后退 / 左转 / 右转 / 停），
   点「发送一次」发一帧；点「持续发送」按 20 Hz 连发（频率可改）。
5. **看反馈**：右侧表格每 20 ms 刷新一次，带「反馈年龄」；超过 500 ms 会变红并自动停发。
6. **停车**：DISARM_STOP 或 SOFT_ESTOP 随时可发，不受令牌约束（失联也能叫停）。

## 和固件的对应关系

| 项 | 固件 | 本工具 |
|---|---|---|
| 链路 | USART2，115200 8N1，无流控，DMA 发送 | 波特率等参数可选，但固件只认同 8N1 |
| 组帧 | `AA 55 | VER=1 | TYPE | LEN | SEQ | SESSION | VALUE | CRC16 | 0D 0A` | 同一套偏移，逐字段写，不套结构体 |
| 校验 | CRC16/CCITT-FALSE，poly 0x1021/init 0xFFFF，从 VER 起算 | `bm_protocol.crc16`，`"123456789"`→`0x29B1` |
| 令牌 | ARM 成功后发新 SESSION；旧令牌的 SET_VEL 回 `BAD_SESSION` | 收到 ACK 自动接管令牌，`result==2` 时提示先 QUERY |
| 序号 | 每帧 +1；ARM/CLEAR_FAULT 用 1；QUERY 用 0 | 自动递增，回绕保护（≥0xFFFFFF00 拒绝发） |
| 超时 | 500 ms 无有效指令 → 关断驱动 | 500 ms 没收到反馈 → 自动停持续发送并告警 |

## 用这个工具跑固件验收的 8 条

| # | 固件验收项 | 怎么点 |
|---|---|---|
| 1 | CRC 自测 | 启动时自己跑，事件面板/控制台会打 `PASS`；也可 `python bm_protocol.py` |
| 2 | 帧样例 | 左栏「下一帧预览」永远显示将要发出的字节，与 BM.9 例帧逐字节可比 |
| 3 | 半帧 | 用「原始字节」把一帧拆成 3 段分 3 次发（中间别超过 100 ms），看是否仍拼回一帧 |
| 4 | 噪声重同步 | 先用「原始字节」灌一串随机数，再正常发一帧，看接收面板是否只报坏帧、不断链 |
| 5 | 超时时刻 | ARM 后开始持续发送，然后拔 RX（或关串口模拟断线），掐表看驱动关断与「反馈已超时」提示 |
| 6 | 旧令牌 | 记录当前 SESSION，给 MCU 复位，再把旧令牌填回「令牌」框发 SET_VEL → 应回 `BAD_SESSION` |
| 7 | 故障恢复 | SOFT_ESTOP → QUERY 取新令牌 → CLEAR_FAULT → ARM，四步都在面板上一键 |
| 8 | 双向断线 | 只断 TX（拔 PA2），此时反馈仍在刷新但指令发不进去，MCU 应在 500 ms 内关断并在反馈里报 LINK_LOST |

## 自定义帧

「自定义帧」区可以手工指定 TYPE（十六进制）、SEQ、VALUE（十六进制字节串）：
用来做边界测试（LEN=0 / LEN=64、错 CRC、错 VER、乱序 SEQUENCE），不用改代码。
「原始字节」区更直接：填什么都原样丢进串口，组帧逻辑完全不参与。

## 自测

```bat
python bm_protocol.py            :: 12 项：CRC 三个向量、BM.9 例帧、半帧拼接、噪声重同步、粘包、坏 CRC 恢复、58 B 逐字段
python test_client.py            :: 13 项：令牌接管、SEQ 递增、反馈超时自停、BAD_SESSION 告警、无串口拒发
set QT_QPA_PLATFORM=offscreen
python smoke_test.py             :: 界面构建 + 假帧灌入 + 表格刷新 + 预览帧等于 BM.9
python shot.py 截图.png           :: 离屏渲染一张界面图（调布局用）
```

## 文件

| 文件 | 作用 |
|---|---|
| `bm_protocol.py` | 协议本体：组帧、解析、CRC、逐字段解码、自测（不依赖 Qt，可单独跑） |
| `serial_worker.py` | 串口线程：枚举端口、打开/关闭、收发；强制 DTR/RTS 拉低避免复位 MCU |
| `link_client.py` | 链路层：令牌/SEQ 管理、反馈超时、持续发送、事件与计数 |
| `main.py` | PyQt5 界面：三栏布局，参数栏 + 指令面板 + 收发记录 + 反馈表格 |
| `test_client.py` `smoke_test.py` `shot.py` | 测试与出图脚本 |

## 已知限制

- **V1 没有位姿**：BM.7 反馈里只有速度、计数、目标值，x/y/θ 由上位机自己积分，本工具不做。
- **反馈表格里的 mm/s 依赖固件常量**：轮径 34 mm、轮距 160 mm、CPR 1364 目前是 `app_LinkCfg.h` 里的占位值，
  台架标定后 PC 端显示才对得上真实速度；本工具只做协议换算（`mm_s → count/拍`）的展示。
- **坏帧只显示不重传**：串口助手不做重发，`STALE_SEQ` / `BAD_SESSION` 靠人看事件面板。
- 部分系统上 Qt 会提示找不到字体目录（`QFontDatabase: Cannot find font directory ...`），
  只在离屏模式下出现，正常开窗口无影响。
## 打包成 exe（双击启动）

**现成产物**：`dist\BM_Serial_Assistant.exe`（单文件，34.7 MB，图标已内嵌）。
双击同目录的 **`BM串口助手.lnk`** 即可 —— 中文名和图标都挂在快捷方式上。
要放桌面：`pwsh -File 建快捷方式.ps1 -Desktop`。

**重新打包**：

```bat
python 打包.py            :: 单文件发布版 -> dist\BM_Serial_Assistant.exe
python 打包.py --console  :: 带控制台排错版 -> dist_console\
python 打包.py --onedir   :: 目录版，启动更快
```

打包链路上有四个坑，`打包.py` 里都做了处理，改脚本前先看它的文件头注释：

1. **`pkg_resources` 没了**：setuptools 84 移除了它，而 PyInstaller 依赖的 altgraph 还在用。
   `_buildtools\pkg_resources.py` 是最小兼容层，只进构建进程的 `sys.path`，不打进 exe。
2. **入口必须是 `_entry.py`**：直接拿 `main.py` 当入口，打出来的 exe 启动即死在
   `ucrtbase.dll`（`0xc0000409`）；换薄包装后稳定。
3. **exe 名必须是 ASCII**：叫 `串口助手.exe` 会在启动几秒内随机崩，同一二进制改成
   `BM_Serial_Assistant.exe` 连跑 5 次全活。中文名交给 `.lnk`。
4. **Defender 会拦写图标资源**：`BeginUpdateResourceW` 报 225（ERROR_VIRUS_INFECTED），
   还会把产物按 `ThreatID 2147782947` 删掉。脚本撞上会自动去掉图标重打一次，
   此时图标只由快捷方式挂载。

## 文件（补充）

| 文件 | 作用 |
|---|---|
| `_entry.py` | exe 真实入口（薄包装，见上面第 2 条） |
| `打包.py` | 打包脚本，处理四个坑 |
| `建快捷方式.ps1` | 生成中文名 + 图标的快捷方式，加 `-Desktop` 再放一份到桌面 |
| `app.ico` `_buildtools\make_icon.py` | 图标与其生成脚本（Pillow 画 256/128/64/48/32/16 六档） |

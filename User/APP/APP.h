/**
  ******************************************************************************
  * @file    APP.h
  * @brief   应用层总入口：编排各 app_xxx 模块（板级初始化 / 任务集 / 调度器收尾）
  * @author  DSH
  * @date    2026-12-08
  *
  * 层次（User/APP/ 下）：
  *   APP.c/.h        本文件——只做编排，不含任何外设细节，也不含任务本体
  *     ├─ app_Bsp.c/.h    板级初始化聚合：B/C 电机停机 + 两灯熄灭 + 全板关断
  *     ├─ app_Tasks.c/.h  任务基础设施：故障记录/停机 + FreeRTOS 内核钩子
 *     ├─ app_Log.c/.h    统一日志：静态环形队列 + 低优先级任务整行串行输出（仅 APP_LOG_ENABLE != 0）
  *     ├─ app_Led.c/.h    双灯任务：红 500 ms / 绿 200 ms，互斥切换
  *     ├─ app_MotorCtrl.c/.h  四键 B 路 PI 闭环 + C 路零输出任务（仅 APP_BSP_MOTOR_ENABLE != 0 时创建）
  *     ├─ app_LcdTest.c/.h    TFTLCD 自检：读 ID/五色清屏/图案/横竖屏（仅 APP_LCD_TEST_ENABLE != 0）
  *     ├─ app_Lvgl.c/.h    LVGL v8.3 移植层：显示端口 + GUI 任务 + 最小 UI（仅 APP_LVGL_ENABLE != 0）
  *     ├─ app_Imu.c/.h     IMU：USART6 循环 DMA 接收 + YIS 协议解析 + 快照（仅 APP_IMU_ENABLE != 0）
  *     ├─ app_Net.c/.h     ESP-01S：USART3 循环 DMA + AT/MQTT 状态机 + 发布槽（仅 APP_NET_ENABLE != 0）
  *     └─ app_Telemetry.c/.h  v2 遥测：传感器快照 + 组包 + 业务 ACK 确认（仅 APP_TELEMETRY_ENABLE != 0）
  *
  * 屏幕归属：app_LcdTest 与 app_Lvgl 都要独占屏幕，二者互斥，同一时刻只能开一个。
  *
  * 依赖方向：APP -> app_xxx -> 驱动（Led/Motor/LCD…）-> 标准外设库。
  *   驱动不包含应用头文件；app_xxx 之间不互相调用（共享能力放 app_Bsp / app_Tasks）。
  *
  * 公开接口只有三个，调用顺序固定：
  *   App_Init();                        // 1) 板级初始化（App_Bsp_Init）
  *   if (App_CreateTasks() != pdPASS)   // 2) 创建全部应用任务
  *       停住;                         //    失败时故障已记录、两灯已灭
  *   vTaskStartScheduler();             // 3) 启动调度器（main 负责，不在此处）
  *   App_SchedulerExited();             // 4) 调度器意外返回时记录并停机（不返回）
  ******************************************************************************
  */

#ifndef __APP_H
#define __APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "FreeRTOS.h"
#include "task.h"

/**
  * @brief  LVGL 界面开关（本轮默认 1）。
  *   1 = 初始化屏幕 + LVGL + 最小 UI，并创建 GUI 任务（app_Lvgl）；
  *   0 = 完全不碰 LVGL：不 lv_init、不注册显示、不建 GUI 任务，编译期也不引入 lvgl.h。
  * @note   定义位置很重要：必须在本文件（APP.h），不能放 app_Lvgl.h。
  *         若定义在被 "#if (APP_LVGL_ENABLE != 0)" 包住的头里，包含它的 .c 在预处理
  *         阶段宏还未定义（按 0 处理），调用点会被整段裁掉——T017/V2 的 R01 即此原因。
  *         与 app_LcdTest 互斥：两者争同一块屏幕，同时为 1 会重复初始化 FSMC 与背光。
  *         该组合已由 APP.c 顶部的编译期检查直接 #error 拒绝（T018-R01），不依赖运行期锁。
  */
#ifndef APP_LVGL_ENABLE
#define APP_LVGL_ENABLE             1
#endif

/* 统一日志开关（APP_LOG_ENABLE）
 *   1 = 各模块日志先格式化进静态环形队列，由优先级 1 的日志任务逐行串行输出；
 *       一条消息就是一行，IMU/MOTOR/NET/TLM 同时打日志也不会再互相切碎；
 *   0 = 就地同步直发 Usart1（改造前行为），接口签名不变，只是没有串行化。
 * @note   队列满时丢弃新消息并累加 g_app_log_dropped，日志任务随后补一行丢弃提示，
 *         不会为了打日志把业务任务拖住；静态 RAM 12 × 256 B，任务栈 1 KB。
 */
#ifndef APP_LOG_ENABLE
#define APP_LOG_ENABLE              1
#endif

/**
  * @brief  IMU 开关（T019/V1，默认 1）。
  *   1 = 初始化 USART6（PC7 + DMA2_Stream1 循环接收）并创建优先级 3 的解析任务；
  *   0 = APP.c 完全不碰 USART6/DMA2/NVIC 与 IMU 任务，也不包含 app_Imu.h。
  * @note   与屏幕无关，可与 LVGL 同时启用；USART1 调试口与 UART5(G60) 不受影响。
  *         未接模块时任务只做 20 ms 超时轮询，online=0，不影响 GUI 与双灯。
  */
#ifndef APP_IMU_ENABLE
#define APP_IMU_ENABLE              1
#endif

/**
  * @brief  ESP-01S 联网开关（T021/V1，默认 1）。
  *   1 = 初始化 USART3（PB10/PB11 + DMA1_Stream1 循环接收）并创建优先级 1 的网络任务；
  *   0 = 完全不碰 USART3/DMA1/NVIC 与网络任务，也不包含 app_Net.h。
  * @note   配置（SSID/Broker/主题）在 app_Net_Cfg.h；留空时任务停在等待配置态，
  *         不初始化串口以外的东西、也不阻塞 GUI 与按键（AT.5 要求）。
  */
#ifndef APP_NET_ENABLE
#define APP_NET_ENABLE              1
#endif

/**
  * @brief  遥测上报开关（T022/V1，默认 1）。
  *   1 = 创建优先级 1 的遥测任务，每秒读一次电机/IMU 快照、每 5 s 读一次 DHT11，
  *       组 v2 报文交 app_Net 发布，并处理 devices/{id}/ack 上的业务确认；
  *   0 = 不建任务、不碰 DHT11 与日志，也不包含 app_Telemetry.h。
  * @note   依赖 APP_NET_ENABLE：网络关闭时仍可建任务，但 App_Net_Publish 一律返回
  *         未就绪，任务只做本地统计不发送（不报错、不影响 GUI 与按键）。
  */
#ifndef APP_TELEMETRY_ENABLE
#define APP_TELEMETRY_ENABLE        1
#endif

/**
  * @brief  GNSS 接收开关（T025/V1，默认 1）。
  *   1 = 初始化 UART5（PD2 收、9600/8N1，沿用 T008 的 RXNE 中断 + 1024 B 环形缓冲）
  *       并创建优先级 2 的 GNSS 接收/解析任务，对外只提供 App_Gnss_GetSnapshot()；
  *   0 = 完全不碰 UART5、不包含 app_Gnss.h，也不创建 GNSS 任务。
  * @note   只在“正常业务（APP_TIMING_TEST_ENABLE == 0）”与“阶段 13”下接线，
  *         阶段 1~12 的既有行为与串口占用不变；本轮不接屏幕、不接服务器、不启用 DMA。
  */
#ifndef APP_GNSS_ENABLE
#define APP_GNSS_ENABLE             1
#endif

/**
  * @brief  阶段 14（最小系统：屏幕 + DHT11）逐项加任务的开关，只在
  *         APP_TIMING_TEST_ENABLE == 14 时生效；其它阶段忽略。
  *
  *   用途：DHT11 在“全量业务”下读不到、在最小系统下能读，用来定位是哪个
  *         模块把它挤坏的。四个开关默认**全 0**（T026-R07）；排查时每次只把
  *         一个临时改成 1，重编烧录后看屏幕末行的 `DHT ok/er/st` 与
  *         `E/K/W/A`（边沿数 / 应答宽度 / 起始脉宽 / 应答延迟）是否变化。
  *   顺序建议：IMU -> NET -> MOTOR -> GNSS；遥测（含它自己的 DHT 任务）
  *         已经由阶段 4 与阶段 0 覆盖，这里不再单独列。
  * @note   这些宏只控制阶段 14 的初始化和建任务，不改各模块自身的
  *         APP_xxx_ENABLE，也不改业务阶段的优先级与栈。阶段 14 全开也不等于
  *         正常业务：DHT 数据源（app_Dht 2 s vs 遥测 5 s）、遥测路径都不同。
  */
#ifndef APP_MIN_ADD_IMU
#define APP_MIN_ADD_IMU             0U
#endif

#ifndef APP_MIN_ADD_NET
#define APP_MIN_ADD_NET             0U
#endif

#ifndef APP_MIN_ADD_MOTOR
#define APP_MIN_ADD_MOTOR           0U
#endif

#ifndef APP_MIN_ADD_GNSS
#define APP_MIN_ADD_GNSS            0U
#endif

/**
  * @brief  应用层初始化：调用 App_Bsp_Init()，把板子带到安全已知状态
  *         （B/C 两路电机停机、红灯 DS0 与绿灯 DS1 熄灭），再打印版本/VTOR，
  *         最后按开关初始化屏幕：APP_LCD_TEST_ENABLE 走自检，APP_LVGL_ENABLE 走 LVGL；
  *         APP_IMU_ENABLE != 0 时再初始化 USART6 与协议解析器；
  *         APP_NET_ENABLE != 0 时最后初始化 USART3 与 ESP-01S 解析层（配置为空不报错）；
  *         APP_TELEMETRY_ENABLE != 0 时再初始化遥测模块（生成 boot_id、解析上报主题）；
 *         APP_GNSS_ENABLE != 0 时最后初始化 UART5 与 NMEA 解析器（9600/8N1，只收不发）。
  * @note   必须在创建任务与启动调度器之前调用；可重复调用。
  */
void App_Init(void);

/**
  * @brief  创建全部应用任务（当前为 app_Led 的红/绿两个任务；电机测试轮另加
  *         app_MotorCtrl 的按键任务；APP_LCD_TEST_ENABLE != 0 时加 app_LcdTest 的屏幕自检任务；
  *         APP_LVGL_ENABLE != 0 时加 app_Lvgl 的 GUI 任务；
  *         APP_IMU_ENABLE != 0 时加 app_Imu 的解析任务；
  *         APP_NET_ENABLE != 0 时加 app_Net 的网络任务；
  *         APP_TELEMETRY_ENABLE != 0 时最后加 app_Telemetry 的遥测任务；
 *         APP_GNSS_ENABLE != 0 时加 app_Gnss 的 GNSS 接收任务）。
  * @note   前置条件：已调用 App_Init()；不得已启动调度器。
  *         任一任务创建失败时：记录 APP_FAULT_TASK_CREATE、全板关断、返回实际错误码，
  *         调用方不得启动调度器。后续接入新模块时在此按“全部成功才算成功”追加。
  * @retval pdPASS                    全部任务创建成功
  * @retval errCOULD_NOT_ALLOCATE_…   失败（原样返回底层错误码）
  */
BaseType_t App_CreateTasks(void);

/**
  * @brief  vTaskStartScheduler() 意外返回时的收尾。
  * @note   记录 APP_FAULT_SCHEDULER_RETURN、关两灯并停机，不返回。
  */
void App_SchedulerExited(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

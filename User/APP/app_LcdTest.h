/**
  ******************************************************************************
  * @file    app_LcdTest.h
  * @brief   TFTLCD（MCU 屏）上电自检任务：读 ID、五色清屏、基础图案、横竖屏各一次
  * @author  DSH
  * @date    2026-12-08
  *
  * 定位（T017/V2）：
  *   - 只做屏幕自检与演示，不接 LVGL、不接触摸（XPT2046）、不做中文字库；
  *   - 驱动在 Drivers/BSP/LCD（lcd.c/lcd.h/lcd_ex.c/lcdfont.h），本文件属应用层；
  *   - 屏幕由本任务的单一任务独占，BSP 内不含任何 FreeRTOS 调用。
  *
  * 依赖方向：app_LcdTest.c -> lcd.c(驱动) -> 标准库 FSMC/GPIO/RCC + Dwt。
  *   本文件不 include APP.h/main.h，驱动也不反向依赖本模块。
  *
  * 时序（联调 T017/V2 第 C 条）：
  *   1) App_Init() 内、App_PrintBootInfo() 之后、vTaskStartScheduler() 之前调用
  *      App_LcdTest_Init()：此时 USART1 已就绪（失败可打印原因），调度器尚未启动
  *      （不依赖任何任务/队列），DWT 若未初始化会先初始化。
  *   2) App_CreateTasks() 内创建本任务；任务只做“清屏 + 画图 + 延时”，
  *      延时全部用 vTaskDelay + pdMS_TO_TICKS，不忙等、不阻塞调度。
  *
  * 开关（联调 T017/V2 第 C 条）：
  *   APP_LCD_TEST_ENABLE = 0（当前值，T018 起）：完全不碰 LCD（不初始化 FSMC/GPIO、不建任务）；
  *                                屏幕改由 app_Lvgl 接管。整个 .c 体不编译，符合 R01 教训。
  *   APP_LCD_TEST_ENABLE = 1（回退用）：初始化屏幕并创建 10 ms 之外的低频自检任务，
  *                                   此时必须同时把 APP_LVGL_ENABLE 置 0（两者互斥；
  *                                   同时为 1 会被 APP.c 的编译期 #error 拒绝）。
  *   本开关与 APP_BSP_MOTOR_ENABLE 相互独立：屏幕自检不会使能电机。
  ******************************************************************************
  */

#ifndef __APP_LCDTEST_H
#define __APP_LCDTEST_H

#ifdef __cplusplus
extern "C" {
#endif

#include "FreeRTOS.h"
#include "task.h"

/* 屏幕自检开关：1=启用（默认），0=完全不碰 LCD */
#ifndef APP_LCD_TEST_ENABLE
#define APP_LCD_TEST_ENABLE         0
#endif

#define APP_LCDTEST_TASK_STACK_WORDS    512U    /* 任务栈：字（512 字 = 2 KiB），写图案只用局部变量 */
#define APP_LCDTEST_TASK_PRIORITY       1U      /* 与双灯同级，低于后续闭环控制；屏幕不需要高优先级 */
#define APP_LCDTEST_TASK_NAME           "LCD"   /* 任务名（调试器可见） */
#define APP_LCDTEST_COLOR_MS            1000U   /* 五色清屏每色停留时间 */
#define APP_LCDTEST_PATTERN_MS          3000U   /* 竖屏/横屏静态图案停留时间 */
#define APP_LCDTEST_IDLE_MS             1000U   /* 自检结束后的空转节拍 */

/**
  * @brief  屏幕初始化（读 ID + 厂商初始化序列 + 竖屏 + 背光）
  * @note   必须在调度器启动前、USART1 就绪后调用；内部会确保 Dwt_Init 已做。
  *         未知 ID（0x0000/0xFFFF/不在支持表内）时：关背光、置 g_app_lcdtest_ok=0、
  *         打印一行失败原因，不伪装成 ILI9341 成功；后续任务不进入绘图循环。
  * @retval 无
  */
void App_LcdTest_Init(void);

/**
  * @brief  创建屏幕自检任务
  * @note   前置条件：已调用 App_LcdTest_Init()。创建失败时调用方按现有路径记录故障并停机。
  * @retval pdPASS  任务已创建（或 ID 失败但仍创建了空转任务）
  * @retval 其它    xTaskCreate 的原始错误码
  */
BaseType_t App_LcdTest_Create(void);

/* ---- 观察量（Watch / 调试器用，不加持续串口打印） ---- */
extern TaskHandle_t g_app_lcdtest_task;        /* 任务句柄，NULL 表示未创建 */
extern BaseType_t   g_app_lcdtest_create_ret;  /* xTaskCreate 返回码 */
extern uint16_t     g_app_lcdtest_id;          /* 读回的驱动 IC ID（如 0x9341 / 0x7789） */
extern uint16_t     g_app_lcdtest_width;       /* 当前显示方向下的宽 */
extern uint16_t     g_app_lcdtest_height;      /* 当前显示方向下的高 */
extern uint8_t      g_app_lcdtest_dir;         /* 0=竖屏，1=横屏 */
extern uint8_t      g_app_lcdtest_ok;          /* 1=ID 受支持，0=失败（此时不绘图） */
extern uint8_t      g_app_lcdtest_stage;       /* 阶段：0 未开始 1 五色 2 竖屏 3 横屏 4 完成 */
extern uint32_t     g_app_lcdtest_scan_count;  /* 任务循环计数（证明任务在跑） */

#ifdef __cplusplus
}
#endif

#endif /* __APP_LCDTEST_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

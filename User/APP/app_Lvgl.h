/**
 * @file    app_Lvgl.h
 * @brief   LVGL v8.3 移植层与最小 UI（显示端口 + GUI 任务 + 观察量）。
 * @author  DSH
 * @date    2026-12-08
 *
 * 定位：
 *   - 本模块是 APP 层胶水：把 Middlewares/LVGL 的 GUI 库接到 Drivers/BSP/LCD 的
 *     FSMC 屏幕上，并用一个 FreeRTOS 任务驱动 lv_timer_handler()。
 *   - 屏幕驱动（读 ID、初始化序列、写 GRAM）全部在 Drivers/BSP/LCD 里，
 *     本模块不直接操作 FSMC 寄存器、不碰 GPIO。
 *   - 只做显示，不做触摸：本轮不注册任何 lv_indev，触摸留给后续任务。
 *
 * 开关：
 *   APP_LVGL_ENABLE 定义在 APP.h（不是本头文件），取值 0/1：
 *     0 = 不初始化 LVGL、不建 GUI 任务，屏幕保持空白（电机/双灯逻辑不受影响）；
 *     1 = 初始化屏幕 + LVGL + 最小 UI，并创建 GUI 任务。
 *   放在 APP.h 的原因：本头文件整体只在宏为 1 时被包含，宏若定义在本头文件内，
 *   包含它的 .c 会按 0 把调用点整段裁掉（T017/V2 的 R01 就是这样踩的）。
 *
 * 与 LCD 自检任务的关系：
 *   app_LcdTest 与 app_Lvgl 都要独占屏幕，二者互斥，同一时刻只能开一个。
 *   本轮起 APP_LCD_TEST_ENABLE = 0、APP_LVGL_ENABLE = 1，屏幕交给 LVGL。
 *
 * 线程模型：
 *   所有 LVGL API 只能在 GUI 任务里调用（lv_init 与 UI 构建在调度启动前，
 *   此时只有主流程在跑，不构成并发）。其它任务不得直接调用 LVGL 接口。
 */

#ifndef APP_LVGL_H
#define APP_LVGL_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"
#include "lvgl.h"

/* ============================ 可调参数 ============================ */

/** GUI 任务栈深（字，1 字 = 4 字节）。LVGL 渲染有递归，留足余量。 */
#define APP_LVGL_TASK_STACK_WORDS   1024U

/** GUI 任务优先级：高于双灯（1），与 LCD 自检任务同级。 */
#define APP_LVGL_TASK_PRIORITY      3U    /* 与 IMU(3)/LOG(3) 同级：避免被压到电机任务(4)下面长期拿不到 CPU */

/** GUI 任务名（Watch 窗口里可读）。 */
#define APP_LVGL_TASK_NAME          "LVGL"

/** lv_timer_handler() 调用周期（ms）。5 ms 足够 30 ms 刷新周期。 */
#define APP_LVGL_TASK_PERIOD_MS     5U

/* 显示缓冲与分辨率宏已迁到 porting 层：Middlewares/LVGL/LVGL/porting/lv_port_disp.h 的
   LV_PORT_DISP_HOR_RES / LV_PORT_DISP_VER_RES / LV_PORT_DISP_BUF_LINES（240 x 320、40 行）。 */

/* ============================ 接口 ============================ */

/**
 * @brief  初始化屏幕与 LVGL，并构建最小 UI。
 * @note   必须在调度器启动前调用（App_Init 内、串口初始化之后）。
 *         失败时置 g_app_lvgl_ok = 0 并打印原因，不阻塞启动、不进入绘图循环。
 */
void App_Lvgl_Init(void);

/**
 * @brief  创建 GUI 任务。
 * @retval pdPASS 成功；其它值为 xTaskCreate 的返回码（调用方负责走故障关断）。
 */
BaseType_t App_Lvgl_Create(void);

/* ============================ 观察量 ============================ */

extern TaskHandle_t g_app_lvgl_task;            /* GUI 任务句柄 */
extern BaseType_t   g_app_lvgl_create_ret;      /* 任务创建返回码 */
extern uint16_t     g_app_lvgl_lcd_id;          /* 屏幕读回的控制器 ID */
extern uint16_t     g_app_lvgl_width;           /* LVGL 水平分辨率 */
extern uint16_t     g_app_lvgl_height;          /* LVGL 垂直分辨率 */
extern uint8_t      g_app_lvgl_ok;              /* 1 = LVGL 已就绪 */
extern volatile uint32_t g_app_lvgl_handler_count;  /* lv_timer_handler 调用次数 */
extern volatile uint32_t g_app_lvgl_flush_count;    /* flush 回调次数 */
extern volatile uint32_t g_app_lvgl_flush_per_s;  /* 每秒 flush 次数（缓冲块数，非帧数） */
extern volatile uint32_t g_app_lvgl_fps;          /* 累计平均帧率（自初始化或上次重置以来），非 1 s 窗口 */

#endif /* APP_LVGL_H */

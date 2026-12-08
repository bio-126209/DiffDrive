/**
 * @file lv_port_disp.h
 * @brief TFTLCD（FSMC 16 位 8080）显示端口声明。
 *
 * 本文件由 LVGL v8.3.11 官方模板 examples/porting/lv_port_disp_template.h 改造而来：
 *   1) 去掉模板的 "#if 0" 包裹与 LV_LVGL_H_INCLUDE_SIMPLE 分支，直接包含拍平树的 lvgl.h；
 *   2) 分辨率与缓冲行数改为本工程的实际值（竖屏 240x320，单缓冲 40 行）；
 *   3) 只保留本工程实际使用的 lv_port_disp_init 与 flush 使能开关。
 */
#ifndef LV_PORT_DISP_H
#define LV_PORT_DISP_H

#ifdef __cplusplus
extern "C" {
#endif

/*********************
 *      INCLUDES
 *********************/
#include "../../lvgl.h"          /* 拍平树根头：Middlewares/LVGL/LVGL/lvgl.h */
#include <stdint.h>          /* uint32_t：下面 extern 的 flush 计数 */

/*********************
 *      DEFINES
 *********************/
/* 缓冲按竖屏最大宽度分配（像素），高度方向按块滚动 */
#define LV_PORT_DISP_HOR_RES        240
#define LV_PORT_DISP_VER_RES        320
#define LV_PORT_DISP_BUF_LINES      40

/**********************
 * GLOBAL PROTOTYPES
 **********************/
/* 初始化并注册 LVGL 显示驱动（需先 lv_init()，且屏幕已完成 lcd_init()） */
void lv_port_disp_init(void);

/* 暂停 / 恢复 flush：暂停期间 LVGL 仍会渲染，但不再写屏 */
void disp_enable_update(void);
void disp_disable_update(void);

/**********************
 * GLOBAL VARIABLES
 **********************/
/* flush 回调累计次数：由 lv_port_disp.c 递增，应用层只读（用于观察刷新频度）*/
extern volatile uint32_t g_lv_port_disp_flush_count;

/**********************
 *      MACROS
 **********************/

#ifdef __cplusplus
} /*extern "C"*/
#endif

#endif /*LV_PORT_DISP_H*/

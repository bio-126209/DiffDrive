/**
 ******************************************************************************
 * @file    lv_tick_freertos.h
 * @brief   LVGL 时基来源的包含包装：保证 FreeRTOS.h 先于 task.h 被包含。
 * @author  DSH
 * @date    2026-12-08
 * @note    1. LVGL 的 lv_conf.h 通过 LV_TICK_CUSTOM_INCLUDE 只包含一个头；
 *             而 FreeRTOS 的 task.h 强制要求 FreeRTOS.h 先行（否则触发
 *             "#error include FreeRTOS.h must appear in source files before
 *             include task.h"）。本头把这两步固定下来，供 lv_hal_tick.c 使用。
 *          2. 只做包含顺序封装，不定义任何宏/函数，不引入额外依赖。
 *          3. 依附关系：lv_conf.h(LV_TICK_CUSTOM_INCLUDE) -> 本头 -> FreeRTOS。
 ******************************************************************************
 */
#ifndef LV_TICK_FREERTOS_H
#define LV_TICK_FREERTOS_H

#include "FreeRTOS.h"   /* 必须先于 task.h：FreeRTOS 的强制包含顺序 */
#include "task.h"       /* 提供 xTaskGetTickCount() */

#endif /* LV_TICK_FREERTOS_H */

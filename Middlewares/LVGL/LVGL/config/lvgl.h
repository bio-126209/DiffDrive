/**
 * @file lvgl.h
 * @brief 拍平目录结构下的转发头（兜底）。
 *
 * 本工程的 LVGL 目录已把上游 src 目录的内容（core/draw/extra/font/hal/misc/widgets）
 * 平铺到 Middlewares/LVGL/LVGL/ 下，因此真正的总头文件是同级的 ../lvgl.h
 * （由上游根 lvgl.h 去掉 src 前缀得到）。
 *
 * 注意：这里的宏名不能叫 LVGL_H。真正的总头文件用 LVGL_H 做包含守卫，
 * 若转发头先定义同名宏再包含它，总头文件会被整体跳过，只剩一堆未声明标识符。
 */

#ifndef LVGL_FORWARD_H
#define LVGL_FORWARD_H

#include "../lvgl.h"

#endif /*LVGL_FORWARD_H*/

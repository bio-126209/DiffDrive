/**
 * @file    lvgl.h
 * @brief   拍平版 LVGL 的上级转发头（仅为相对包含路径服务）
 *
 * LVGL 8.3 官方源码里部分文件写成 #include "../../lvgl.h"：
 *   - 在官方 src/ 树下，两级上跳正好回到仓库根的 lvgl.h；
 *   - 本工程把 src/ 的内容整层拍平到 Middlewares/LVGL/LVGL/，
 *     两级上跳会落到 Middlewares/LVGL/ 这一层，这里原本没有 lvgl.h，
 *     于是 core/lv_theme.c、font/lv_font_*.c 等 30 个文件编译失败。
 *
 * 该文件只做转发，真正的声明仍来自 Middlewares/LVGL/LVGL/lvgl.h。
 * 注意：守卫名必须与真头文件的 LVGL_H 不同，否则会把真头整体挡掉。
 */
#ifndef LVGL_ROOT_FORWARD_H
#define LVGL_ROOT_FORWARD_H

#include "LVGL/lvgl.h"

#endif /* LVGL_ROOT_FORWARD_H */

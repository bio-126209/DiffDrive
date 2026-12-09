/**
 * @file lv_port_disp.c
 * @brief TFTLCD（FSMC 16 位 8080）显示端口实现。
 *
 * 由 LVGL v8.3.11 官方模板 examples/porting/lv_port_disp_template.c 改造而来，改造点：
 *   1) "#if 0" 打开为 "#if 1"（模板默认不参与编译）；
 *   2) include 改为本工程的 lv_port_disp.h（原模板里写的是带 _template 后缀的旧头名，本工程不使用）；
 *   3) 分辨率不再用固定的 320x240 宏，而是取 LCD 驱动读回的实际尺寸（竖屏 240x320）；
 *   4) 缓冲取一套单缓冲 40 行（模板给了三套互斥示例，只能保留一套）；
 *   5) disp_init() 留空：屏幕初始化由应用层 App_Lvgl_Init() 调 lcd_init() 完成；
 *   6) disp_flush() 填入本工程的写屏实现：lcd_set_window + lcd_write_ram_prepare + lcd_wr_data。
 */

/*Copy this file as "lv_port_disp.c" and set this value to "1" to enable content*/
#if 1

/*********************
 *      INCLUDES
 *********************/
#include "lv_port_disp.h"
#include "lcd.h"                /* lcddev / lcd_set_window / lcd_write_ram_prepare / lcd_wr_data */
#include "Dwt.h"                /* lcddev / lcd_set_window / lcd_write_ram_prepare / lcd_wr_data */
#include <stdbool.h>

/*********************
 *      DEFINES
 *********************/

/**********************
 *      TYPEDEFS
 **********************/

/**********************
 *  STATIC PROTOTYPES
 **********************/
static void disp_init(void);
static void disp_flush(lv_disp_drv_t * disp_drv, const lv_area_t * area, lv_color_t * color_p);

/**********************
 *  STATIC VARIABLES
 **********************/

/* 单缓冲：240 x 40 像素 x 2 B = 19200 B，整屏分 8 块刷完 */
static lv_color_t disp_buf_1[LV_PORT_DISP_HOR_RES * LV_PORT_DISP_BUF_LINES];
static lv_disp_draw_buf_t draw_buf_dsc;
static lv_disp_drv_t      disp_drv;

/* flush 回调累计次数：应用层用它折算每秒刷新块数（观察量，非 LVGL 接口） */
volatile uint32_t g_lv_port_disp_flush_count = 0U;

/**
 * @brief 初始化并注册显示驱动。
 * @note  调用前必须已完成 lv_init() 与 lcd_init()。
 */
void lv_port_disp_init(void)
{
    uint16_t width  = (lcddev.width  > 0U) ? lcddev.width  : (uint16_t)LV_PORT_DISP_HOR_RES;
    uint16_t height = (lcddev.height > 0U) ? lcddev.height : (uint16_t)LV_PORT_DISP_VER_RES;

    /* 缓冲按 240 宽分配，宽度超出时按缓冲上限走（本工程固定竖屏，不会触发） */
    if (width > (uint16_t)LV_PORT_DISP_HOR_RES)
    {
        width = (uint16_t)LV_PORT_DISP_HOR_RES;
    }

    /* 屏幕与所需外设的底层初始化（此处留空：由 App_Lvgl_Init 调 lcd_init 完成） */
    disp_init();

    /* 单一缓冲，按行分块 */
    lv_disp_draw_buf_init(&draw_buf_dsc,
                          disp_buf_1,
                          NULL,
                          LV_PORT_DISP_HOR_RES * LV_PORT_DISP_BUF_LINES);

    lv_disp_drv_init(&disp_drv);
    disp_drv.hor_res  = (lv_coord_t)width;
    disp_drv.ver_res  = (lv_coord_t)height;
    disp_drv.flush_cb = disp_flush;
    disp_drv.draw_buf = &draw_buf_dsc;

    /* 注册驱动 */
    lv_disp_drv_register(&disp_drv);
}

/**********************
 *   STATIC FUNCTIONS
 **********************/

/* 屏幕及所需外设初始化：本工程在 App_Lvgl_Init() 里调 lcd_init()，这里无事可做 */
static void disp_init(void)
{
    /* 预留：若将来把 lcd_init() 也搬进端口层，在这里调用 */
}

volatile bool disp_flush_enabled = true;

/* 允许 flush 写屏 */
void disp_enable_update(void)
{
    disp_flush_enabled = true;
}

/* 禁止 flush 写屏（LVGL 仍渲染，只是不落到屏上） */
void disp_disable_update(void)
{
    disp_flush_enabled = false;
}

/**
 * @brief 把一个区域的像素写进屏 GRAM。
 * @param area    : 区域（x1/y1 与 x2/y2 都包含在内）
 * @param color_p : RGB565 像素，行优先连续存放
 * @note  FSMC 为同步写，写完即可通知 LVGL 复用缓冲，因此不需要 DMA 完成中断。
 */
static void disp_flush(lv_disp_drv_t * disp_drv, const lv_area_t * area, lv_color_t * color_p)
{
    uint16_t width  = (uint16_t)(area->x2 - area->x1 + 1);
    uint16_t height = (uint16_t)(area->y2 - area->y1 + 1);
    uint32_t total  = (uint32_t)width * (uint32_t)height;
    uint32_t i;

    if (disp_flush_enabled)
    {
        /* 开窗：驱动内部按控制器型号选 0x2A/0x2B 或 5510 的 4 段寄存器写 */
        lcd_set_window((uint16_t)area->x1, (uint16_t)area->y1, width, height);

        /* 发写 GRAM 命令后连续写像素 */
        lcd_write_ram_prepare();
        for (i = 0U; i < total; i++)
        {
            lcd_wr_data((uint16_t)color_p[i].full);
        }

        g_lv_port_disp_flush_count++;
    }

    /* 无论是否写屏都要通知 LVGL：缓冲已经可以复用 */
    lv_disp_flush_ready(disp_drv);
}

#else /*Enable this file at the top*/

/*This dummy typedef exists purely to silence -Wpedantic.*/
typedef int keep_pedantic_happy;
#endif

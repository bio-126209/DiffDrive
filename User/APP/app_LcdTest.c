/**
  ******************************************************************************
  * @file    app_LcdTest.c
  * @brief   TFTLCD（MCU 屏）上电自检：读 ID -> 五色清屏 -> 竖屏图案 -> 横屏图案
  * @author  DSH
  * @date    2026-12-08
  *
  * 依据：联调 T017/V2 第 C、D 条；屏幕驱动见 Drivers/BSP/LCD。
  *
  * 执行顺序（全部在 LCD 任务内串行，屏幕为单任务独占）：
  *   1) 五色清屏：红、绿、蓝、白、黑，每色约 1 秒；
  *   2) 竖屏 240x320：边框、四角标记、直线、矩形、实心色块、圆与实心圆、ASCII 标签；
  *   3) 横屏 320x240：同构图元重绘一次，验证扫描方向与坐标映射；
  *   4) 停留在横屏静态画面，任务只做低频空转（不再重绘、不刷屏）。
  *
  * 失败语义：
  *   - DWT 不可用或驱动 ID 不在支持列表（0x9341/0x7789/0x5310/0x7796/0x5510/0x9806/0x1963）
  *     时置 g_app_lcdtest_ok = 0、关背光、打印一行原因；
  *   - 此时任务仍会创建但不进入绘图循环（只空转），避免用白屏冒充“自检通过”；
  *   - LCD 未插入/排线松脱时读回 0x0000 或 0xFFFF，走同一失败路径，启动不会被永久卡住。
  *
  * 约束：
  *   - 不接 LVGL、不接触摸、不用中文字库；只用屏内置 GRAM，不分配整屏帧缓冲；
  *   - 延时全部为 vTaskDelay + pdMS_TO_TICKS，不忙等、不长关中断、不持 LED 状态；
  *   - 本模块不碰电机：屏幕自检不会启动 TIM9、不会拉高 STBY。
  ******************************************************************************
  */

/* 头文件包含 ----------------------------------------------------------------*/
#include "app_LcdTest.h"        /* 本模块接口、任务参数与观察量 */
#include "lcd.h"                /* 屏幕驱动：lcd_init/lcd_clear/画图/字符串 */
#include "Dwt.h"                /* Dwt_Init/Dwt_IsReady：驱动内部 50ms/5ms 等待要用 */
#include <stdio.h>
#include "app_Log.h"              /* printf：只在阶段切换与失败时打印，不循环刷屏 */

/* T017-R01：整体受 APP_LCD_TEST_ENABLE 控制，关闭时本文件不产生任何代码，
   避免在宏为 0 的配置下仍把 FSMC/LCD 代码链进镜像。 */
#if (APP_LCD_TEST_ENABLE != 0)

/* 私有宏定义 ----------------------------------------------------------------*/
#define LCDTEST_COLOR_COUNT     5U          /* 五色清屏的颜色个数 */

#define LCDTEST_ID_9341         0x9341U     /* ILI9341 */
#define LCDTEST_ID_7789         0x7789U     /* ST7789（读 0x04 得 0x8552 后映射为 0x7789） */
#define LCDTEST_ID_5310         0x5310U     /* NT35310 */
#define LCDTEST_ID_7796         0x7796U     /* ST7796 */
#define LCDTEST_ID_5510         0x5510U     /* NT35510 */
#define LCDTEST_ID_9806         0x9806U     /* ILI9806 */
#define LCDTEST_ID_1963         0x1963U     /* SSD1963 */

/* 私有函数声明 --------------------------------------------------------------*/
static void LcdTest_FormatHex(uint16_t value, char *buf);
static uint8_t LcdTest_IdSupported(uint16_t id);
static void LcdTest_SyncGeometry(void);
static void LcdTest_DrawPattern(void);
static void LcdTestTask(void *pv_parameters);

/* 观察量定义（app_LcdTest.h 中 extern 声明） ---------------------------------*/
TaskHandle_t g_app_lcdtest_task = NULL;         /* 任务句柄 */
BaseType_t   g_app_lcdtest_create_ret = pdFAIL; /* xTaskCreate 的原始返回码 */
uint16_t     g_app_lcdtest_id = 0U;             /* 读回的驱动 IC ID */
uint16_t     g_app_lcdtest_width = 0U;          /* 当前方向下的宽 */
uint16_t     g_app_lcdtest_height = 0U;         /* 当前方向下的高 */
uint8_t      g_app_lcdtest_dir = 0U;            /* 0=竖屏 1=横屏 */
uint8_t      g_app_lcdtest_ok = 0U;             /* 1=ID 受支持 */
uint8_t      g_app_lcdtest_stage = 0U;          /* 0 未开始 1 五色 2 竖屏 3 横屏 4 完成 */
uint32_t     g_app_lcdtest_scan_count = 0U;     /* 任务循环计数 */

/**
  * @brief       把 16 位 ID 格式化成 "0x1234" 形式的 7 字节字符串（含结束符）
  * @param       value : 待格式化的 ID
  * @param       buf   : 输出缓冲，至少 7 字节
  * @note        驱动自带的 lcd_show_xnum 只支持十进制，这里自己格式化后走字符串接口。
  * @retval      无
  */
static void LcdTest_FormatHex(uint16_t value, char *buf)
{
    static const char hex_table[] = "0123456789ABCDEF";     /* 大写十六进制字符表 */
    uint8_t i;

    buf[0] = '0';
    buf[1] = 'x';
    for (i = 0U; i < 4U; i++)                               /* 从最高半字节开始填 4 位 */
    {
        buf[2U + i] = hex_table[(value >> ((3U - i) * 4U)) & 0x0FU];
    }
    buf[6] = '\0';
}

/**
  * @brief       判断读回的 ID 是否为驱动已支持的类型
  * @param       id : lcddev.id
  * @retval      1 支持；0 不支持（含 0x0000/0xFFFF/其它）
  */
static uint8_t LcdTest_IdSupported(uint16_t id)
{
    if ((id == LCDTEST_ID_9341) || (id == LCDTEST_ID_7789) ||
        (id == LCDTEST_ID_5310) || (id == LCDTEST_ID_7796) ||
        (id == LCDTEST_ID_5510) || (id == LCDTEST_ID_9806) ||
        (id == LCDTEST_ID_1963))
    {
        return 1U;
    }

    return 0U;
}

/**
  * @brief  把当前 lcddev 的宽、高与扫描方向同步到本模块的几何缓存。
  *  
  * @param  无
  *   
  * @retval  无
  */
static void LcdTest_SyncGeometry(void)
{
    g_app_lcdtest_width = lcddev.width;
    g_app_lcdtest_height = lcddev.height;
    g_app_lcdtest_dir = lcddev.dir;
}

/**
  * @brief       画一屏静态测试图案（按 lcddev 当前宽高自适应，竖屏/横屏共用）
  * @note        坐标全部由 width/height 推导并留 2~4 px 余量，避免越界写 GRAM。
  * @param       无
  * @retval      无
  */
static void LcdTest_DrawPattern(void)
{
    uint16_t w = lcddev.width;                          /* 当前宽，竖屏 240 / 横屏 320 */
    uint16_t h = lcddev.height;                         /* 当前高，竖屏 320 / 横屏 240 */
    uint16_t cx = (uint16_t)(w / 2U);                   /* 水平中心 */
    uint16_t top = 88U;                                 /* 文本区下沿，图案从这里开始 */
    uint16_t bottom = (uint16_t)(h - 6U);               /* 图案区下沿（留边框余量） */
    uint16_t mid = (uint16_t)((top + bottom) / 2U);     /* 图案区中线 */
    uint16_t block_x0 = 12U;                            /* 色块区左起点 */
    uint16_t block_x1 = (uint16_t)(w - 13U);            /* 色块区右终点 */
    uint16_t block_w = (uint16_t)((block_x1 - block_x0 - 16U) / 3U); /* 三段等宽，段间留 8 px */
    uint16_t block_y0 = (uint16_t)(top + 8U);           /* 色块上沿 */
    uint16_t block_y1 = (uint16_t)(top + 48U);          /* 色块下沿 */
    char id_text[8];                                    /* "0x9341" 形式的 ID 字符串 */

    /* 1) 外边框与四角标记：检查边界是否被裁切、行列映射是否错位 */
    lcd_draw_rectangle(2U, 2U, (uint16_t)(w - 3U), (uint16_t)(h - 3U), BLUE);
    lcd_fill(2U, 2U, 18U, 18U, RED);
    lcd_fill((uint16_t)(w - 19U), 2U, (uint16_t)(w - 3U), 18U, RED);
    lcd_fill(2U, (uint16_t)(h - 19U), 18U, (uint16_t)(h - 3U), RED);
    lcd_fill((uint16_t)(w - 19U), (uint16_t)(h - 19U), (uint16_t)(w - 3U), (uint16_t)(h - 3U), RED);

    /* 2) 文本区：标题、ID、分辨率、方向（ASCII 16 号字，每字 8 px 宽） */
    lcd_show_string(24U, 6U, 190U, 18U, 16U, "TFTLCD TEST T017/V2", WHITE);

    LcdTest_FormatHex(g_app_lcdtest_id, id_text);
    lcd_show_string(24U, 26U, 60U, 18U, 16U, "ID:", WHITE);
    lcd_show_string(56U, 26U, 60U, 18U, 16U, id_text, YELLOW);

    lcd_show_string(24U, 46U, 20U, 18U, 16U, "W", WHITE);
    lcd_show_num(32U, 46U, w, 3U, 16U, WHITE);
    lcd_show_string(72U, 46U, 20U, 18U, 16U, "H", WHITE);
    lcd_show_num(80U, 46U, h, 3U, 16U, WHITE);

    if (g_app_lcdtest_dir == 0U)
    {
        lcd_show_string(24U, 66U, 160U, 18U, 16U, "PORTRAIT 240x320", CYAN);
    }
    else
    {
        lcd_show_string(24U, 66U, 160U, 18U, 16U, "LANDSCAPE 320x240", CYAN);
    }

    /* 3) 直线：两条水平线 + 两条对角线，检查逐点寻址与连续写 */
    lcd_draw_line(12U, (uint16_t)(mid - 2U), (uint16_t)(w - 13U), (uint16_t)(mid - 2U), WHITE);
    lcd_draw_line(12U, mid, (uint16_t)(w - 13U), mid, CYAN);
    lcd_draw_line(12U, block_y1, (uint16_t)(w - 13U), (uint16_t)(bottom - 2U), GRAY);

    /* 4) 三个实心色块：红/绿/蓝三基色，检查色彩通道顺序（RGB565 高低字节） */
    lcd_fill(block_x0, block_y0, (uint16_t)(block_x0 + block_w), block_y1, RED);
    lcd_fill((uint16_t)(block_x0 + block_w + 8U), block_y0,
             (uint16_t)(block_x0 + 2U * block_w + 8U), block_y1, GREEN);
    lcd_fill((uint16_t)(block_x0 + 2U * block_w + 16U), block_y0,
             (uint16_t)(block_x0 + 3U * block_w + 16U), block_y1, BLUE);

    /* 5) 圆：空心圆检查圆弧寻址，实心圆检查填充效率与溢出 */
    lcd_draw_circle(cx, (uint16_t)(mid + 24U), 26U, YELLOW);
    lcd_fill_circle(cx, (uint16_t)(bottom - 20U), 16U, MAGENTA);

    /* 6) 矩形：空心矩形检查四边闭合（与最外边框形成两级框） */
    lcd_draw_rectangle(12U, (uint16_t)(mid + 44U), (uint16_t)(w - 13U), (uint16_t)(bottom - 40U), GREEN);
}

/**
  * @brief       LCD 自检任务：五色 -> 竖屏图案 -> 横屏图案 -> 停在横屏
  * @param       pv_parameters : 未使用
  * @retval      无（任务不返回）
  */
static void LcdTestTask(void *pv_parameters)
{
    static const uint16_t color_list[LCDTEST_COLOR_COUNT] = {RED, GREEN, BLUE, WHITE, BLACK};
    static const char *const color_name[LCDTEST_COLOR_COUNT] = {"RED", "GREEN", "BLUE", "WHITE", "BLACK"};
    uint8_t i;

    (void)pv_parameters;

    /* ID 不受支持：不进入绘图循环，只空转，等用户检查接线/排线后重新上电 */
    if (g_app_lcdtest_ok == 0U)
    {
        App_Log_Printf("lcd: 驱动 ID 不受支持（0x%04X），跳过绘图自检\r\n", (unsigned int)g_app_lcdtest_id);
        for (;;)
        {
            g_app_lcdtest_scan_count++;
            vTaskDelay(pdMS_TO_TICKS(APP_LCDTEST_IDLE_MS));
        }
    }

    /* 阶段 1：五色整屏填充，每色约 1 秒 */
    g_app_lcdtest_stage = 1U;
    App_Log_Printf("lcd: 阶段1 五色清屏 %ux%u\r\n",
           (unsigned int)g_app_lcdtest_width, (unsigned int)g_app_lcdtest_height);
    for (i = 0U; i < LCDTEST_COLOR_COUNT; i++)
    {
        lcd_clear(color_list[i]);
        App_Log_Printf("lcd:   清屏 %s\r\n", color_name[i]);
        g_app_lcdtest_scan_count++;
        vTaskDelay(pdMS_TO_TICKS(APP_LCDTEST_COLOR_MS));
    }

    /* 阶段 2：竖屏 240x320 静态图案 */
    g_app_lcdtest_stage = 2U;
    lcd_display_dir(0U);                    /* 0 = 竖屏 */
    lcd_clear(BLACK);
    LcdTest_SyncGeometry();
    LcdTest_DrawPattern();
    App_Log_Printf("lcd: 阶段2 竖屏图案 %ux%u\r\n",
           (unsigned int)g_app_lcdtest_width, (unsigned int)g_app_lcdtest_height);
    g_app_lcdtest_scan_count++;
    vTaskDelay(pdMS_TO_TICKS(APP_LCDTEST_PATTERN_MS));

    /* 阶段 3：横屏 320x240 静态图案（验证扫描方向切换） */
    g_app_lcdtest_stage = 3U;
    lcd_display_dir(1U);                    /* 1 = 横屏 */
    lcd_clear(BLACK);
    LcdTest_SyncGeometry();
    LcdTest_DrawPattern();
    App_Log_Printf("lcd: 阶段3 横屏图案 %ux%u\r\n",
           (unsigned int)g_app_lcdtest_width, (unsigned int)g_app_lcdtest_height);
    g_app_lcdtest_scan_count++;
    vTaskDelay(pdMS_TO_TICKS(APP_LCDTEST_PATTERN_MS));

    /* 阶段 4：停在横屏静态画面，之后只做低频空转，不重绘、不刷屏 */
    g_app_lcdtest_stage = 4U;
    App_Log_Printf("lcd: 阶段4 自检完成，保持横屏画面\r\n");

    for (;;)
    {
        g_app_lcdtest_scan_count++;
        vTaskDelay(pdMS_TO_TICKS(APP_LCDTEST_IDLE_MS));
    }
}

/**
  * @brief  在调度器启动前确保 DWT 可用并初始化屏幕，成功后置 g_app_lcdtest_ok。
  *  
  * @param  无
  *   
  * @retval  无
  */
void App_LcdTest_Init(void)
{
    if (Dwt_IsReady() == 0U)                /* 驱动内部有 Dwt_DelayMs(50)/(5)，先保证 DWT 可用 */
    {
        Dwt_Init();
    }

    if (Dwt_IsReady() == 0U)                /* 仍不可用：不碰屏幕，直接报失败 */
    {
        g_app_lcdtest_ok = 0U;
        App_Log_Printf("lcd: DWT 不可用，跳过屏幕初始化\r\n");
        return;
    }

    lcd_init();                             /* 内部完成 FSMC 配置、读 ID、初始化序列、竖屏、背光、清白 */

    g_app_lcdtest_id = lcddev.id;
    LcdTest_SyncGeometry();

    if (LcdTest_IdSupported(g_app_lcdtest_id) != 0U)
    {
        g_app_lcdtest_ok = 1U;
        App_Log_Printf("lcd: 驱动 ID=0x%04X，%ux%u，fsmc bank4 @0x6C000000\r\n",
               (unsigned int)g_app_lcdtest_id,
               (unsigned int)g_app_lcdtest_width, (unsigned int)g_app_lcdtest_height);
    }
    else
    {
        g_app_lcdtest_ok = 0U;
        LCD_BL(0);                          /* 未知 ID：关背光，不让白屏冒充成功 */
        App_Log_Printf("lcd: 未知驱动 ID=0x%04X（支持 9341/7789/5310/7796/5510/9806/1963）\r\n",
               (unsigned int)g_app_lcdtest_id);
    }
}

/**
  * @brief       创建 LCD 自检任务
  * @note        ID 失败时仍然创建任务（任务内只空转），保证 Watch 里句柄与返回码始终可读。
  * @param       无
  * @retval      pdPASS 或 xTaskCreate 的原始错误码
  */
BaseType_t App_LcdTest_Create(void)
{
    BaseType_t ret;

    ret = xTaskCreate(LcdTestTask,                       /* 任务入口 */
                      APP_LCDTEST_TASK_NAME,             /* 任务名 "LCD" */
                      (configSTACK_DEPTH_TYPE)APP_LCDTEST_TASK_STACK_WORDS,
                      NULL,                              /* 无参数 */
                      (UBaseType_t)APP_LCDTEST_TASK_PRIORITY,
                      &g_app_lcdtest_task);              /* 句柄供 Watch 使用 */

    g_app_lcdtest_create_ret = ret;

    return ret;
}

/************************ (C) COPYRIGHT *****END OF FILE****/

#endif /* APP_LCD_TEST_ENABLE */

/**
  ******************************************************************************
  * @file    app_Lvgl.c
  * @brief   LVGL v8.3 移植层：FSMC 显示屏端口 + lv_timer_handler 任务 + 最小 UI
  * @author  DSH
  * @date    2026-12-08
  *
  * 依据：用户 2026-11-30 直接指派（按 CSDN 教程把 LVGL 加进工程后，由 DSH 完成端口层）。
  *
  * 分层：
  *   Drivers/BSP/LCD  -> 读 ID、初始化序列、set_window/写 GRAM（不认 LVGL）
  *   app_Lvgl.c（本文件） -> lv_init、显示驱动注册、flush 回调、UI、GUI 任务
  *   Middlewares/LVGL -> 未修改的 LVGL 源码（仅 lv_conf.h 按本板配置）
  *
  * flush 路径（单缓冲 + 阻塞写）：
 *   LVGL 渲染到 porting 层缓冲 -> lv_port_disp.c 的 disp_flush() 用 lcd_set_window() 开窗、
 *   lcd_write_ram_prepare() 发写 GRAM 命令、逐像素 lcd_wr_data() 写出，
  *   写完立即 lv_disp_flush_ready()。FSMC 是同步写，不需要 DMA 完成回调。
  *
  * 时基：
  *   lv_conf.h 里 LV_TICK_CUSTOM = 1，表达式取 xTaskGetTickCount() * portTICK_PERIOD_MS。
  *   本工程 configTICK_RATE_HZ = 1000，即 1 tick = 1 ms，与 LVGL 要求的毫秒一致。
  *   因此不需要额外的 lv_tick_inc()，也不占用定时器。
  *
  * 线程模型：
  *   lv_init() 与 UI 构建在调度启动前完成；此后所有 LVGL API 只在 GUI 任务内调用。
  *   其它任务不得直接调用 LVGL，避免与 lv_timer_handler() 并发改对象树。
  *
  * 失败语义：
  *   DWT 不可用、屏幕 ID 不在支持列表、分辨率不是 240x320、显示驱动注册失败时：
  *   置 g_app_lvgl_ok = 0、关背光、打印一行原因，不构建 UI；
  *   任务仍会创建但只空转，避免用白屏冒充“移植成功”。
  ******************************************************************************
  */

#include "APP.h"                /* APP_LVGL_ENABLE 开关（定义在 APP.h，不在被它保护的头里） */

#if (APP_LVGL_ENABLE != 0)

/* 本地日志开关：排查屏幕问题时改成 1。正常运行只保留 DHT11 与 Wi-Fi 日志。 */
#ifndef APP_LVGL_LOG_ENABLE
#define APP_LVGL_LOG_ENABLE     0
#endif

#if (APP_LVGL_LOG_ENABLE != 0)
#define LVGL_LOG(...)           App_Log_Printf(__VA_ARGS__)
#else
#define LVGL_LOG(...)           do { } while (0)
#endif

#include "app_Lvgl.h"           /* 本模块接口、任务参数与观察量 */
#include "Dwt.h"
#include "lcd.h"                /* 屏幕驱动：lcd_init/lcddev/lcd_display_dir/LCD_BL */
#include "lv_port_disp.h"       /* 显示端口：lv_port_disp_init（Middlewares/LVGL/LVGL/porting） */
#include "app_MotorCtrl.h"      /* 电机快照：LCD 只读，不参与闭环 */
#include "app_Bsp.h"            /* APP_TIMING_TEST_ENABLE：隔离阶段开关（唯一定义在 app_Bsp.h） */
#include "app_Led.h"            /* g_app_led_red_count：阶段 2 只读，用来在屏上显示翻转计数 */
#include "app_Net.h"            /* Wi-Fi/MQTT 连接状态快照（只读） */
#include "app_Gnss.h"           /* GNSS 定位快照（只读，不消费 UART5 数据） */
#include "app_Imu.h"            /* IMU 欧拉角快照（只读，不消费 USART6 数据） */
#include "app_Telemetry.h"
#include "app_Wdg.h"              /* 看门狗心跳 */
#include "app_Dht.h"           /* 阶段14：DHT11 单独采集任务的快照 */      /* DHT11 缓存（经遥测任务采样，屏幕不自己读单总线） */
#include "DHT11.h"              /* 诊断用：只读统计与一次总线电平，不发起采集 */

#include <stdio.h>
#include <string.h>               /* strcmp/strncpy：面板逐行比对，避免整块重绘 */
#include "app_Log.h"              /* printf：只在初始化与失败时打印 */

/* ============================ 编译期约束 ============================ */

#if (LV_COLOR_DEPTH != 16)
#error "app_Lvgl.c 按 16 位 RGB565 编写，lv_conf.h 的 LV_COLOR_DEPTH 必须为 16"
#endif

#if (LV_COLOR_16_SWAP != 0)
#error "app_Lvgl.c 直写 16 位 MCU 屏 GRAM，lv_conf.h 的 LV_COLOR_16_SWAP 必须为 0"
#endif

/* ============================ 私有宏 ============================ */

/** UI 文字用的默认字号（lv_conf.h 只开了 Montserrat 14）。 */
#define LVGL_UI_FONT        (&lv_font_montserrat_14)

/** 状态刷新的软件定时器周期（ms）。 */
#define LVGL_UI_TIMER_MS    500U

/** 总览面板刷新周期（ms）：文本按秒级变化就够看；改小只会把 CPU 耗在重绘上。 */
#define LVGL_PANEL_TIMER_MS 1000U

/* ============================ 静态状态 ============================ */


/**
 * @brief  按可用 SRAM 计算每帧刷新行带数
 *
 * @retval 行带数（>= 1）
 */
static uint32_t Lvgl_BandsPerFrame(void)
{
    uint32_t bands;

    bands = ((uint32_t)LV_PORT_DISP_VER_RES + (uint32_t)LV_PORT_DISP_BUF_LINES - 1U)
            / (uint32_t)LV_PORT_DISP_BUF_LINES;

    return (bands == 0U) ? 1U : bands;
}

/* ============================ 观察量 ============================ */

TaskHandle_t g_app_lvgl_task          = NULL;   /**< LVGL 任务句柄，NULL = 未创建 */
BaseType_t   g_app_lvgl_create_ret    = pdFAIL; /**< xTaskCreate 返回值，pdPASS = 成功 */
uint16_t     g_app_lvgl_lcd_id        = 0U;     /**< 识别到的面板控制器 ID（0 = 未识别） */
uint16_t     g_app_lvgl_width         = 0U;     /**< 屏幕宽度（像素） */
uint16_t     g_app_lvgl_height        = 0U;     /**< 屏幕高度（像素） */
uint8_t      g_app_lvgl_ok            = 0U;     /**< 1 = LVGL 初始化成功且任务已跑起来 */
volatile uint32_t g_app_lvgl_flush_count   = 0U; /**< 刷屏回调累计次数（按缓冲块计） */
volatile uint32_t g_app_lvgl_fps           = 0U;   /**< 累计平均帧率（flush 次数 / 每帧 8 个缓冲块折算）：自初始化以来的平均，非 1 s 窗口 */
volatile uint32_t g_app_lvgl_flush_per_s   = 0U;   /**< 每秒 flush 次数（缓冲块数，非帧数） */

/* 统计与面板对象的私有状态：帧率采样基准与电机 PI 面板标签 */
static uint32_t   s_perf_last_tick  = 0U;    /**< 上次采样时的系统滴答 */
static uint32_t   s_perf_last_flush = 0U;    /**< 上次采样时的 flush 计数 */
static uint32_t   s_perf_ms_total   = 0U;    /**< 帧率统计窗口内的毫秒累加 */
static lv_obj_t  *s_ui_panel        = NULL;  /**< 兼容旧引用：指向第 0 行标签 */

/** 面板拆成的行数：0=B/C 电机，1=Wi-Fi/IP，2=GNSS，3=DHT/IMU，4=DHT 诊断。 */
#define LVGL_UI_LINES            5U

/** 单行像素高度（Montserrat 14 行距 18 px）。 */
#define LVGL_UI_LINE_H           18

static lv_obj_t  *s_ui_line[LVGL_UI_LINES];              /**< 每行一个 label */
static char       s_ui_line_txt[LVGL_UI_LINES][160];     /**< 各行上次显示的文本 */

/* ============================ 私有函数声明 ============================ */

static uint8_t Lvgl_IdSupported(uint16_t id);
static void    Lvgl_UiCreate(void);
static void    Lvgl_UiTimerCb(lv_timer_t *timer);
static void    Lvgl_PanelTimerCb(lv_timer_t *timer);
static void    App_LvglTask(void *pv_parameters);

/* ============================ 屏幕 ID ============================ */

/**
  * @brief  判断面板 ID 是否被 LVGL 移植层支持。
  *  
  * @param[in] id  面板控制器 ID
  *   
  * @retval 1 = 支持；0 = 不支持
  */
static uint8_t Lvgl_IdSupported(uint16_t id)
{
    switch (id)
    {
        case 0x9341U:   /* ILI9341 */
        case 0x7789U:   /* ST7789（0x04 读回 0x8552 后映射） */
        case 0x5310U:   /* NT35310 */
        case 0x7796U:   /* ST7796 */
        case 0x5510U:   /* NT35510 */
        case 0x9806U:   /* ILI9806 */
        case 0x1963U:   /* SSD1963 */
            return 1U;
        default:
            return 0U;
    }
}

/* ============================ 最小 UI ============================ */


/**
  * @brief  统计定时器：只采样帧率与 flush 速率，不操作任何界面对象。
  *  
  * @param[in] timer  LVGL 传入的定时器对象
  *   
  */
static void Lvgl_UiTimerCb(lv_timer_t *timer)
{
    (void)timer;

    /* 刷新率：两次定时之间 flush 回调的次数折算到每秒（缓冲块数，不是帧数） */
    {
        uint32_t now_tick = (uint32_t)xTaskGetTickCount();
        uint32_t elapsed  = now_tick - s_perf_last_tick;
        uint32_t flushes  = g_lv_port_disp_flush_count - s_perf_last_flush;

        if (elapsed >= 1U)
        {
            g_app_lvgl_flush_per_s = (flushes * 1000U) / elapsed;
        }
        s_perf_last_tick  = now_tick;
        g_app_lvgl_flush_count = g_lv_port_disp_flush_count;   /* 镜像到本层观察量 */
        s_perf_last_flush      = g_lv_port_disp_flush_count;

        /* 帧率：LV_USE_PERF_MONITOR=0 时 lv_refr_get_fps_avg() 不参与编译（头里也没有
         * 声明，直接调用会导致 L6218E 未定义符号），改为按「flush 次数 / 每帧缓冲块数」
         * 折算累计平均帧率，口径与原来一致：自初始化以来的平均，不是 1 s 窗口。 */
        s_perf_ms_total += elapsed;
        if (s_perf_ms_total >= 1000U)
        {
            uint32_t frames = g_lv_port_disp_flush_count / Lvgl_BandsPerFrame();

            g_app_lvgl_fps  = (frames * 1000U) / s_perf_ms_total;
            s_perf_ms_total = 0U;
        }
    }
}

/* ============================ 电机 PI 面板 ============================ */

/**
 * @brief  把十分之一单位的整数格式化为带一位小数的文本
 *
 * @param[out]     dst  输出缓冲
 * @param[in]     size  缓冲容量
 * @param[in]     x10  放大 10 倍的整数
 *
 */
static void Lvgl_FmtTenth(char *dst, uint32_t size, int32_t x10)
{
    int32_t a = (x10 < 0) ? -x10 : x10;

    (void)snprintf(dst, size, "%s%ld.%ld", (x10 < 0) ? "-" : "", (long)(a / 10), (long)(a % 10));
}

/**
  * @brief  把微度坐标格式化成 "度.五位小数"（LVGL 的 printf 不保证支持 %f）。
  * @param[out] dst   输出缓冲
  * @param[in] size  容量
  * @param[in] udeg  微度（已经带符号）
  */
static void Lvgl_FmtUdeg(char *dst, uint32_t size, int32_t udeg)
{
    int32_t a = (udeg < 0) ? -udeg : udeg;

    (void)snprintf(dst, size, "%s%ld.%05ld",
                   (udeg < 0) ? "-" : "", (long)(a / 1000000L), (long)(a % 1000000L));
}

/**
  * @brief  把微度 double 转成 int32 微度（四舍五入，与遥测上报口径一致）。
  * @param[in] deg  十进制度
  * @retval 微度
  */
static int32_t Lvgl_DegToUdeg(double deg)
{
    return (deg >= 0.0) ? (int32_t)((deg * 1000000.0) + 0.5)
                        : (int32_t)((deg * 1000000.0) - 0.5);
}

/**
  * @brief  更新面板的一行：文本与上次相同就直接返回，不触发任何重绘
  *
  * @param[in] idx 行号（0..LVGL_UI_LINES-1）
  * @param[in] txt 新文本
  *
  */
static void Lvgl_SetLine(uint8_t idx, const char *txt)
{
    if ((idx >= LVGL_UI_LINES) || (s_ui_line[idx] == NULL) || (txt == NULL))
    {
        return;
    }
    if (strcmp(s_ui_line_txt[idx], txt) == 0)
    {
        return;
    }
    (void)strncpy(s_ui_line_txt[idx], txt, sizeof(s_ui_line_txt[0]) - 1U);
    s_ui_line_txt[idx][sizeof(s_ui_line_txt[0]) - 1U] = '\0';
    lv_label_set_text(s_ui_line[idx], s_ui_line_txt[idx]);
}

/**
  * @brief  总览面板定时器：只读各模块任务的快照，不碰硬件、不做控制。
  *
  *   显示：B/C 两路目标与实际转速、占空比、故障；Wi-Fi/MQTT 状态与 IP；
  *         DHT11 温湿度（遥测任务每 5 s 采样一次，这里只读缓存）；
  *         GNSS 定位质量、卫星数、HDOP、经纬度、海拔与地速；IMU 欧拉角。
  *   所有数据都是"读快照"，屏幕慢一拍不会影响闭环与时序。
  *
  * @param[in] timer  LVGL 传入的定时器对象
  *
  */
static void Lvgl_PanelTimerCb(lv_timer_t *timer)
{
    App_Net_Snapshot_t  net;
    App_Gnss_Snapshot_t gps;
    App_Imu_Snapshot_t  imu;
    int16_t             t_x10 = 0;
    uint16_t            h_x10 = 0;
    uint8_t             dht_ok = 0U;
    char                t_mot[64];
    char                t_net[64];
    char                t_gps[128];
    char                t_env[64];
    char                t_diag[96];
    char                b_tgt[12];
    char                b_act[12];
    char                c_tgt[12];
    char                c_act[12];
    char                lat[20];
    char                lon[20];
    char                alt[12];
    char                spd[12];
    char                dht_t[12];
    char                dht_h[12];
    char                imu_txt[48];
    const char         *net_txt;
    DHT11_Stats_t       ds;
    uint8_t             dht_task_on = 0U;
    App_MotorCtrl_Snapshot_t mot;
    uint8_t             mot_ok = 0U;

    (void)timer;

    if (s_ui_line[0] == NULL)
    {
        return;
    }

    /* ---- 电机两路：整块读电机任务发布的一致快照（T026-R05），
     *      不在屏幕里逐个读全局量，避免 B/C 拼出跨拍组合 ---- */
    mot_ok = App_MotorCtrl_GetSnapshot(&mot);
    if (mot_ok == 0U)
    {
        mot.b_target_rpm = 0;
        mot.b_rpm_x10 = 0;
        mot.b_duty = 0;
        mot.c_target_rpm = 0;
        mot.c_rpm_x10 = 0;
        mot.c_duty = 0;
    }

    Lvgl_FmtTenth(b_tgt, sizeof(b_tgt), (int32_t)mot.b_target_rpm * 10);
    Lvgl_FmtTenth(b_act, sizeof(b_act), (int32_t)mot.b_rpm_x10);
    Lvgl_FmtTenth(c_tgt, sizeof(c_tgt), (int32_t)mot.c_target_rpm * 10);
    Lvgl_FmtTenth(c_act, sizeof(c_act), (int32_t)mot.c_rpm_x10);

    /* ---- Wi-Fi / MQTT ---- */
    App_Net_GetSnapshot(&net);
    if (net.mqtt_ok != 0U)
    {
        net_txt = "WIFI OK  MQTT OK";
    }
    else if (net.wifi_ok != 0U)
    {
        net_txt = "WIFI OK  MQTT DOWN";
    }
    else
    {
        net_txt = "WIFI DOWN";
    }

    /* ---- DHT11：遥测任务每 5 s 采一次，这里只读缓存，不占单总线 ---- */
#if (APP_TIMING_TEST_ENABLE == 14)
    {
        App_Dht_Sample_t dh;                 /* 阶段14：直接读 DHT 单独任务的快照 */
        if (App_Dht_GetLatest(&dh) != 0U)
        {
            dht_ok = 1U;
            t_x10  = dh.t_x10;
            h_x10  = dh.h_x10;
        }
    }
#else
    App_Telemetry_GetEnv(&t_x10, &h_x10, &dht_ok);
#endif
    if (dht_ok != 0U)
    {
        Lvgl_FmtTenth(dht_t, sizeof(dht_t), (int32_t)t_x10);
        Lvgl_FmtTenth(dht_h, sizeof(dht_h), (int32_t)h_x10);
    }
    else
    {
        (void)snprintf(dht_t, sizeof(dht_t), "--");
        (void)snprintf(dht_h, sizeof(dht_h), "--");
    }

    /* ---- DHT11 诊断：显示了吗、为什么没成（只读统计副本） ---- */
    DHT11_GetStats(&ds);

    /* 采集任务是否建起来：阶段 14 用独立 DHT 任务，正常业务用遥测的 DHT 任务 */
#if (APP_TIMING_TEST_ENABLE == 14)
    dht_task_on = (g_app_dht_task != NULL) ? 1U : 0U;
#else
    dht_task_on = (g_app_telemetry_dht_task != NULL) ? 1U : 0U;
#endif

    /* ---- GNSS ---- */
    /* App_Gnss_Snapshot_t 把解析快照包在 gnss 成员里（外层还有 online/uart/parse 统计），
     * 时间戳由 app_Gnss 自己取 tick，所以这里只传一个参数。 */
    App_Gnss_GetSnapshot(&gps);
    Lvgl_FmtUdeg(lat, sizeof(lat), Lvgl_DegToUdeg(gps.gnss.latitude_deg));
    Lvgl_FmtUdeg(lon, sizeof(lon), Lvgl_DegToUdeg(gps.gnss.longitude_deg));
    Lvgl_FmtTenth(alt, sizeof(alt), (int32_t)(gps.gnss.altitude_m * 10.0f));
    Lvgl_FmtTenth(spd, sizeof(spd), (int32_t)(gps.gnss.speed_mps * 10.0f));

    /* ---- IMU 欧拉角（无有效帧时显示 --） ---- */
    App_Imu_GetSnapshot(&imu);
    if ((imu.online != 0U) && (imu.has_frame != 0U) &&
        ((imu.frame.valid_mask & IMU_F_EULER) != 0U))
    {
        (void)snprintf(imu_txt, sizeof(imu_txt), "IMU %d %d %d",
                       (int)(imu.frame.euler[0] + ((imu.frame.euler[0] >= 0.0f) ? 0.5f : -0.5f)),
                       (int)(imu.frame.euler[1] + ((imu.frame.euler[1] >= 0.0f) ? 0.5f : -0.5f)),
                       (int)(imu.frame.euler[2] + ((imu.frame.euler[2] >= 0.0f) ? 0.5f : -0.5f)));
    }
    else
    {
        (void)snprintf(imu_txt, sizeof(imu_txt), "IMU --");
    }

    /* 逐行组串：内容没变的行不 set，屏幕上就只重绘真正变了的那几行 */
    (void)snprintf(t_mot, sizeof(t_mot), "B %s/%s rpm P%d\nC %s/%s rpm P%d",
                   b_tgt, b_act, (int)mot.b_duty,
                   c_tgt, c_act, (int)mot.c_duty);

    (void)snprintf(t_net, sizeof(t_net), "%s\nIP %lu.%lu.%lu.%lu",
                   net_txt,
                   (unsigned long)((net.ip >> 0) & 0xFFU),
                   (unsigned long)((net.ip >> 8) & 0xFFU),
                   (unsigned long)((net.ip >> 16) & 0xFFU),
                   (unsigned long)((net.ip >> 24) & 0xFFU));

    (void)snprintf(t_gps, sizeof(t_gps), "%s  sat %u  hdop %s\n%s,%s\nalt %sm  %sm/s",
                   (gps.gnss.fix_valid != 0U) ? "GPS FIX" : "GPS NOFIX",
                   (unsigned)gps.gnss.satellites,
                   (gps.gnss.hdop_valid != 0U) ? "ok" : "--",
                   (gps.gnss.fix_valid != 0U) ? lat : "--",
                   (gps.gnss.fix_valid != 0U) ? lon : "--",
                   (gps.gnss.altitude_valid != 0U) ? alt : "--",
                   (gps.gnss.speed_valid != 0U) ? spd : "--");

    (void)snprintf(t_env, sizeof(t_env), "DHT %sC %s%%\n%s", dht_t, dht_h, imu_txt);

    (void)snprintf(t_diag, sizeof(t_diag),
                   "DHT ok%lu er%lu st%u E%u/%u K%uus W%lums A%luus T%u P%u",
                   (unsigned long)ds.ok_count,
                   (unsigned long)ds.error_count,
                   (unsigned int)ds.last_status,
                   (unsigned int)ds.fall_count,
                   (unsigned int)ds.rise_count,
                   (unsigned int)ds.ack_low_us,
                   (unsigned long)(ds.start_low_us / 1000U),
                   (unsigned long)ds.ack_delay_us,
                   (unsigned int)dht_task_on,
                   (unsigned int)ds.tim_per_us);

    Lvgl_SetLine(0U, t_mot);
    Lvgl_SetLine(1U, t_net);
    Lvgl_SetLine(2U, t_gps);
    Lvgl_SetLine(3U, t_env);
    Lvgl_SetLine(4U, t_diag);
}

/**
  * @brief  创建界面：电机参数面板；T024 阶段 2（APP_TIMING_TEST_ENABLE >= 2）再加
 *         进度条与统计标签，其余元素一律不建。
  *  
  *   
  */
static void Lvgl_UiCreate(void)
{
    lv_obj_t *scr = lv_scr_act();

    /* 屏幕底色与文字颜色 */
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x0B1220U), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_text_color(scr, lv_color_hex(0xE6F1FFU), LV_PART_MAIN);
    lv_obj_set_style_text_font(scr, LVGL_UI_FONT, LV_PART_MAIN);

    /* 总览面板拆成 5 行独立 label：刷新时只重绘变化的那几行 */
    {
        static const uint8_t k_lines_of[5] = { 2U, 2U, 3U, 2U, 1U };
        uint16_t             y = 10U;
        uint8_t              i;

        for (i = 0U; i < LVGL_UI_LINES; i++)
        {
            s_ui_line[i] = lv_label_create(scr);
            lv_obj_set_style_text_color(s_ui_line[i], lv_color_hex(0x2FD4A0U), LV_PART_MAIN);
            lv_obj_align(s_ui_line[i], LV_ALIGN_TOP_LEFT, 8, (lv_coord_t)y);
            s_ui_line_txt[i][0] = '\0';
            y = (uint16_t)(y + ((uint16_t)k_lines_of[i] * LVGL_UI_LINE_H) + 4U);
        }
        s_ui_panel = s_ui_line[0];       /* 兼容旧引用 */
    }

#if (APP_TIMING_TEST_ENABLE >= 2)
    /* 阶段 2：进度条 + 统计信息。屏高 320：电机面板占上部，统计贴左下，进度条贴底。 */
    s_ui_test_info = lv_label_create(scr);
#if (APP_TIMING_TEST_ENABLE == 3)
    lv_label_set_text(s_ui_test_info, "PF9 toggles 0\nIRQ period 0-0 us\nfps 0  flush/s 0");
#else
    lv_label_set_text(s_ui_test_info, "PF9 toggles 0\nperiod 10 ms target\nfps 0  flush/s 0");
#endif
    lv_obj_set_style_text_color(s_ui_test_info, lv_color_hex(0xFFC24BU), LV_PART_MAIN);
    lv_obj_align(s_ui_test_info, LV_ALIGN_BOTTOM_LEFT, 14, -42);

    s_ui_test_bar = lv_bar_create(scr);
    lv_obj_set_size(s_ui_test_bar, 200, 14);
    lv_bar_set_range(s_ui_test_bar, 0, 100);
    lv_bar_set_value(s_ui_test_bar, 0, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(s_ui_test_bar, lv_color_hex(0x1B2A41U), LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_ui_test_bar, lv_color_hex(0x2FD4A0U), LV_PART_INDICATOR);
    lv_obj_align(s_ui_test_bar, LV_ALIGN_BOTTOM_MID, 0, -16);

    lv_timer_create(Lvgl_TestPanelCb, 50U, NULL);   /* 20 Hz：进度条每拍 +2%，2.5 s 一圈 */
#endif

    lv_timer_create(Lvgl_UiTimerCb, LVGL_UI_TIMER_MS, NULL);
    lv_timer_create(Lvgl_PanelTimerCb, LVGL_PANEL_TIMER_MS, NULL);

    /* 先填一次内容再刷首帧，避免启动瞬间留白 */
    Lvgl_PanelTimerCb(NULL);
    lv_refr_now(NULL);
}

#if (APP_TIMING_TEST_ENABLE >= 2)
/**
  * @brief  隔离测试面板定时器（T024 阶段 2）：推进度条 + 刷统计文字。
  *
  *   只读写观察量与 LVGL 控件，不参与任何控制逻辑：
  *   进度条 20 Hz 走 2%；文字每 10 拍（500 ms）刷一次，避免高频重绘把测量变成"测自己"。
  *
  * @param[in] timer  LVGL 传入的定时器对象，未使用
  *
  */
static void Lvgl_TestPanelCb(lv_timer_t *timer)
{
    char     line[96];
    uint32_t toggles;

    (void)timer;

    s_test_bar_v = (uint16_t)((s_test_bar_v + 2U) % 102U);
    if (s_test_bar_v > 100U)
    {
        s_test_bar_v = 0U;
    }
    if (s_ui_test_bar != NULL)
    {
        lv_bar_set_value(s_ui_test_bar, (int32_t)s_test_bar_v, LV_ANIM_OFF);
    }

    s_test_panel_tick++;
    if ((s_test_panel_tick % 10U) != 0U)
    {
        return;
    }

    toggles = (uint32_t)g_app_led_red_count;
#if (APP_TIMING_TEST_ENABLE == 3)
    /* 阶段 3：第二行显示中断实测周期的最小/最大值（µs），标称 10000。
     * max 仍为 0 说明中断一次都没进（定时器没起或 NVIC 没开）。 */
    (void)snprintf(line, sizeof(line), "PF9 toggles %lu\nIRQ %lu-%lu us\nfps %lu  flush/s %lu",
                   (unsigned long)toggles,
                   (unsigned long)g_app_led_irq_period_min_us,
                   (unsigned long)g_app_led_irq_period_max_us,
                   (unsigned long)g_app_lvgl_fps,
                   (unsigned long)g_app_lvgl_flush_per_s);
#else
    (void)snprintf(line, sizeof(line), "PF9 toggles %lu\nperiod 10 ms target\nfps %lu  flush/s %lu",
                   (unsigned long)toggles,
                   (unsigned long)g_app_lvgl_fps,
                   (unsigned long)g_app_lvgl_flush_per_s);
#endif
    if (s_ui_test_info != NULL)
    {
        lv_label_set_text(s_ui_test_info, line);
    }
}
#endif

/* ============================ 初始化与任务 ============================ */

/**
  * @brief  在调度器启动前初始化 DWT、LCD、LVGL 与电机面板，失败时置 g_app_lvgl_ok = 0。
  *  
  *   
  */
void App_Lvgl_Init(void)
{
    /* 1) 时基：LCD 驱动的 50ms/5ms 等待依赖 DWT */
    if (Dwt_IsReady() == 0U)
    {
        Dwt_Init();
    }
    if (Dwt_IsReady() == 0U)
    {
        g_app_lvgl_ok = 0U;
        LVGL_LOG("lvgl: dwt not ready, lvgl disabled\r\n");
        return;
    }

    /* 2) 屏幕：读 ID、跑初始化序列、清屏（内部会 lcd_display_dir(0) + 清白） */
    lcd_init();
    g_app_lvgl_lcd_id = lcddev.id;

    if (Lvgl_IdSupported(lcddev.id) == 0U)
    {
        g_app_lvgl_ok = 0U;
        LCD_BL(0);                                  /* 未识别就关背光，不留白屏 */
        LVGL_LOG("lvgl: unknown lcd id 0x%04X, lvgl disabled\r\n", (unsigned)lcddev.id);
        return;
    }

    /* 3) 方向与分辨率：固定竖屏 240x320，与缓冲宽度一致 */
    lcd_display_dir(0);
    if ((lcddev.width != (uint16_t)LV_PORT_DISP_HOR_RES) || (lcddev.height != (uint16_t)LV_PORT_DISP_VER_RES))
    {
        g_app_lvgl_ok = 0U;
        LVGL_LOG("lvgl: unsupported resolution %ux%u, lvgl disabled\r\n",
               (unsigned)lcddev.width, (unsigned)lcddev.height);
        return;
    }
    g_app_lvgl_width  = lcddev.width;
    g_app_lvgl_height = lcddev.height;

    /* 4) LVGL 内核与显示驱动 */
    lv_init();
    lv_port_disp_init();
    if (lv_disp_get_default() == NULL)
    {
        g_app_lvgl_ok = 0U;
        LVGL_LOG("lvgl: display register failed\r\n");
        return;
    }

    /* 5) 最小 UI */
    Lvgl_UiCreate();
    g_app_lvgl_ok = 1U;

    LVGL_LOG("lvgl: ready, lcd id 0x%04X, %ux%u, buf %u lines, task %u Hz\r\n",
           (unsigned)g_app_lvgl_lcd_id,
           (unsigned)g_app_lvgl_width,
           (unsigned)g_app_lvgl_height,
           (unsigned)LV_PORT_DISP_BUF_LINES,
           (unsigned)(1000U / APP_LVGL_TASK_PERIOD_MS));
}

/** @brief GUI 任务：只做 lv_timer_handler + 让出 CPU。 */
/**
  * @brief  LVGL 任务：按固定周期调用定时器处理并让出 CPU。
  *  
  * @param[in] pv_parameters  FreeRTOS 传入的任务参数，未使用
  *   
  * @retval 无（任务不返回）
  */
static void App_LvglTask(void *pv_parameters)
{
    TickType_t last_wake;
    uint32_t   last_panel;

    (void)pv_parameters;

    last_wake  = xTaskGetTickCount();
    last_panel = lv_tick_get();

    for (;;)
    {
        App_Wdg_CheckIn(APP_WDG_ID_LVGL);

        /* 未就绪时只空转：不碰 LVGL，也不刷屏 */
        if (g_app_lvgl_ok != 0U)
        {
            (void)lv_timer_handler();

            /* 兜底刷新：面板原本只靠 lv_timer，lv_tick 时基异常时可能长期不到期，
               界面就会停在 Lvgl_UiCreate 画的首帧上。这里按 lv_tick_elaps 直接补刷一次。 */
            if (lv_tick_elaps(last_panel) >= LVGL_PANEL_TIMER_MS)
            {
                last_panel = lv_tick_get();
                Lvgl_PanelTimerCb(NULL);
                Lvgl_UiTimerCb(NULL);
            }
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_LVGL_TASK_PERIOD_MS));
    }
}

/**
 * @brief  创建 GUI 任务。
 * @retval pdPASS 成功；其它值为 xTaskCreate 返回码
 */
BaseType_t App_Lvgl_Create(void)
{
    BaseType_t ret;

    ret = xTaskCreate(App_LvglTask,
                      APP_LVGL_TASK_NAME,
                      (configSTACK_DEPTH_TYPE)APP_LVGL_TASK_STACK_WORDS,
                      NULL,
                      (UBaseType_t)APP_LVGL_TASK_PRIORITY,
                      &g_app_lvgl_task);

    g_app_lvgl_create_ret = ret;
    return ret;
}

#endif /* APP_LVGL_ENABLE */

/**
  ******************************************************************************
  * @file    app_Boot.h
  * @brief   APP 侧 Boot 协作接口（T027/V1）
  * @author  DSH
  * @date    2026-12-08
  *
  * 与 Boot 的约定（本轮实现只做“读取”，写入方向待 APP 配套后启用）：
  *   - Boot 在安装完成后写 INSTALLED 并置 VERIFY_ON_BOOT，随后跳转；
  *   - APP 启动时调用 App_Boot_Init() 读出当前元数据（只读，几毫秒，不碰外设），
  *     便于串口/遥测核对“这次跑的是哪一版、长度多少”；
  *   - APP 稳定运行后调用 App_Boot_NotifyHealthy()，由 Iap_Meta_MarkHealthy() 把
  *     记录翻成“已确认健康”。boot_try 计数（Iap_Meta_MarkBootTry）同理待启用，
  *     本轮 APP_BOOT_HEALTH_ENABLE = 0，两个写入方向都不会碰 S4。
  *
  * 不启用写入的原因：healthy/boot_try 需要“启动失败的自动回落”策略配套（试用次数、
  * 连续失败阈值），而本轮没有旧版本备份，语义先冻结在元数据里，等 APP 侧策略确定后
  * 再打开宏，避免现在写进半套逻辑。
  ******************************************************************************
  */

#ifndef __APP_BOOT_H
#define __APP_BOOT_H

#include <stdint.h>

/** @brief healthy / boot_try 写入开关：0 = 只读元数据（本轮定稿），1 = APP 上报健康 */
#define APP_BOOT_HEALTH_ENABLE    0

/**
  * @brief  读取 Boot 留下的元数据，缓存到模块内（只读，不改 Flash）
  * @retval 无
  * @note   必须由 App_Init() 在调度器启动前调用；不打印日志（此时日志层可能未就绪）
  */
void App_Boot_Init(void);

/**
  * @brief  当前元数据的状态名（"IDLE"/"INSTALLED"/"MAINT" 等），无记录时 "NONE"
  * @retval 常量字符串
  */
const char *App_Boot_StateName(void);

/**
  * @brief  当前元数据记录的镜像长度
  * @retval 字节数，无记录时为 0
  */
uint32_t App_Boot_ImageLen(void);

/**
  * @brief  上报“本次启动健康”（预留接口，受 APP_BOOT_HEALTH_ENABLE 控制）
  * @retval 无
  * @note   约定调用点：遥测首帧上报成功之后（证明网络、传感器、调度器都活着），
  *         而不是 App_Init() 里——那时还没证明运行稳定。本轮宏为 0，调用即为空操作。
  */
void App_Boot_NotifyHealthy(void);

#endif /* __APP_BOOT_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

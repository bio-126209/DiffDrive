/**
  ******************************************************************************
  * @file    app_Boot.c
  * @brief   APP 侧 Boot 协作接口实现（T027/V1）
  * @author  DSH
  * @date    2026-12-08
  *
  * 只做两件事：启动时把 Boot 写的元数据读进模块内的缓存；提供 healthy 上报入口。
  * 不初始化任何外设、不打印日志、不改 Flash（写入方向受 APP_BOOT_HEALTH_ENABLE 控制）。
  ******************************************************************************
  */

#include "app_Boot.h"
#include "Iap_Meta.h"

/** @brief 最近一次读到的元数据快照；s_meta_valid = 0 时其余字段无意义 */
static Iap_Meta_Record_t s_meta;
static uint8_t           s_meta_valid = 0U;

void App_Boot_Init(void)
{
    if (Iap_Meta_Load(&s_meta) == IAP_META_OK)
    {
        s_meta_valid = 1U;
    }
    else
    {
        s_meta_valid = 0U;
    }
}

/**
 * @brief  返回 Boot 记录的安装状态名
 *
 * @retval 常量字符串（不分配内存）
 */

const char *App_Boot_StateName(void)
{
    if (s_meta_valid == 0U)
    {
        return "NONE";
    }
    return Iap_Meta_StateName(s_meta.state);
}

/**
 * @brief  返回 Boot 记录的运行镜像长度
 *
 * @retval 字节数；元数据无效时为 0
 */

uint32_t App_Boot_ImageLen(void)
{
    if (s_meta_valid == 0U)
    {
        return 0U;
    }
    return s_meta.image_len;
}

/**
 * @brief  向 Boot 提交 healthy 握手（当前为预留接口）
 *
 * @retval 无
 * @note   元数据重写会擦除扇区，须在确认系统已稳定后调用；APP 与 Boot 配套完成前不启用。
 */

void App_Boot_NotifyHealthy(void)
{
#if (APP_BOOT_HEALTH_ENABLE != 0)
    /* APP 已稳定运行：把最新记录标成“已确认健康”，供后续 boot_try 策略使用 */
    Iap_Meta_MarkHealthy();
#endif
}

/************************ (C) COPYRIGHT *****END OF FILE****/

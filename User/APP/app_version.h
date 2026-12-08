/**
  ******************************************************************************
  * @file    app_version.h
  * @brief   T013/V1：APP 版本标识（P1 跳转验证与后续 OTA 版本比对的最小依据）
  * @author  DSH
  * @date    2026-12-08
  *
  * 改固件版本时只改这里，串口一次输出的版本行与后续元数据上报都以它为准，
  * 避免同一版本号散落在多个 .c 里。字符串保持定长可见，便于串口与 PC 工具比对。
  ******************************************************************************
  */

#ifndef __APP_VERSION_H
#define __APP_VERSION_H

#define APP_FW_NAME       "APP"
#define APP_FW_VERSION    "v1.0"
#define APP_FW_STAGE      "T013/P1 boot-jump check"

#endif /* __APP_VERSION_H */

/************************ (C) COPYRIGHT *****END OF FILE****/

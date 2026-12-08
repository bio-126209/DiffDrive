/**
  ******************************************************************************
  * @file    main.c
  * @brief   FreeRTOS 应用入口（双灯任务 + 可选的 LVGL 界面任务 / TFTLCD 自检任务 / 四键电机测试任务）
  * @author  DSH
  * @date    2026-12-08
  *
  * 上电/复位后的执行顺序（联调 4.1 第 E.3 条；外设初始化收拢到 APP -> app_Bsp）：
  *   1) NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4)
  *        4 位抢占 / 0 位子优先级。必须在任何 NVIC_Init 之前设置：SPL 的
  *        NVIC_Init 用 AIRCR.PRIGROUP 反算移位量，复位值 PRIGROUP=0 会让
  *        库内 tmppre=253 并做越界左移（T008-R01 已核）。FreeRTOS 的
  *        xPortStartScheduler() 也按 4 位实现优先级断言该分组，两者一致。
  *        留在 main 而不放 BSP：它是内核级公共前提（FreeRTOS 与后续外设中断），
  *        不是某个板载外设的私有初始化。
  *   2) App_Init()  （User/APP/APP.c 编排 -> app_Bsp.c 的 App_Bsp_Init）
  *        B/C 两路电机建立停机状态（共享 STBY 低、PG6/PG7 与 PC10/PC11 低、
  *        两路 CCR=0；T017/V2 起 APP_BSP_MOTOR_ENABLE=0，只钉安全电平、不开 TIM9）；
  *        Led1_Init() 红灯 PF9、Led2_Init() 绿灯 PF10，返回时两灯都灭。
  *        （T024/V1 隔离测试：APP_TIMING_TEST_ENABLE=1 时 App_Init() 到 App_Bsp_Init()
  *         为止——不打印版本、不初始化 LVGL/屏自检/IMU/网络/遥测，USART1 也不使能）
  *        随后打印版本/VTOR，再按 APP_LVGL_ENABLE 初始化并绘制 LVGL 首屏（T018）；
  *        若把 APP_LVGL_ENABLE 置 0，则由 APP_LCD_TEST_ENABLE 接管 FSMC 屏自检（两者互斥）。
  *   3) App_CreateTasks()   经 app_Led 创建红 500 ms / 绿 200 ms 两个任务；
  *        （隔离测试时只建一个：PF9 每 10 ms 翻转一次的任务，优先级 1，vTaskDelayUntil 定拍）
  *        APP_LVGL_ENABLE=1 时经 app_Lvgl 创建 GUI 任务（优先级 2、1024 字栈，
  *        每 5 ms 调一次 lv_timer_handler）；APP_LCD_TEST_ENABLE=1 时另建屏自检任务（优先级 1）；
  *        电机测试轮（APP_BSP_MOTOR_ENABLE=1）才另经 app_MotorCtrl 创建 10 ms 扫码任务；
  *        全部 pdPASS 才继续，失败时 APP 已全板关断并记录故障码。
  *   4) vTaskStartScheduler()   启动调度器，此后不再返回。
  *
  * 时基归属（联调 4.1 第 D 段）：
  *   SysTick 已整套交给 FreeRTOS 端口（FreeRTOSConfig.h 把 xPortSysTickHandler
  *   直接映射为 SysTick_Handler），周期等待一律用 vTaskDelayUntil/pdMS_TO_TICKS，
  *   不再调用 SysTick_Init()/delay_init()/delay_ms()，也不再有裸机 SysTick_ISR
  *   参与节拍（stm32f4xx_it.c 中的三异常定义已注释保留）。
  *   Drivers/SYSTEM/delay 下的 SysTick/Dwt 驱动仍在工程内但本入口不初始化：
  *   需要微秒级忙等时可单独调用 Dwt_Init()（DWT 与内核节拍无关），
  *   SysTick_DelayMs/Us 与 delay_get_ms() 依赖被 RTOS 接管的 SysTick，
  *   在 RTOS 入口下不得使用，后续如需延时统一改用 vTaskDelay/pdMS_TO_TICKS。
  *
  * 本批不包含（后续任务）：GNSS 接收任务化、Uart5 重新启用、LVGL 输入设备（触摸）、
  * 中文字库、外部 SRAM、MPU 任务隔离、编码器采集与闭环控制。Uart5.c/Usart1.c 等模块
  * 仍登记在工程内，但本入口不调用其初始化，UART5 接收中断保持关闭。
  * 按键：T015/V1 起由 app_MotorCtrl 直接用 Key0/1/2/KeyUp 的即时读接口，
  * 不调用旧 Scan（那套带 DWT 忙等消抖，留给非 RTOS 场景）。
  ******************************************************************************
  */

#include "main.h"

#include "APP.h"

#include "FreeRTOS.h"
#include "task.h"

/**
  * @brief  程序入口：设置中断分组、初始化板级与外设、创建任务并启动调度器。
  *  
  * @param  无
  *   
  * @retval 不返回（调度器接管后若返回则停在故障停机）
  */
int main(void)
{
    BaseType_t create_ret;  /* App_CreateTasks() 的返回值：pdPASS 才启动调度器，否则原地停机 */

    /* 1) 全局中断分组：4 位抢占 / 0 位子优先级，全工程只在此处设置一次。
     *    留在 main 而不放 APP/BSP：它是内核级公共前提（FreeRTOS 与后续外设中断），
     *    必须在任何 NVIC_Init 之前生效。 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

    /* 2) 应用层初始化：APP.c 编排 -> app_Bsp.c 的 App_Bsp_Init()
     *      Motor_Init/Motor_SafeOff -> 共享 STBY 低、两路方向脚与 PWM 脚低、CCR=0（电机停机）
     *      Key0/1/2/KeyUp_Init -> 仅电机测试轮（APP_BSP_MOTOR_ENABLE=1）配置四键输入
     *      App_Lvgl_Init()     -> APP_LVGL_ENABLE=1 时配 FSMC/GPIO、读屏 ID、lv_init 并画首屏（T018）
     *      App_LcdTest_Init()  -> 仅当 APP_LVGL_ENABLE=0 且 APP_LCD_TEST_ENABLE=1 时做屏自检（T017/V2）
     *      Led1_Init()   -> DS0 红灯 PF9，返回时熄灭
     *      Led2_Init()   -> DS1 绿灯 PF10，返回时熄灭
     *    蓝 PWR 由板级电源电路驱动，不受软件控制。 */
    App_Init();

    /* 3) 创建全部应用任务（red 500 ms / green 200 ms；电机测试轮另加四键任务）：
     *    APP.c 汇总各 app_xxx 的创建结果，全 pdPASS 才返回 pdPASS；
     *    APP_LVGL_ENABLE=1 时另加 LVGL 任务、APP_LCD_TEST_ENABLE=1 时另加屏自检任务，
     *    任一创建失败同样走全板关断。 */
    create_ret = App_CreateTasks();
    if (create_ret != pdPASS)
    {
        /* 创建失败：故障码与返回码已记录、全板已关断（g_app_fault / g_app_led_*_create_ret）。
         * 不启动调度器，停在这里便于 Watch 与调试器观察（无任务运行）。 */
        for (;;)
        {
        }
    }

    /* 4) 启动调度器；正常情况下不返回。 */
    vTaskStartScheduler();

    /* 走到这里说明调度器启动失败（例如堆不足，此时已触发 malloc 失败钩子）。 */
    App_SchedulerExited();
}

/************************ (C) COPYRIGHT *****END OF FILE****/

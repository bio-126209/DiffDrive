;*******************************************************************************
;* @file    boot_jump.s
;* @brief   T013/V1 P1：Boot 到 APP 的独立汇编跳板（AC5 / armasm）
;*
;* 为什么必须放在汇编里：
;*   MSP 一旦改成 APP 的栈顶，Boot 的 C 栈就不再可用，任何普通 C 表达式
;*   （局部变量、函数调用、printf）都可能踩到 APP 还没初始化的栈区。
;*   本跳板在改 MSP 之后只做寄存器操作，最后直接 BX 到 APP 的 Reset_Handler。
;*
;* 契约：
;*   R0 = APP 初始 MSP（已由 C 侧校验：8 字节对齐、落在主 SRAM）
;*   R1 = APP Reset_Handler（含 Thumb 位；已由 C 侧校验：落在 APP 分区）
;*
;* 同时清掉 Boot 阶段可能遗留的中断屏蔽：
;*   BASEPRI = 0、PRIMASK = 0（CPSIE I）、FAULTMASK = 0（CPSIE F）。
;*   NVIC 使能/pending 已由 C 侧 Boot_PrepareJump() 全部清除，所以放开屏蔽后
;*   在 BX 之前不会有任何 Boot 的中断被取走。
;*******************************************************************************

        AREA    |.text|, CODE, READONLY, ALIGN=3
        THUMB
        PRESERVE8

        EXPORT  Boot_JumpToApp
        ALIGN

;-------------------------------------------------------------------------------
; @brief  切栈并跳转到 APP 的 Reset_Handler
; @param  R0 = APP 初始 MSP（C 侧已校验：8 字节对齐、落在主 SRAM）
; @param  R1 = APP Reset_Handler（C 侧已校验：带 Thumb 位、落在 APP 分区）
; @retval 不返回
; @note   MSR MSP 之后不得再出现任何普通 C 栈操作；本跳板只做寄存器操作，
;         并在 BX 之前清掉 Boot 阶段可能遗留的 BASEPRI / PRIMASK / FAULTMASK。
;-------------------------------------------------------------------------------
Boot_JumpToApp
        MSR     MSP, R0            ; 切到 APP 栈顶，此后不得再使用 Boot 的 C 栈
        DSB
        ISB
        MOVS    R2, #0
        MSR     BASEPRI, R2        ; 清 BASEPRI
        CPSIE   I                  ; 清 PRIMASK
        CPSIE   F                  ; 清 FAULTMASK
        BX      R1                 ; 转 APP Reset_Handler（不复返）
        ALIGN

        END

;************************ (C) COPYRIGHT *****END OF FILE************************

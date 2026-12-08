/**
  ******************************************************************************
  * @file    Motor.c
  * @brief   D24A B/C 双路开环电机驱动（TIM9_CH1/CH2 双路 10 kHz PWM + 共享 STBY）
  * @author  DSH
  * @date    2026-12-08
  *
  * 硬件依据：Agent/PROJECT.md D.5.12（T014/V1）；T020/V1 起逻辑路名由 A/D 改为 B/C，
  *     引脚、定时器与时基完全不变，只把 D24A 侧通道接到 B/C（改接表见联调 AR.2）。
  *     PE5 / P8.5  -> PWMB / J4.4   TIM9_CH1，AF3，10 kHz 硬件 PWM（B 路）
  *     PE6 / P8.8  -> PWMC / J6.3   TIM9_CH2，AF3，10 kHz 硬件 PWM（C 路）
  *     PG6 / P9.34 -> BIN1 / J4.8   B 方向 1
  *     PG7 / P9.33 -> BIN2 / J4.6   B 方向 2
  *     PC10 / P9.23-> CIN1 / J6.7   C 方向 1
  *     PC11 / P9.22-> CIN2 / J6.5   C 方向 2
  *     PD7 / P9.13 -> STBY / J4.2   两路共用驱动使能，低 = 待机（高阻滑行）
  *     B/C 仅为驱动板通道名，左右轮对应与正方向需上板实测校准。
  *
  * 时基：SYSCLK=168 MHz，APB2 预分频 /2，APB2 定时器时钟 = 168 MHz。
  *     PSC = 167 -> 1 MHz；ARR = 99 -> 计数 100 个时钟，两路同为 10 kHz。
  *     PWM1 + 高有效：CCR=0 -> 0%（恒低），CCR=100(>ARR) -> 100%（恒高），
  *     因此 CCRx 直接等于占空比百分数，0 与 100 都是硬件边界值。
  *
  * 共享资源只在这里管理
  * ----
  *     TIM9 时基、STBY、以及「是否已初始化 / 是否已使能」两个全局标志都由本文件
  *     持有。B/C 两路各自只有自己的方向脚与 CCR，单路操作从不改另一路，也从不
  *     改 STBY——避免旧单路 MotorC_SetDuty（历史文件，未加入工程）那种「每次设置
  *     都先拉低 STBY」把另一路一起停掉的耦合。
  *
  * 生效时机
  * ----
  *     运行期只写 CCRx（预装载开）与方向 GPIO：新占空比在下一个更新事件（UEV）
  *     进入活动寄存器，延迟 ≤1 个 PWM 周期（100 us），两路互不干扰。运行期不再
  *     调用 TIM_TimeBaseInit / TIM_Cmd，也不手动 TIM_GenerateEvent，因此不会复位
  *     计数器、不会打断另一路、不会跳过一个周期的脉冲。
  *
  * 换向
  * ----
  *     单路必须先经 0 再反向：上一次非零值的符号与新值相反时拒绝并保留原输出
  *     （MOTOR_ST_REVERSE）。停止 = CCR 0 + 该路方向脚全低；此时不碰 STBY，
  *     另一路继续按自己的占空比运行。
  ******************************************************************************
  */

#include "Motor.h"

#include "stm32f4xx.h"

/* ---------------------------------------------------------------------------
 * 引脚、定时器与电气参数（唯一出现端口/脚号的地方）
 * ------------------------------------------------------------------------- */
#define MOTOR_PWM_PORT          GPIOE
#define MOTOR_PWM_CLK           RCC_AHB1Periph_GPIOE
#define MOTOR_B_PWM_PIN         GPIO_Pin_5
#define MOTOR_B_PWM_PINSRC      GPIO_PinSource5
#define MOTOR_C_PWM_PIN         GPIO_Pin_6
#define MOTOR_C_PWM_PINSRC      GPIO_PinSource6
#define MOTOR_PWM_AF            GPIO_AF_TIM9

#define MOTOR_B_DIR_PORT        GPIOG
#define MOTOR_B_DIR_CLK         RCC_AHB1Periph_GPIOG
#define MOTOR_B_IN1_PIN         GPIO_Pin_6
#define MOTOR_B_IN2_PIN         GPIO_Pin_7

#define MOTOR_C_DIR_PORT        GPIOC
#define MOTOR_C_DIR_CLK         RCC_AHB1Periph_GPIOC
#define MOTOR_C_IN1_PIN         GPIO_Pin_10
#define MOTOR_C_IN2_PIN         GPIO_Pin_11

#define MOTOR_STBY_PORT         GPIOD
#define MOTOR_STBY_PIN          GPIO_Pin_7
#define MOTOR_STBY_CLK          RCC_AHB1Periph_GPIOD

#define MOTOR_TIM               TIM9
#define MOTOR_TIM_CLK           RCC_APB2Periph_TIM9
#define MOTOR_PSC               (168U - 1U)     /* 168 MHz / 168 = 1 MHz */
#define MOTOR_ARR               (100U - 1U)     /* 1 MHz / 100 = 10 kHz */

#define MOTOR_DUTY_MAX          100             /* CCR 上限，同时也是 100% 的边界值 */

/* 两路通道编号：只在本文件内部用于选择寄存器与缓存，不对外暴露 */
#define MOTOR_CH_B              0U
#define MOTOR_CH_C              1U

/* ---------------------------------------------------------------------------
 * 文件内私有状态
 * ------------------------------------------------------------------------- */
static int16_t s_motor_b_duty = 0;      /* B 路最近一次生效的有符号占空比（%） */
static int16_t s_motor_c_duty = 0;      /* C 路最近一次生效的有符号占空比（%） */

/* TIM9/PWM 是否已由 Motor_Init() 配好；为 0 时不写任何定时器寄存器
 * （Motor_SafeOff() 之后就是这种状态：只为把控制脚钉在安全电平）。 */
static uint8_t s_motor_pwm_ready = 0U;

/* 共享 STBY 是否已被显式拉高：0 时非零占空比被拒绝，本模块不自动使能 */
static uint8_t s_motor_enabled = 0U;

/* ---------------------------------------------------------------------------
 * 私有工具：方向、使能、比较值（每个只动自己那一份）
 * ------------------------------------------------------------------------- */

/* 方向：正转 = IN1 高 / IN2 低；反转相反。物理前进方向待架空确认。 */
/**
  * @brief  按方向设置某一路的 IN1/IN2 电平组合。
  *  
  * @param  port  该路方向引脚所在端口
  * @param  in1_pin  IN1 引脚号
  * @param  in2_pin  IN2 引脚号
  * @param  forward  1 = 正转，0 = 反转
  *   
  * @retval 无
  */
static void Motor_ApplyDirection(GPIO_TypeDef *port, uint16_t in1_pin,
                                 uint16_t in2_pin, uint8_t forward)
{
    if (forward != 0U)
    {
        GPIO_SetBits(port, in1_pin);
        GPIO_ResetBits(port, in2_pin);
    }
    else
    {
        GPIO_ResetBits(port, in1_pin);
        GPIO_SetBits(port, in2_pin);
    }
}

/* 该路两个方向脚都拉低（停止态）；只动本路的两个脚 */
/**
  * @brief  把某一路的 IN1/IN2 同时拉低，进入停止（惰行）状态。
  *  
  * @param  port  该路方向引脚所在端口
  * @param  in1_pin  IN1 引脚号
  * @param  in2_pin  IN2 引脚号
  *   
  * @retval 无
  */
static void Motor_ClearDirection(GPIO_TypeDef *port, uint16_t in1_pin, uint16_t in2_pin)
{
    GPIO_ResetBits(port, in1_pin);
    GPIO_ResetBits(port, in2_pin);
}

/* 共享使能：STBY 高 = 使能，低 = 待机高阻 */
/**
  * @brief  控制驱动芯片的 STBY 引脚，决定功率级是否工作。
  *  
  * @param  enable  1 = 退出待机，0 = 进入待机
  *   
  * @retval 无
  */
static void Motor_SetStandby(uint8_t enable)
{
    if (enable != 0U)
    {
        GPIO_SetBits(MOTOR_STBY_PORT, MOTOR_STBY_PIN);
    }
    else
    {
        GPIO_ResetBits(MOTOR_STBY_PORT, MOTOR_STBY_PIN);
    }
}

/* 只写本路的 CCR（预装载寄存器，下一个 UEV 生效） */
/**
  * @brief  直接写某一路 PWM 通道的比较值。
  *  
  * @param  channel  PWM 通道号（对应 TIM 通道）
  * @param  compare  比较值，范围由自动重装值决定
  *   
  * @retval 无
  */
static void Motor_SetCompare(uint8_t channel, uint16_t compare)
{
    if (channel == MOTOR_CH_B)
    {
        TIM_SetCompare1(MOTOR_TIM, compare);
    }
    else
    {
        TIM_SetCompare2(MOTOR_TIM, compare);
    }
}

/* ---------------------------------------------------------------------------
 * 单路核心：限幅 -> 状态检查 -> 写方向 -> 写 CCR
 *   只改本路的方向脚、CCR 与占空比缓存；不碰 STBY、不碰另一路、不重配 TIM9。
 * ------------------------------------------------------------------------- */
/**
  * @brief  把带符号占空比换算成方向与比较值并下发到某一路。
  *  
  * @param  channel  PWM 通道号
  * @param  duty_percent  带符号占空比，正负表示方向，0 表示停止
  *   
  * @retval MOTOR_OK 表示已下发；其它值表示未初始化或参数越界
  */
static Motor_Status_t Motor_SetChannelDuty(uint8_t channel, int16_t duty_percent)
{
    int16_t        duty = duty_percent;  /* 限幅前的工作副本 */
    int16_t       *state;                /* 本路的占空比缓存 */
    GPIO_TypeDef  *dir_port;             /* 本路方向脚所在端口 */
    uint16_t       in1_pin;
    uint16_t       in2_pin;
    uint16_t       magnitude;

    if (channel == MOTOR_CH_B)
    {
        state    = &s_motor_b_duty;
        dir_port = MOTOR_B_DIR_PORT;
        in1_pin  = MOTOR_B_IN1_PIN;
        in2_pin  = MOTOR_B_IN2_PIN;
    }
    else
    {
        state    = &s_motor_c_duty;
        dir_port = MOTOR_C_DIR_PORT;
        in1_pin  = MOTOR_C_IN1_PIN;
        in2_pin  = MOTOR_C_IN2_PIN;
    }

    /* 先夹限再取绝对值，避免 INT16_MIN 取反溢出 */
    if (duty > (int16_t)MOTOR_DUTY_MAX)
    {
        duty = (int16_t)MOTOR_DUTY_MAX;
    }
    else if (duty < (int16_t)(-MOTOR_DUTY_MAX))
    {
        duty = (int16_t)(-MOTOR_DUTY_MAX);
    }

    /* 停止：只清本路。未初始化时不动寄存器（SafeOff 已把脚钉在低电平）。 */
    if (duty == 0)
    {
        *state = 0;

        if (s_motor_pwm_ready != 0U)
        {
            Motor_SetCompare(channel, 0U);
            Motor_ClearDirection(dir_port, in1_pin, in2_pin);
        }
        return MOTOR_ST_OK;
    }

    /* 非零输出：必须已配置且已显式使能，本模块不自动拉高 STBY */
    if (s_motor_pwm_ready == 0U)
    {
        return MOTOR_ST_NOT_READY;
    }
    if (s_motor_enabled == 0U)
    {
        return MOTOR_ST_DISABLED;
    }

    /* 未经过零的反向直接拒绝：保留原方向与原 CCR */
    if ((*state != 0) && ((duty > 0) != (*state > 0)))
    {
        return MOTOR_ST_REVERSE;
    }

    *state    = duty;
    magnitude = (uint16_t)((duty > 0) ? duty : (int16_t)(-duty));

    /* 先定方向再给占空比：方向脚在 CCR 生效前已稳定，不会用旧方向跑新占空比 */
    Motor_ApplyDirection(dir_port, in1_pin, in2_pin, (uint8_t)(duty > 0));
    Motor_SetCompare(channel, magnitude);

    return MOTOR_ST_OK;
}

/* ---------------------------------------------------------------------------
 * 公开接口：共享资源
 * ------------------------------------------------------------------------- */

/**
  * @brief  初始化方向、STBY 与 PWM 定时器，进入待机且输出为 0 的安全状态。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Motor_Init(void)
{
    GPIO_InitTypeDef        gpio;  /* STBY / 四个方向脚 / 两路 PWM 逐个改 Pin 后复用 */
    TIM_TimeBaseInitTypeDef tb;    /* TIM9 时基：PSC/ARR 决定两路共同的 10 kHz */
    TIM_OCInitTypeDef       oc;    /* 输出比较：PWM1、高有效、初始占空比 0 */

    /* 1) 端口与 TIM9 时钟（重复使能无副作用，不复位端口） */
    RCC_AHB1PeriphClockCmd(MOTOR_STBY_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(MOTOR_B_DIR_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(MOTOR_C_DIR_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(MOTOR_PWM_CLK, ENABLE);
    RCC_APB2PeriphClockCmd(MOTOR_TIM_CLK, ENABLE);

    /* 2) 先让 STBY 输出低（待机），避免配置过程中驱动被使能 */
    GPIO_ResetBits(MOTOR_STBY_PORT, MOTOR_STBY_PIN);
    gpio.GPIO_Pin   = MOTOR_STBY_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MOTOR_STBY_PORT, &gpio);

    /* 3) 四个方向脚先清零再配成输出 */
    GPIO_ResetBits(MOTOR_B_DIR_PORT, MOTOR_B_IN1_PIN | MOTOR_B_IN2_PIN);
    gpio.GPIO_Pin = MOTOR_B_IN1_PIN | MOTOR_B_IN2_PIN;
    GPIO_Init(MOTOR_B_DIR_PORT, &gpio);

    GPIO_ResetBits(MOTOR_C_DIR_PORT, MOTOR_C_IN1_PIN | MOTOR_C_IN2_PIN);
    gpio.GPIO_Pin = MOTOR_C_IN1_PIN | MOTOR_C_IN2_PIN;
    GPIO_Init(MOTOR_C_DIR_PORT, &gpio);

    /* 4) PE5/PE6 复用为 TIM9_CH1/CH2（AF3，100 MHz） */
    gpio.GPIO_Pin   = MOTOR_B_PWM_PIN | MOTOR_C_PWM_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    gpio.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_Init(MOTOR_PWM_PORT, &gpio);
    GPIO_PinAFConfig(MOTOR_PWM_PORT, MOTOR_B_PWM_PINSRC, MOTOR_PWM_AF);
    GPIO_PinAFConfig(MOTOR_PWM_PORT, MOTOR_C_PWM_PINSRC, MOTOR_PWM_AF);

    /* 5) TIM9 时基：两路同频 10 kHz，占空比由各自 CCR 给百分数 */
    TIM_TimeBaseStructInit(&tb);
    tb.TIM_Prescaler         = MOTOR_PSC;
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_Period            = MOTOR_ARR;
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(MOTOR_TIM, &tb);

    /* 6) 两路都是 PWM1、高有效、初始 0% */
    TIM_OCStructInit(&oc);
    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse       = 0;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OC1Init(MOTOR_TIM, &oc);
    TIM_OC2Init(MOTOR_TIM, &oc);

    /* 7) 两路各自预装载（互不干扰）+ ARR 预装载；初始化的一次 Update 只用于把
     *    PSC/ARR 与 CCR=0 从预装载提交到活动寄存器，运行期不再发更新事件。 */
    TIM_OC1PreloadConfig(MOTOR_TIM, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(MOTOR_TIM, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(MOTOR_TIM, ENABLE);
    TIM_GenerateEvent(MOTOR_TIM, TIM_EventSource_Update);

    /* 8) 计数器运行，但 STBY 仍低、两路 CCR=0：两脚恒低，电机不转 */
    TIM_Cmd(MOTOR_TIM, ENABLE);

    /* 9) 状态：未使能、占空比全 0 */
    s_motor_b_duty    = 0;
    s_motor_c_duty    = 0;
    s_motor_pwm_ready = 1U;
    s_motor_enabled   = 0U;
}

/**
  * @brief  安全关断：两路占空比清零并进入待机，可在初始化前后调用。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Motor_SafeOff(void)
{
    GPIO_InitTypeDef gpio;  /* 安全停机用的引脚配置结构：全部推挽输出、无上下拉、50 MHz */

    /* TIM9 若在运行，先停计数器；此时时钟一定已使能（由 Motor_Init 打开） */
    if (s_motor_pwm_ready != 0U)
    {
        TIM_Cmd(MOTOR_TIM, DISABLE);
    }

    /* 只开 GPIO 时钟，不开 TIM9：本函数不产生任何 PWM */
    RCC_AHB1PeriphClockCmd(MOTOR_STBY_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(MOTOR_B_DIR_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(MOTOR_C_DIR_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(MOTOR_PWM_CLK, ENABLE);

    /* 先写安全电平，再配成推挽输出：STBY 低，四个方向脚低，两路 PWM 脚低 */
    GPIO_ResetBits(MOTOR_STBY_PORT, MOTOR_STBY_PIN);
    GPIO_ResetBits(MOTOR_B_DIR_PORT, MOTOR_B_IN1_PIN | MOTOR_B_IN2_PIN);
    GPIO_ResetBits(MOTOR_C_DIR_PORT, MOTOR_C_IN1_PIN | MOTOR_C_IN2_PIN);
    GPIO_ResetBits(MOTOR_PWM_PORT, MOTOR_B_PWM_PIN | MOTOR_C_PWM_PIN);

    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;

    gpio.GPIO_Pin = MOTOR_STBY_PIN;
    GPIO_Init(MOTOR_STBY_PORT, &gpio);

    gpio.GPIO_Pin = MOTOR_B_IN1_PIN | MOTOR_B_IN2_PIN;
    GPIO_Init(MOTOR_B_DIR_PORT, &gpio);

    gpio.GPIO_Pin = MOTOR_C_IN1_PIN | MOTOR_C_IN2_PIN;
    GPIO_Init(MOTOR_C_DIR_PORT, &gpio);

    /* PE5/PE6 不做 AF 复用、不接 TIM9：保持普通输出低，等于把两路 PWM 输入钉死为 0 */
    gpio.GPIO_Pin = MOTOR_B_PWM_PIN | MOTOR_C_PWM_PIN;
    GPIO_Init(MOTOR_PWM_PORT, &gpio);

    s_motor_b_duty    = 0;
    s_motor_c_duty    = 0;
    s_motor_pwm_ready = 0U;
    s_motor_enabled   = 0U;
}

/**
  * @brief  退出待机并允许输出，仅在初始化完成后生效。
  *  
  * @param  无
  *   
  * @retval 1 = 已使能；0 = 未初始化或使能失败
  */
uint8_t Motor_Enable(void)
{
    if (s_motor_pwm_ready == 0U)
    {
        return 0U;              /* 未初始化：拒绝使能，STBY 保持低 */
    }

    Motor_SetStandby(1U);
    s_motor_enabled = 1U;
    return 1U;
}

/**
  * @brief  进入待机并清零两路输出。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Motor_Disable(void)
{
    s_motor_enabled = 0U;
    Motor_SetStandby(0U);

    if (s_motor_pwm_ready != 0U)
    {
        Motor_SetCompare(MOTOR_CH_B, 0U);
        Motor_SetCompare(MOTOR_CH_C, 0U);
        Motor_ClearDirection(MOTOR_B_DIR_PORT, MOTOR_B_IN1_PIN, MOTOR_B_IN2_PIN);
        Motor_ClearDirection(MOTOR_C_DIR_PORT, MOTOR_C_IN1_PIN, MOTOR_C_IN2_PIN);
    }

    s_motor_b_duty = 0;
    s_motor_c_duty = 0;
}

/**
  * @brief  两路同时停止并清零输出，保留使能状态不变。
  *  
  * @param  无
  *   
  * @retval 无
  */
void Motor_AllOff(void)
{
    if (s_motor_pwm_ready == 0U)
    {
        Motor_SafeOff();        /* 未初始化：把引脚重新钉在安全电平并保持未就绪 */
        return;
    }

    Motor_Disable();
}

/**
  * @brief  查询电机模块是否已完成初始化。
  *  
  * @param  无
  *   
  * @retval 1 = 已初始化；0 = 未初始化
  */
uint8_t Motor_IsReady(void)
{
    return s_motor_pwm_ready;
}

/**
  * @brief  查询功率级当前是否处于使能状态。
  *  
  * @param  无
  *   
  * @retval 1 = 已使能；0 = 待机
  */
uint8_t Motor_IsEnabled(void)
{
    return s_motor_enabled;
}

/* ---------------------------------------------------------------------------
 * 公开接口：A / D 单路
 * ------------------------------------------------------------------------- */

/**
  * @brief  设置 B 路带符号占空比（正负表示方向）。
  *  
  * @param  duty_percent  带符号占空比，范围由实现限幅
  *   
  * @retval MOTOR_OK 表示已下发；其它值表示未初始化或参数越界
  */
Motor_Status_t MotorB_SetDuty(int16_t duty_percent)
{
    return Motor_SetChannelDuty(MOTOR_CH_B, duty_percent);
}

/**
  * @brief  停止 B 路输出。
  *  
  * @param  无
  *   
  * @retval MOTOR_OK 表示已停止；其它值表示未初始化
  */
Motor_Status_t MotorB_Stop(void)
{
    return Motor_SetChannelDuty(MOTOR_CH_B, 0);
}

/**
  * @brief  读取 B 路上一次下发的带符号占空比。
  *  
  * @param  无
  *   
  * @retval 带符号占空比，未初始化时为 0
  */
int16_t MotorB_GetDuty(void)
{
    return s_motor_b_duty;
}

/**
  * @brief  设置 C 路带符号占空比（正负表示方向）。
  *  
  * @param  duty_percent  带符号占空比，范围由实现限幅
  *   
  * @retval MOTOR_OK 表示已下发；其它值表示未初始化或参数越界
  */
Motor_Status_t MotorC_SetDuty(int16_t duty_percent)
{
    return Motor_SetChannelDuty(MOTOR_CH_C, duty_percent);
}

/**
  * @brief  停止 C 路输出。
  *  
  * @param  无
  *   
  * @retval MOTOR_OK 表示已停止；其它值表示未初始化
  */
Motor_Status_t MotorC_Stop(void)
{
    return Motor_SetChannelDuty(MOTOR_CH_C, 0);
}

/**
  * @brief  读取 C 路上一次下发的带符号占空比。
  *  
  * @param  无
  *   
  * @retval 带符号占空比，未初始化时为 0
  */
int16_t MotorC_GetDuty(void)
{
    return s_motor_c_duty;
}

/************************ (C) COPYRIGHT *****END OF FILE****/

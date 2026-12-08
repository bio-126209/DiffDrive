/**
 ****************************************************************************************************
 * @file        lcd.c
 * @author      正点原子团队(ALIENTEK)
 * @version     V1.1
 * @date        2023-05-29
 * @brief       2.8寸/3.5寸/4.3寸/7寸 TFTLCD(MCU屏) 驱动代码
 *              支持驱动IC型号包括:ILI9341/NT35310/NT35510/SSD1963/ST7789/ST7796/ILI9806等
 *
 * @license     Copyright (c) 2020-2032, 广州市星翼电子科技有限公司
 *
 * @note        本文件移植自正点原子「实验13 TFTLCD（MCU屏）实验」HAL 版
 *              （Drivers/BSP/LCD/lcd.c，V1.1 2023-05-29），T017/V2 适配：
 *              1) HAL 库的 SRAM 引脚/总线初始化 → 标准库 GPIO_Init +
 *                 GPIO_PinAFConfig + FSMC_NORSRAMInit/FSMC_NORSRAMCmd；
 *              2) delay_ms → Dwt_DelayMs（本工程 DWT 微秒级延时）；
 *              3) 去掉驱动内 printf（改由 app_LcdTest 报告 ID）；
 *              4) 不移植初始化末尾的写时序提速，保持保守读写时序；
 *              5) 引脚、FSMC 地址、读 ID 流程与各 IC 初始化序列均与原例程一致。
 *              lcd_ex.c 仍通过 include 方式并入本文件，工程里只登记 lcd.c。
 ****************************************************************************************************
 * @attention
 *
 * 实验平台:正点原子 探索者 F407开发板
 * 在线视频:www.yuanzige.com
 * 技术论坛:www.openedv.com
 * 公司网址:www.alientek.com
 * 购买地址:openedv.taobao.com
 *
 * 修改说明
 * V1.0 20211016
 * 第一次发布
 * V1.1 20230529
 * 1，新增对ST7796和ILI9806 IC支持
 * 2，简化部分代码，避免长判定
 ****************************************************************************************************
 */

#include <stdlib.h>
#include "lcd.h"
#include "lcdfont.h"
#include "Dwt.h"


/* lcd_ex.c存放各个LCD驱动IC的寄存器初始化部分代码,以简化lcd.c,该.c文件
 * 不直接加入到工程里面,只有lcd.c会用到,所以通过include的形式添加.(不要在
 * 其他文件再包含该.c文件!!否则会报错!)
 */
#include "lcd_ex.c"


/* LCD的画笔颜色和背景色 */
uint32_t g_point_color = 0xF800;    /**< 画笔（前景）颜色，RGB565，默认红色 */
uint32_t g_back_color  = 0xFFFF;    /**< 背景色，RGB565，默认白色，非叠加绘制时使用 */

/* 管理LCD重要参数 */
_lcd_dev lcddev;                    /**< 屏幕参数：驱动 IC id、宽高、扫描方向、GRAM/坐标命令字 */

/**
 * @brief 向 LCD 数据口写入 16 位数据。
 *
 * @param[in] data 待写入的数据，取值 0x0000~0xFFFF
 * @note 函数内自赋值用于阻止 -O2 优化掉首次写操作；调用前须先写寄存器号。
 */
void lcd_wr_data(volatile uint16_t data)
{
    data = data;            /* 使用-O2优化的时候,必须插入的延时 */
    LCD->LCD_RAM = data;
}

/**
 * @brief 向 LCD 写入寄存器编号（命令）。
 *
 * @param[in] regno 寄存器编号/命令字，取值 0x0000~0xFFFF
 * @note 函数内自赋值用于阻止 -O2 优化；写完后通常紧跟 lcd_wr_data 写参数。
 */
void lcd_wr_regno(volatile uint16_t regno)
{
    regno = regno;          /* 使用-O2优化的时候,必须插入的延时 */
    LCD->LCD_REG = regno;   /* 写入要写的寄存器序号 */
}

/**
 * @brief 一次性写寄存器编号及其参数。
 *
 * @param[in] regno 寄存器编号/命令字，取值 0x0000~0xFFFF
 * @param[in] data  写入该寄存器的数据，取值 0x0000~0xFFFF
 * @note 等价于先 lcd_wr_regno 再 lcd_wr_data，省去一次函数调用。
 */
void lcd_write_reg(uint16_t regno, uint16_t data)
{
    LCD->LCD_REG = regno;   /* 写入要写的寄存器序号 */
    LCD->LCD_RAM = data;    /* 写入数据 */
}

/**
 * @brief 空循环延时，用于补齐时序敏感处的读写间隔。
 *
 * @param[in] i 循环次数，0 表示不延时；本文件只用 2
 * @note 延时时长随主频与优化等级变化，不可当作精确计时使用。
 */
static void lcd_opt_delay(uint32_t i)
{
    while (i--); /* 使用AC6时空循环可能被优化,可使用while(1) __asm volatile(""); */
}

/**
 * @brief 从 LCD 数据口读回 16 位数据。
 *
 * @return 读到的 16 位数据，取值 0x0000~0xFFFF
 * @note 读前插入 2 次空循环等待总线；读 GRAM 时首次结果为假读。
 */
static uint16_t lcd_rd_data(void)
{
    volatile uint16_t ram;  /* 防止被优化 */
    lcd_opt_delay(2);
    ram = LCD->LCD_RAM;
    return ram;
}

/**
 * @brief 发送写 GRAM 命令，准备连续写显存。
 *
 * @note 命令字取自 lcddev.wramcmd，按驱动 IC 不同为 0x2C 或 0x2C00。
 */
void lcd_write_ram_prepare(void)
{
    LCD->LCD_REG = lcddev.wramcmd;
}

/**
 * @brief 读取指定坐标的像素颜色。
 *
 * @param[in] x 横坐标，0~lcddev.width-1
 * @param[in] y 纵坐标，0~lcddev.height-1
 * @return 该点颜色（RGB565 扩展为 32 位，兼容 LTDC）；坐标越界返回 0
 * @note 各 IC 读 GRAM 次数不同，函数内按 lcddev.id 分支处理。
 */
uint32_t lcd_read_point(uint16_t x, uint16_t y)
{
    uint16_t r = 0, g = 0, b = 0;

    if (x >= lcddev.width || y >= lcddev.height)
    {
        return 0;   /* 超过了范围,直接返回 */
    }

    lcd_set_cursor(x, y);       /* 设置坐标 */

    if (lcddev.id == 0x5510)
    {
        lcd_wr_regno(0x2E00);   /* 5510 发送读GRAM指令 */
    }
    else
    {
        lcd_wr_regno(0x2E);     /* 9341/5310/1963/7789/7796/9806 等发送读GRAM指令 */
    }


    r = lcd_rd_data();          /* 假读(dummy read) */

    if (lcddev.id == 0x1963)
    {
        return r;   /* 1963直接读就可以 */
    }

    r = lcd_rd_data();          /* 实际坐标颜色 */
    
    if (lcddev.id == 0x7796)    /* 7796 一次读取一个像素值 */
    {
        return r;
    }
    
    /* 9341/5310/5510/7789/9806要分2次读出 */
    b = lcd_rd_data();
    g = r & 0xFF;               /* 对于9341/5310/5510/7789/9806,第一次读取的是RG的值,R在前,G在后,各占8位 */
    g <<= 8;
    
    return (((r >> 11) << 11) | ((g >> 10) << 5) | (b >> 11));  /* ILI9341/NT35310/NT35510/ST7789/ILI9806需要公式转换一下 */
}

/**
 * @brief 打开 LCD 显示。
 *
 * @note 5510 用命令 0x2900，其余 IC 用 0x29。
 */
void lcd_display_on(void)
{
    if (lcddev.id == 0x5510)
    {
        lcd_wr_regno(0x2900);   /* 开启显示 */
    }
    else                        /* 9341/5310/1963/7789/7796/9806 等发送开启显示指令 */
    {
        lcd_wr_regno(0x29);     /* 开启显示 */
    }
}

/**
 * @brief 关闭 LCD 显示。
 *
 * @note 5510 用命令 0x2800，其余 IC 用 0x28；显存内容保持不变。
 */
void lcd_display_off(void)
{
    if (lcddev.id == 0x5510)
    {
        lcd_wr_regno(0x2800);   /* 关闭显示 */
    }
    else                        /* 9341/5310/1963/7789/7796/9806 等发送关闭显示指令 */
    {
        lcd_wr_regno(0x28);     /* 关闭显示 */
    }
}

/**
 * @brief 设置显存读写光标位置（对 RGB 屏无效）。
 *
 * @param[in] x 横坐标，0~lcddev.width-1
 * @param[in] y 纵坐标，0~lcddev.height-1
 * @note 1963 竖屏需镜像 x 坐标；5510 的坐标寄存器分高低字节各写一次。
 */
void lcd_set_cursor(uint16_t x, uint16_t y)
{
    if (lcddev.id == 0x1963)
    {
        if (lcddev.dir == 0)    /* 竖屏模式, x坐标需要变换 */
        {
            x = lcddev.width - 1 - x;
            lcd_wr_regno(lcddev.setxcmd);
            lcd_wr_data(0);
            lcd_wr_data(0);
            lcd_wr_data(x >> 8);
            lcd_wr_data(x & 0xFF);
        }
        else                    /* 横屏模式 */
        {
            lcd_wr_regno(lcddev.setxcmd);
            lcd_wr_data(x >> 8);
            lcd_wr_data(x & 0xFF);
            lcd_wr_data((lcddev.width - 1) >> 8);
            lcd_wr_data((lcddev.width - 1) & 0xFF);
        }

        lcd_wr_regno(lcddev.setycmd);
        lcd_wr_data(y >> 8);
        lcd_wr_data(y & 0xFF);
        lcd_wr_data((lcddev.height - 1) >> 8);
        lcd_wr_data((lcddev.height - 1) & 0xFF);

    }
    else if (lcddev.id == 0x5510)
    {
        lcd_wr_regno(lcddev.setxcmd);
        lcd_wr_data(x >> 8);
        lcd_wr_regno(lcddev.setxcmd + 1);
        lcd_wr_data(x & 0xFF);
        lcd_wr_regno(lcddev.setycmd);
        lcd_wr_data(y >> 8);
        lcd_wr_regno(lcddev.setycmd + 1);
        lcd_wr_data(y & 0xFF);
    }
    else    /* 9341/5310/7789/7796/9806 等 设置坐标 */
    {
        lcd_wr_regno(lcddev.setxcmd);
        lcd_wr_data(x >> 8);
        lcd_wr_data(x & 0xFF);
        lcd_wr_regno(lcddev.setycmd);
        lcd_wr_data(y >> 8);
        lcd_wr_data(y & 0xFF);
    }
}

/**
 * @brief 设置显存自动扫描方向（对 RGB 屏无效）。
 *
 * @param[in] dir 方向编号，0~7，取值见 lcd.h 的 L2R_U2D 等宏
 * @note 9341/5310/5510/1963/7789/7796/9806 已实测；函数内会按方向交换
 *       lcddev.width/height，后续所有绘图接口的坐标系随之改变，一般保持
 *       默认 L2R_U2D，改成其他方向可能导致显示错乱。
 */
void lcd_scan_dir(uint8_t dir)
{
    uint16_t regval = 0;
    uint16_t dirreg = 0;
    uint16_t temp;

    /* 横屏时，对1963不改变扫描方向！竖屏时1963改变方向(这里仅用于1963的特殊处理,对其他驱动IC无效) */
    if ((lcddev.dir == 1 && lcddev.id != 0x1963) || (lcddev.dir == 0 && lcddev.id == 0x1963))
    {
        switch (dir)   /* 方向转换 */
        {
            case 0:
                dir = 6;
                break;

            case 1:
                dir = 7;
                break;

            case 2:
                dir = 4;
                break;

            case 3:
                dir = 5;
                break;

            case 4:
                dir = 1;
                break;

            case 5:
                dir = 0;
                break;

            case 6:
                dir = 3;
                break;

            case 7:
                dir = 2;
                break;
        }
    }


    /* 根据扫描方式 设置 0x36/0x3600 寄存器 bit 5,6,7 位的值 */
    switch (dir)
    {
        case L2R_U2D:   /* 从左到右,从上到下 */
            regval |= (0 << 7) | (0 << 6) | (0 << 5);
            break;

        case L2R_D2U:   /* 从左到右,从下到上 */
            regval |= (1 << 7) | (0 << 6) | (0 << 5);
            break;

        case R2L_U2D:   /* 从右到左,从上到下 */
            regval |= (0 << 7) | (1 << 6) | (0 << 5);
            break;

        case R2L_D2U:   /* 从右到左,从下到上 */
            regval |= (1 << 7) | (1 << 6) | (0 << 5);
            break;

        case U2D_L2R:   /* 从上到下,从左到右 */
            regval |= (0 << 7) | (0 << 6) | (1 << 5);
            break;

        case U2D_R2L:   /* 从上到下,从右到左 */
            regval |= (0 << 7) | (1 << 6) | (1 << 5);
            break;

        case D2U_L2R:   /* 从下到上,从左到右 */
            regval |= (1 << 7) | (0 << 6) | (1 << 5);
            break;

        case D2U_R2L:   /* 从下到上,从右到左 */
            regval |= (1 << 7) | (1 << 6) | (1 << 5);
            break;
    }

    dirreg = 0x36;  /* 对绝大部分驱动IC, 由0x36寄存器控制 */

    if (lcddev.id == 0x5510)
    {
        dirreg = 0x3600;    /* 对于5510, 和其他驱动ic的寄存器有差异 */
    }

     /* 9341 & 7789 & 7796 要设置BGR位 */
    if (lcddev.id == 0x9341 || lcddev.id == 0x7789 || lcddev.id == 0x7796)
    {
        regval |= 0x08;
    }

    lcd_write_reg(dirreg, regval);

    if (lcddev.id != 0x1963)                    /* 1963不做坐标处理 */
    {
        if (regval & 0x20)
        {
            if (lcddev.width < lcddev.height)   /* 交换X,Y */
            {
                temp = lcddev.width;
                lcddev.width = lcddev.height;
                lcddev.height = temp;
            }
        }
        else
        {
            if (lcddev.width > lcddev.height)   /* 交换X,Y */
            {
                temp = lcddev.width;
                lcddev.width = lcddev.height;
                lcddev.height = temp;
            }
        }
    }

    /* 设置显示区域(开窗)大小 */
    if (lcddev.id == 0x5510)
    {
        lcd_wr_regno(lcddev.setxcmd);
        lcd_wr_data(0);
        lcd_wr_regno(lcddev.setxcmd + 1);
        lcd_wr_data(0);
        lcd_wr_regno(lcddev.setxcmd + 2);
        lcd_wr_data((lcddev.width - 1) >> 8);
        lcd_wr_regno(lcddev.setxcmd + 3);
        lcd_wr_data((lcddev.width - 1) & 0xFF);
        lcd_wr_regno(lcddev.setycmd);
        lcd_wr_data(0);
        lcd_wr_regno(lcddev.setycmd + 1);
        lcd_wr_data(0);
        lcd_wr_regno(lcddev.setycmd + 2);
        lcd_wr_data((lcddev.height - 1) >> 8);
        lcd_wr_regno(lcddev.setycmd + 3);
        lcd_wr_data((lcddev.height - 1) & 0xFF);
    }
    else
    {
        lcd_wr_regno(lcddev.setxcmd);
        lcd_wr_data(0);
        lcd_wr_data(0);
        lcd_wr_data((lcddev.width - 1) >> 8);
        lcd_wr_data((lcddev.width - 1) & 0xFF);
        lcd_wr_regno(lcddev.setycmd);
        lcd_wr_data(0);
        lcd_wr_data(0);
        lcd_wr_data((lcddev.height - 1) >> 8);
        lcd_wr_data((lcddev.height - 1) & 0xFF);
    }
}

/**
 * @brief 在指定坐标画一个点。
 *
 * @param[in] x     横坐标，0~lcddev.width-1
 * @param[in] y     纵坐标，0~lcddev.height-1
 * @param[in] color 点的颜色，RGB565（32 位入参兼容 LTDC）
 * @note 每次调用都重设光标，连续画点开销大，整块填充请用 lcd_fill。
 */
void lcd_draw_point(uint16_t x, uint16_t y, uint32_t color)
{
    lcd_set_cursor(x, y);       /* 设置光标位置 */
    lcd_write_ram_prepare();    /* 开始写入GRAM */
    LCD->LCD_RAM = color;
}

/**
 * @brief 设置 SSD1963 背光亮度。
 *
 * @param[in] pwm 背光等级，0~100，越大越亮
 * @note 仅 1963 有效；其余 IC 背光由 LCD_BL 引脚通断控制。
 */
void lcd_ssd_backlight_set(uint8_t pwm)
{
    lcd_wr_regno(0xBE);         /* 配置PWM输出 */
    lcd_wr_data(0x05);          /* 1设置PWM频率 */
    lcd_wr_data(pwm * 2.55);    /* 2设置PWM占空比 */
    lcd_wr_data(0x01);          /* 3设置C */
    lcd_wr_data(0xFF);          /* 4设置D */
    lcd_wr_data(0x00);          /* 5设置E */
    lcd_wr_data(0x00);          /* 6设置F */
}

/**
 * @brief 设置 LCD 显示方向并刷新分辨率参数。
 *
 * @param[in] dir 显示方向，0 竖屏；1 横屏
 * @note 内部按驱动 IC 重设 wramcmd/setxcmd/setycmd 与宽高，末尾调用
 *       lcd_scan_dir 恢复默认扫描方向；切换方向后需重画整屏。
 */
void lcd_display_dir(uint8_t dir)
{
    lcddev.dir = dir;   /* 竖屏/横屏 */

    if (dir == 0)       /* 竖屏 */
    {
        lcddev.width = 240;
        lcddev.height = 320;

        if (lcddev.id == 0x5510)
        {
            lcddev.wramcmd = 0x2C00;
            lcddev.setxcmd = 0x2A00;
            lcddev.setycmd = 0x2B00;
            lcddev.width = 480;
            lcddev.height = 800;
        }
        else if (lcddev.id == 0x1963)
        {
            lcddev.wramcmd = 0x2C;  /* 设置写入GRAM的指令 */
            lcddev.setxcmd = 0x2B;  /* 设置写X坐标指令 */
            lcddev.setycmd = 0x2A;  /* 设置写Y坐标指令 */
            lcddev.width = 480;     /* 设置宽度480 */
            lcddev.height = 800;    /* 设置高度800 */
        }
        else   /* 其他IC, 包括: 9341/5310/7789/7796/9806等IC */
        {
            lcddev.wramcmd = 0x2C;
            lcddev.setxcmd = 0x2A;
            lcddev.setycmd = 0x2B;
        }

        if (lcddev.id == 0x5310 || lcddev.id == 0x7796)     /* 如果是5310/7796 则表示是 320*480分辨率 */
        {
            lcddev.width = 320;
            lcddev.height = 480;
        }
        
        if (lcddev.id == 0X9806)    /* 如果是9806 则表示是 480*800 分辨率 */
        {
            lcddev.width = 480;
            lcddev.height = 800;
        }  
    }
    else        /* 横屏 */
    {
        lcddev.width = 320;         /* 默认宽度 */
        lcddev.height = 240;        /* 默认高度 */

        if (lcddev.id == 0x5510)
        {
            lcddev.wramcmd = 0x2C00;
            lcddev.setxcmd = 0x2A00;
            lcddev.setycmd = 0x2B00;
            lcddev.width = 800;
            lcddev.height = 480;
        }
        else if (lcddev.id == 0x1963 || lcddev.id == 0x9806)
        {
            lcddev.wramcmd = 0x2C;  /* 设置写入GRAM的指令 */
            lcddev.setxcmd = 0x2A;  /* 设置写X坐标指令 */
            lcddev.setycmd = 0x2B;  /* 设置写Y坐标指令 */
            lcddev.width = 800;     /* 设置宽度800 */
            lcddev.height = 480;    /* 设置高度480 */
        }
        else   /* 其他IC, 包括:9341/5310/7789/7796等IC */
        {
            lcddev.wramcmd = 0x2C;
            lcddev.setxcmd = 0x2A;
            lcddev.setycmd = 0x2B;
        }

        if (lcddev.id == 0x5310 || lcddev.id == 0x7796)     /* 如果是5310/7796 则表示是 320*480分辨率 */
        {
            lcddev.width = 480;
            lcddev.height = 320;
        }
    }

    lcd_scan_dir(DFT_SCAN_DIR);     /* 默认扫描方向 */
}

/**
 * @brief 设置显存开窗区域，并把光标移到窗口左上角。
 *
 * @param[in] sx     窗口左上角横坐标，0~lcddev.width-1
 * @param[in] sy     窗口左上角纵坐标，0~lcddev.height-1
 * @param[in] width  窗口宽度（像素），必须大于 0
 * @param[in] height 窗口高度（像素），必须大于 0
 * @note 对 RGB 屏无效；开窗后连续写 GRAM 只在 width*height 范围内回卷。
 */
void lcd_set_window(uint16_t sx, uint16_t sy, uint16_t width, uint16_t height)
{
    uint16_t twidth, theight;
    twidth = sx + width - 1;
    theight = sy + height - 1;

   
   if (lcddev.id == 0x1963 && lcddev.dir != 1)     /* 1963竖屏特殊处理 */
    {
        sx = lcddev.width - width - sx;
        height = sy + height - 1;
        lcd_wr_regno(lcddev.setxcmd);
        lcd_wr_data(sx >> 8);
        lcd_wr_data(sx & 0xFF);
        lcd_wr_data((sx + width - 1) >> 8);
        lcd_wr_data((sx + width - 1) & 0xFF);
        lcd_wr_regno(lcddev.setycmd);
        lcd_wr_data(sy >> 8);
        lcd_wr_data(sy & 0xFF);
        lcd_wr_data(height >> 8);
        lcd_wr_data(height & 0xFF);
    }
    else if (lcddev.id == 0x5510)
    {
        lcd_wr_regno(lcddev.setxcmd);
        lcd_wr_data(sx >> 8);
        lcd_wr_regno(lcddev.setxcmd + 1);
        lcd_wr_data(sx & 0xFF);
        lcd_wr_regno(lcddev.setxcmd + 2);
        lcd_wr_data(twidth >> 8);
        lcd_wr_regno(lcddev.setxcmd + 3);
        lcd_wr_data(twidth & 0xFF);
        lcd_wr_regno(lcddev.setycmd);
        lcd_wr_data(sy >> 8);
        lcd_wr_regno(lcddev.setycmd + 1);
        lcd_wr_data(sy & 0xFF);
        lcd_wr_regno(lcddev.setycmd + 2);
        lcd_wr_data(theight >> 8);
        lcd_wr_regno(lcddev.setycmd + 3);
        lcd_wr_data(theight & 0xFF);
    }
    else    /* 9341/5310/7789/1963/7796/9806横屏 等 设置窗口 */
    {
        lcd_wr_regno(lcddev.setxcmd);
        lcd_wr_data(sx >> 8);
        lcd_wr_data(sx & 0xFF);
        lcd_wr_data(twidth >> 8);
        lcd_wr_data(twidth & 0xFF);
        lcd_wr_regno(lcddev.setycmd);
        lcd_wr_data(sy >> 8);
        lcd_wr_data(sy & 0xFF);
        lcd_wr_data(theight >> 8);
        lcd_wr_data(theight & 0xFF);
    }
}

/**
 * @brief 把一组引脚逐个配置为 FSMC 复用功能（AF12）。
 *
 * @param[in] port GPIO 端口基地址，如 GPIOD、GPIOE
 * @param[in] pins 引脚位掩码，GPIO_Pin_x 按位或，仅 bit0~bit15 有效
 * @note 标准库 GPIO_PinAFConfig 一次只接受一个 PinSource，故按位展开；
 *       只配置传入的引脚，不做整端口 DeInit，避免波及四键、电机与 LED。
 */
static void lcd_fsmc_af_config(GPIO_TypeDef *port, uint16_t pins)
{
    uint8_t i;

    for (i = 0U; i < 16U; i++)
    {
        if ((pins & (uint16_t)(1U << i)) != 0U)
        {
            GPIO_PinAFConfig(port, (uint16_t)i, GPIO_AF_FSMC);
        }
    }
}

/**
 * @brief 初始化 LCD：时钟、GPIO、FSMC 时序、读 ID 并加载对应 IC 的初始化序列。
 *
 * @note 自动识别 ILI9341/NT35310/NT35510/SSD1963/ST7789/ST7796/ILI9806，识别
 *       结果存入 lcddev.id；原 HAL 版的 SRAM 句柄初始化已改为标准外设库
 *       FSMC_NORSRAMInit + FSMC_NORSRAMCmd，时序取保守值、不做末尾提速重配。
 *       含 50 ms 上电等待，总耗时数十毫秒，只在上电阶段调用一次。
 */
void lcd_init(void)
{
    GPIO_InitTypeDef gpio_init_struct;              /* GPIO 配置（数据线/控制线/背光共用） */
    FSMC_NORSRAMInitTypeDef fsmc_init_struct;       /* FSMC Bank1 NE4 工作模式 */
    FSMC_NORSRAMTimingInitTypeDef fsmc_read_timing; /* 读时序（模式A） */
    FSMC_NORSRAMTimingInitTypeDef fsmc_write_timing;/* 写时序（模式A） */

    /* 1) 时钟：只开 LCD 自身的 GPIO 端口与 FSMC，不动其它外设时钟 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD | RCC_AHB1Periph_GPIOE |
                           RCC_AHB1Periph_GPIOF | RCC_AHB1Periph_GPIOG |
                           RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_AHB3PeriphClockCmd(RCC_AHB3Periph_FSMC, ENABLE);

    /* 2) 数据线：D0~D3=PD14/PD15/PD0/PD1，D4~D12=PE7~PE15，D13~D15=PD8/PD9/PD10 */
    gpio_init_struct.GPIO_Mode  = GPIO_Mode_AF;
    gpio_init_struct.GPIO_OType = GPIO_OType_PP;
    gpio_init_struct.GPIO_PuPd  = GPIO_PuPd_UP;
    gpio_init_struct.GPIO_Speed = GPIO_Speed_100MHz;

    gpio_init_struct.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_8 | GPIO_Pin_9 |
                                GPIO_Pin_10 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_Init(GPIOD, &gpio_init_struct);

    gpio_init_struct.GPIO_Pin = GPIO_Pin_7  | GPIO_Pin_8  | GPIO_Pin_9  | GPIO_Pin_10 |
                                GPIO_Pin_11 | GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 |
                                GPIO_Pin_15;
    GPIO_Init(GPIOE, &gpio_init_struct);

    /* 3) 控制线：CS=PG12(FSMC_NE4)、RS=PF12(FSMC_A6)、RD=PD4、WR=PD5 */
    gpio_init_struct.GPIO_Pin = LCD_CS_GPIO_PIN;
    GPIO_Init(LCD_CS_GPIO_PORT, &gpio_init_struct);

    gpio_init_struct.GPIO_Pin = LCD_RS_GPIO_PIN;
    GPIO_Init(LCD_RS_GPIO_PORT, &gpio_init_struct);

    gpio_init_struct.GPIO_Pin = LCD_WR_GPIO_PIN;
    GPIO_Init(LCD_WR_GPIO_PORT, &gpio_init_struct);

    gpio_init_struct.GPIO_Pin = LCD_RD_GPIO_PIN;
    GPIO_Init(LCD_RD_GPIO_PORT, &gpio_init_struct);

    /* 4) 背光 BL=PB15 推挽输出，先灭，初始化完成后再点亮 */
    gpio_init_struct.GPIO_Pin  = LCD_BL_GPIO_PIN;
    gpio_init_struct.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_Init(LCD_BL_GPIO_PORT, &gpio_init_struct);
    LCD_BL(0);

    /* 5) 逐个引脚写复用功能号：AF12 = FSMC */
    lcd_fsmc_af_config(GPIOD, GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_4 | GPIO_Pin_5 |
                              GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_10 | GPIO_Pin_14 | GPIO_Pin_15);
    lcd_fsmc_af_config(GPIOE, GPIO_Pin_7  | GPIO_Pin_8  | GPIO_Pin_9  | GPIO_Pin_10 |
                              GPIO_Pin_11 | GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15);
    lcd_fsmc_af_config(LCD_CS_GPIO_PORT, LCD_CS_GPIO_PIN);
    lcd_fsmc_af_config(LCD_RS_GPIO_PORT, LCD_RS_GPIO_PIN);

    /* 6) FSMC Bank1 NE4：16 位 SRAM、读写分开配置时序、模式A */
    fsmc_init_struct.FSMC_Bank                  = FSMC_Bank1_NORSRAM4;
    fsmc_init_struct.FSMC_DataAddressMux        = FSMC_DataAddressMux_Disable;
    fsmc_init_struct.FSMC_MemoryType            = FSMC_MemoryType_SRAM;
    fsmc_init_struct.FSMC_MemoryDataWidth       = FSMC_MemoryDataWidth_16b;
    fsmc_init_struct.FSMC_BurstAccessMode       = FSMC_BurstAccessMode_Disable;
    fsmc_init_struct.FSMC_AsynchronousWait      = FSMC_AsynchronousWait_Disable;
    fsmc_init_struct.FSMC_WaitSignalPolarity    = FSMC_WaitSignalPolarity_Low;
    fsmc_init_struct.FSMC_WrapMode              = FSMC_WrapMode_Disable;
    fsmc_init_struct.FSMC_WaitSignalActive      = FSMC_WaitSignalActive_BeforeWaitState;
    fsmc_init_struct.FSMC_WriteOperation        = FSMC_WriteOperation_Enable;
    fsmc_init_struct.FSMC_WaitSignal            = FSMC_WaitSignal_Disable;
    fsmc_init_struct.FSMC_ExtendedMode          = FSMC_ExtendedMode_Enable;
    fsmc_init_struct.FSMC_WriteBurst            = FSMC_WriteBurst_Disable;

    /* 读时序：ADDSET=15、DATAST=60、模式A（读速度不能太快） */
    fsmc_read_timing.FSMC_AddressSetupTime      = 0x0F;
    fsmc_read_timing.FSMC_AddressHoldTime       = 0x00;
    fsmc_read_timing.FSMC_DataSetupTime         = 60;
    fsmc_read_timing.FSMC_BusTurnAroundDuration = 0x00;
    fsmc_read_timing.FSMC_CLKDivision           = 0x00;
    fsmc_read_timing.FSMC_DataLatency           = 0x00;
    fsmc_read_timing.FSMC_AccessMode            = FSMC_AccessMode_A;

    /* 写时序：ADDSET=9、DATAST=9、模式A（写脉宽至少 50 ns） */
    fsmc_write_timing.FSMC_AddressSetupTime      = 9;
    fsmc_write_timing.FSMC_AddressHoldTime       = 0x00;
    fsmc_write_timing.FSMC_DataSetupTime         = 9;
    fsmc_write_timing.FSMC_BusTurnAroundDuration = 0x00;
    fsmc_write_timing.FSMC_CLKDivision           = 0x00;
    fsmc_write_timing.FSMC_DataLatency           = 0x00;
    fsmc_write_timing.FSMC_AccessMode            = FSMC_AccessMode_A;

    fsmc_init_struct.FSMC_ReadWriteTimingStruct = &fsmc_read_timing;
    fsmc_init_struct.FSMC_WriteTimingStruct     = &fsmc_write_timing;

    FSMC_NORSRAMInit(&fsmc_init_struct);
    FSMC_NORSRAMCmd(FSMC_Bank1_NORSRAM4, ENABLE);

    Dwt_DelayMs(50);    /* 等 LCD 供电与内部复位稳定（参考例程 50 ms） */

    /* 尝试9341 ID的读取 */
    lcd_wr_regno(0xD3);
    lcddev.id = lcd_rd_data();  /* dummy read */
    lcddev.id = lcd_rd_data();  /* 读到0x00 */
    lcddev.id = lcd_rd_data();  /* 读取93 */
    lcddev.id <<= 8;
    lcddev.id |= lcd_rd_data(); /* 读取41 */

    if (lcddev.id != 0x9341)    /* 不是 9341 , 尝试看看是不是 ST7789 */
    {
        lcd_wr_regno(0x04);
        lcddev.id = lcd_rd_data();      /* dummy read */
        lcddev.id = lcd_rd_data();      /* 读到0x85 */
        lcddev.id = lcd_rd_data();      /* 读取0x85 */
        lcddev.id <<= 8;
        lcddev.id |= lcd_rd_data();     /* 读取0x52 */
        
        if (lcddev.id == 0x8552)        /* 将8552的ID转换成7789 */
        {
            lcddev.id = 0x7789;
        }

        if (lcddev.id != 0x7789)        /* 也不是ST7789, 尝试是不是 NT35310 */
        {
            lcd_wr_regno(0xD4);
            lcddev.id = lcd_rd_data();  /* dummy read */
            lcddev.id = lcd_rd_data();  /* 读回0x01 */
            lcddev.id = lcd_rd_data();  /* 读回0x53 */
            lcddev.id <<= 8;
            lcddev.id |= lcd_rd_data(); /* 这里读回0x10 */

            if (lcddev.id != 0x5310)    /* 也不是NT35310,尝试看看是不是ST7796 */
            {
                lcd_wr_regno(0XD3);
                lcddev.id = lcd_rd_data();  /* dummy read */
                lcddev.id = lcd_rd_data();  /* 读到0X00 */
                lcddev.id = lcd_rd_data();  /* 读取0X77 */
                lcddev.id <<= 8;
                lcddev.id |= lcd_rd_data(); /* 读取0X96 */
                
                if (lcddev.id != 0x7796)    /* 也不是ST7796,尝试看看是不是NT35510 */
                {
                    /* 发送密钥（厂家提供） */
                    lcd_write_reg(0xF000, 0x0055);
                    lcd_write_reg(0xF001, 0x00AA);
                    lcd_write_reg(0xF002, 0x0052);
                    lcd_write_reg(0xF003, 0x0008);
                    lcd_write_reg(0xF004, 0x0001);
                    
                    lcd_wr_regno(0xC500);       /* 读取ID低八位 */
                    lcddev.id = lcd_rd_data();  /* 读回0x80 */
                    lcddev.id <<= 8;

                    lcd_wr_regno(0xC501);       /* 读取ID高八位 */
                    lcddev.id |= lcd_rd_data(); /* 读回0x00 */
                    
                    Dwt_DelayMs(5);                /* 等待5ms, 因为0XC501指令对1963来说就是软件复位指令, 等待5ms让1963复位完成再操作 */

                    if (lcddev.id != 0x5510)    /* 也不是NT5510,尝试看看是不是ILI9806 */
                    {
                        lcd_wr_regno(0XD3);
                        lcddev.id = lcd_rd_data();  /* dummy read */
                        lcddev.id = lcd_rd_data();  /* 读回0X00 */
                        lcddev.id = lcd_rd_data();  /* 读回0X98 */
                        lcddev.id <<= 8;
                        lcddev.id |= lcd_rd_data(); /* 读回0X06 */
                        
                        if (lcddev.id != 0x9806)    /* 也不是ILI9806,尝试看看是不是SSD1963 */
                        {
                            lcd_wr_regno(0xA1);
                            lcddev.id = lcd_rd_data();
                            lcddev.id = lcd_rd_data();  /* 读回0x57 */
                            lcddev.id <<= 8;
                            lcddev.id |= lcd_rd_data(); /* 读回0x61 */

                            if (lcddev.id == 0x5761) lcddev.id = 0x1963; /* SSD1963读回的ID是5761H,为方便区分,我们强制设置为1963 */
                        }
                    }
                }
            }
        }
    }

    /* 驱动内不再 printf：ID 由上层 app_LcdTest 通过 lcddev.id 读出后统一报告，
     * 避免驱动依赖串口初始化（原例程在这里 printf 会卡死未初始化 USART1 的工程） */
    if (lcddev.id == 0x7789)
    {
        lcd_ex_st7789_reginit();    /* 执行ST7789初始化 */
    }
    else if (lcddev.id == 0x9341)
    {
        lcd_ex_ili9341_reginit();   /* 执行ILI9341初始化 */
    }
    else if (lcddev.id == 0x5310)
    {
        lcd_ex_nt35310_reginit();   /* 执行NT35310初始化 */
    }
    else if (lcddev.id == 0x7796)
    {
        lcd_ex_st7796_reginit();    /* 执行ST7796初始化 */
    }
    else if (lcddev.id == 0x5510)
    {
        lcd_ex_nt35510_reginit();   /* 执行NT35510初始化 */
    }
    else if (lcddev.id == 0x9806)
    {
        lcd_ex_ili9806_reginit();   /* 执行ILI9806初始化 */
    }
    else if (lcddev.id == 0x1963)
    {
        lcd_ex_ssd1963_reginit();   /* 执行SSD1963初始化 */
        lcd_ssd_backlight_set(100); /* 背光设置为最亮 */
    }

    /* 参考例程在初始化完成后会按 IC 型号重配更快的写时序（3/2/1 个 HCLK），
     * 本工程按 T017/V2 要求保持上面的保守写时序，不移植该提速步骤。 */
    lcd_display_dir(0); /* 默认为竖屏 */
    LCD_BL(1);          /* 点亮背光 */
    lcd_clear(WHITE);
}

/**
 * @brief 用单色清空整个屏幕。
 *
 * @param[in] color 填充颜色，RGB565，如 WHITE、BLACK、BLUE
 * @note 逐点写 GRAM，480x800 屏约 38 万次写，耗时数十毫秒，勿在中断中调用。
 */
void lcd_clear(uint16_t color)
{
    uint32_t index = 0;
    uint32_t totalpoint = lcddev.width;

    totalpoint *= lcddev.height;    /* 得到总点数 */
    lcd_set_cursor(0x00, 0x0000);   /* 设置光标位置 */
    lcd_write_ram_prepare();        /* 开始写入GRAM */

    for (index = 0; index < totalpoint; index++)
    {
        LCD->LCD_RAM = color;
    }
}

/**
 * @brief 在矩形区域内填充单个颜色。
 *
 * @param[in] sx    矩形起始横坐标（左上角），0~lcddev.width-1
 * @param[in] sy    矩形起始纵坐标（左上角），0~lcddev.height-1
 * @param[in] ex    矩形结束横坐标（右下角），需 >= sx
 * @param[in] ey    矩形结束纵坐标（右下角），需 >= sy
 * @param[in] color 填充颜色，RGB565（32 位入参兼容 LTDC）
 * @note 区域大小为 (ex-sx+1)*(ey-sy+1)；逐行重设光标，函数内不校验越界。
 */
void lcd_fill(uint16_t sx, uint16_t sy, uint16_t ex, uint16_t ey, uint32_t color)
{
    uint16_t i, j;
    uint16_t xlen = 0;
    xlen = ex - sx + 1;

    for (i = sy; i <= ey; i++)
    {
        lcd_set_cursor(sx, i);      /* 设置光标位置 */
        lcd_write_ram_prepare();    /* 开始写入GRAM */

        for (j = 0; j < xlen; j++)
        {
            LCD->LCD_RAM = color;   /* 显示颜色 */
        }
    }
}

/**
 * @brief 在矩形区域内填充一块颜色数据。
 *
 * @param[in] sx    矩形起始横坐标（左上角），0~lcddev.width-1
 * @param[in] sy    矩形起始纵坐标（左上角），0~lcddev.height-1
 * @param[in] ex    矩形结束横坐标（右下角），需 >= sx
 * @param[in] ey    矩形结束纵坐标（右下角），需 >= sy
 * @param[in] color 颜色数组首地址，行优先排列，长度至少 (ex-sx+1)*(ey-sy+1)
 * @note 函数内不校验数组长度，调用者必须保证足够，否则越界读。
 */
void lcd_color_fill(uint16_t sx, uint16_t sy, uint16_t ex, uint16_t ey, uint16_t *color)
{
    uint16_t height, width;
    uint16_t i, j;

    width = ex - sx + 1;            /* 得到填充的宽度 */
    height = ey - sy + 1;           /* 高度 */

    for (i = 0; i < height; i++)
    {
        lcd_set_cursor(sx, sy + i); /* 设置光标位置 */
        lcd_write_ram_prepare();    /* 开始写入GRAM */

        for (j = 0; j < width; j++)
        {
            LCD->LCD_RAM = color[i * width + j]; /* 写入数据 */
        }
    }
}

/**
 * @brief 画一条任意方向的直线（Bresenham 算法）。
 *
 * @param[in] x1    起点横坐标，0~lcddev.width-1
 * @param[in] y1    起点纵坐标，0~lcddev.height-1
 * @param[in] x2    终点横坐标，0~lcddev.width-1
 * @param[in] y2    终点纵坐标，0~lcddev.height-1
 * @param[in] color 线的颜色，RGB565
 * @note 逐点调用 lcd_draw_point，耗时与像素点数成正比，函数内不裁剪越界点。
 */
void lcd_draw_line(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint16_t color)
{
    uint16_t t;
    int xerr = 0, yerr = 0, delta_x, delta_y, distance;
    int incx, incy, row, col;
    delta_x = x2 - x1;      /* 计算坐标增量 */
    delta_y = y2 - y1;
    row = x1;
    col = y1;

    if (delta_x > 0)
    {
        incx = 1;       /* 设置单步方向 */
    }
    else if (delta_x == 0)
    {
        incx = 0;       /* 垂直线 */
    }
    else
    {
        incx = -1;
        delta_x = -delta_x;
    }

    if (delta_y > 0)
    {
        incy = 1;
    }
    else if (delta_y == 0)
    {
        incy = 0;       /* 水平线 */
    }
    else
    {
        incy = -1;
        delta_y = -delta_y;
    }

    if ( delta_x > delta_y)
    {
        distance = delta_x;  /* 选取基本增量坐标轴 */
    }
    else
    {
        distance = delta_y;
    }

    for (t = 0; t <= distance + 1; t++)     /* 画线输出 */
    {
        lcd_draw_point(row, col, color);    /* 画点 */
        xerr += delta_x;
        yerr += delta_y;

        if (xerr > distance)
        {
            xerr -= distance;
            row += incx;
        }

        if (yerr > distance)
        {
            yerr -= distance;
            col += incy;
        }
    }
}

/**
 * @brief 画一条水平线。
 *
 * @param[in] x     起始横坐标，0~lcddev.width-1
 * @param[in] y     纵坐标，0~lcddev.height-1
 * @param[in] len   线长度（像素数），0 表示不画
 * @param[in] color 线的颜色，RGB565
 * @note len 为 0 或起点越界时直接返回；内部转调 lcd_fill 完成填充。
 */
void lcd_draw_hline(uint16_t x, uint16_t y, uint16_t len, uint16_t color)
{
    if ((len == 0) || (x > lcddev.width) || (y > lcddev.height))
    {
        return;
    }

    lcd_fill(x, y, x + len - 1, y, color);
}

/**
 * @brief 画矩形边框（不填充）。
 *
 * @param[in] x1    起始横坐标（左上角），0~lcddev.width-1
 * @param[in] y1    起始纵坐标（左上角），0~lcddev.height-1
 * @param[in] x2    结束横坐标（右下角），需 >= x1
 * @param[in] y2    结束纵坐标（右下角），需 >= y1
 * @param[in] color 边框颜色，RGB565
 * @note 由 4 条 lcd_draw_line 组成，四个角上的像素会被重复绘制。
 */
void lcd_draw_rectangle(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint16_t color)
{
    lcd_draw_line(x1, y1, x2, y1, color);
    lcd_draw_line(x1, y1, x1, y2, color);
    lcd_draw_line(x1, y2, x2, y2, color);
    lcd_draw_line(x2, y1, x2, y2, color);
}

/**
 * @brief 画圆环（不填充）。
 *
 * @param[in] x0    圆心横坐标，0~lcddev.width-1
 * @param[in] y0    圆心纵坐标，0~lcddev.height-1
 * @param[in] r     半径（像素），0~255，需保证整圆不出屏
 * @param[in] color 圆的颜色，RGB565
 * @note 用 Bresenham 算法一次画 8 个对称点，越界点由 lcd_draw_point 自行丢弃。
 */
void lcd_draw_circle(uint16_t x0, uint16_t y0, uint8_t r, uint16_t color)
{
    int a, b;
    int di;

    a = 0;
    b = r;
    di = 3 - (r << 1);       /* 判断下个点位置的标志 */

    while (a <= b)
    {
        lcd_draw_point(x0 + a, y0 - b, color);  /* 5 */
        lcd_draw_point(x0 + b, y0 - a, color);  /* 0 */
        lcd_draw_point(x0 + b, y0 + a, color);  /* 4 */
        lcd_draw_point(x0 + a, y0 + b, color);  /* 6 */
        lcd_draw_point(x0 - a, y0 + b, color);  /* 1 */
        lcd_draw_point(x0 - b, y0 + a, color);
        lcd_draw_point(x0 - a, y0 - b, color);  /* 2 */
        lcd_draw_point(x0 - b, y0 - a, color);  /* 7 */
        a++;

        /* 使用Bresenham算法画圆 */
        if (di < 0)
        {
            di += 4 * a + 6;
        }
        else
        {
            di += 10 + 4 * (a - b);
            b--;
        }
    }
}

/**
 * @brief 画实心圆。
 *
 * @param[in] x     圆心横坐标，0~lcddev.width-1
 * @param[in] y     圆心纵坐标，0~lcddev.height-1
 * @param[in] r     半径（像素），0~lcddev.width/2
 * @param[in] color 填充颜色，RGB565
 * @note 按行调用 lcd_draw_hline 填充，圆弧边界用 707/1000 近似，非严格圆。
 */
void lcd_fill_circle(uint16_t x, uint16_t y, uint16_t r, uint16_t color)
{
    uint32_t i;
    uint32_t imax = ((uint32_t)r * 707) / 1000 + 1;
    uint32_t sqmax = (uint32_t)r * (uint32_t)r + (uint32_t)r / 2;
    uint32_t xr = r;

    lcd_draw_hline(x - r, y, 2 * r, color);

    for (i = 1; i <= imax; i++)
    {
        if ((i * i + xr * xr) > sqmax)
        {
            /* draw lines from outside */
            if (xr > imax)
            {
                lcd_draw_hline (x - i + 1, y + xr, 2 * (i - 1), color);
                lcd_draw_hline (x - i + 1, y - xr, 2 * (i - 1), color);
            }

            xr--;
        }

        /* draw lines from inside (center) */
        lcd_draw_hline(x - xr, y + i, 2 * xr, color);
        lcd_draw_hline(x - xr, y - i, 2 * xr, color);
    }
}

/**
 * @brief 在指定位置显示一个 ASCII 字符。
 *
 * @param[in] x     左上角横坐标，0~lcddev.width-1
 * @param[in] y     左上角纵坐标，0~lcddev.height-1
 * @param[in] chr   待显示字符，取值 ' '~'~'
 * @param[in] size  字体大小，仅支持 12/16/24/32
 * @param[in] mode  叠加方式，0 非叠加（无效点画背景色）；1 叠加（只画有效点）
 * @param[in] color 字符颜色，RGB565
 * @note size 不在 12/16/24/32 之内直接返回；绘制越出屏幕右下边界时截断。
 */
void lcd_show_char(uint16_t x, uint16_t y, char chr, uint8_t size, uint8_t mode, uint16_t color)
{
    uint8_t temp, t1, t;
    uint16_t y0 = y;
    uint8_t csize = 0;
    uint8_t *pfont = 0;

    csize = (size / 8 + ((size % 8) ? 1 : 0)) * (size / 2); /* 得到字体一个字符对应点阵集所占的字节数 */
    chr = chr - ' ';    /* 得到偏移后的值（ASCII字库是从空格开始取模，所以-' '就是对应字符的字库） */

    switch (size)
    {
        case 12:
            pfont = (uint8_t *)asc2_1206[chr];  /* 调用1206字体 */
            break;

        case 16:
            pfont = (uint8_t *)asc2_1608[chr];  /* 调用1608字体 */
            break;

        case 24:
            pfont = (uint8_t *)asc2_2412[chr];  /* 调用2412字体 */
            break;

        case 32:
            pfont = (uint8_t *)asc2_3216[chr];  /* 调用3216字体 */
            break;

        default:
            return ;
    }

    for (t = 0; t < csize; t++)
    {
        temp = pfont[t];                            /* 获取字符的点阵数据 */

        for (t1 = 0; t1 < 8; t1++)                  /* 一个字节8个点 */
        {
            if (temp & 0x80)                        /* 有效点,需要显示 */
            {
                lcd_draw_point(x, y, color);        /* 画点出来,要显示这个点 */
            }
            else if (mode == 0)                     /* 无效点,不显示 */
            {
                lcd_draw_point(x, y, g_back_color); /* 画背景色,相当于这个点不显示(注意背景色由全局变量控制) */
            }

            temp <<= 1;                             /* 移位, 以便获取下一个位的状态 */
            y++;

            if (y >= lcddev.height)return;          /* 超区域了 */

            if ((y - y0) == size)                   /* 显示完一列了? */
            {
                y = y0; /* y坐标复位 */
                x++;    /* x坐标递增 */

                if (x >= lcddev.width)
                {
                    return;       /* x坐标超区域了 */
                }

                break;
            }
        }
    }
}

/**
 * @brief 计算 m 的 n 次方。
 *
 * @param[in] m 底数，0~255
 * @param[in] n 指数，0~255，取 0 时返回 1
 * @return m^n 的结果，超出 32 位无符号范围时按溢出回绕
 * @note 仅供 lcd_show_num/lcd_show_xnum 取十进制位权使用。
 */
static uint32_t lcd_pow(uint8_t m, uint8_t n)
{
    uint32_t result = 1;

    while (n--)
    {
        result *= m;
    }

    return result;
}

/**
 * @brief 显示固定位数的十进制数，高位 0 显示为空格。
 *
 * @param[in] x     起始横坐标，0~lcddev.width-1
 * @param[in] y     起始纵坐标，0~lcddev.height-1
 * @param[in] num   待显示数值，0~0xFFFFFFFF
 * @param[in] len   显示位数，1~10
 * @param[in] size  字体大小，仅支持 12/16/24/32
 * @param[in] color 数字颜色，RGB565
 * @note 字符横向步进为 size/2；首个非零位之前的 0 补空格，避免前导零。
 */
void lcd_show_num(uint16_t x, uint16_t y, uint32_t num, uint8_t len, uint8_t size, uint16_t color)
{
    uint8_t t, temp;
    uint8_t enshow = 0;

    for (t = 0; t < len; t++)   /* 按总显示位数循环 */
    {
        temp = (num / lcd_pow(10, len - t - 1)) % 10;   /* 获取对应位的数字 */

        if (enshow == 0 && t < (len - 1))               /* 没有使能显示,且还有位要显示 */
        {
            if (temp == 0)
            {
                lcd_show_char(x + (size / 2) * t, y, ' ', size, 0, color);  /* 显示空格,占位 */
                continue;       /* 继续下个一位 */
            }
            else
            {
                enshow = 1;     /* 使能显示 */
            }
        }

        lcd_show_char(x + (size / 2) * t, y, temp + '0', size, 0, color);   /* 显示字符 */
    }
}

/**
 * @brief 显示固定位数的十进制数，可指定高位补 0 或补空格。
 *
 * @param[in] x     起始横坐标，0~lcddev.width-1
 * @param[in] y     起始纵坐标，0~lcddev.height-1
 * @param[in] num   待显示数值，0~0xFFFFFFFF
 * @param[in] len   显示位数，1~10
 * @param[in] size  字体大小，仅支持 12/16/24/32
 * @param[in] mode  显示模式：bit7=1 高位补 0、bit7=0 补空格；bit0=1 叠加显示；其余位保留
 * @param[in] color 数字颜色，RGB565
 * @note 字符横向步进为 size/2；与 lcd_show_num 的区别是允许高位补 0。
 */
void lcd_show_xnum(uint16_t x, uint16_t y, uint32_t num, uint8_t len, uint8_t size, uint8_t mode, uint16_t color)
{
    uint8_t t, temp;
    uint8_t enshow = 0;

    for (t = 0; t < len; t++)       /* 按总显示位数循环 */
    {
        temp = (num / lcd_pow(10, len - t - 1)) % 10;    /* 获取对应位的数字 */

        if (enshow == 0 && t < (len - 1))   /* 没有使能显示,且还有位要显示 */
        {
            if (temp == 0)
            {
                if (mode & 0x80)    /* 高位需要填充0 */
                {
                    lcd_show_char(x + (size / 2) * t, y, '0', size, mode & 0x01, color);    /* 用0占位 */
                }
                else
                {
                    lcd_show_char(x + (size / 2) * t, y, ' ', size, mode & 0x01, color);    /* 用空格占位 */
                }

                continue;
            }
            else
            {
                enshow = 1;         /* 使能显示 */
            }

        }

        lcd_show_char(x + (size / 2) * t, y, temp + '0', size, mode & 0x01, color);
    }
}

/**
 * @brief 在指定区域内显示字符串，超宽自动换行。
 *
 * @param[in] x      区域起始横坐标（左上角），0~lcddev.width-1
 * @param[in] y      区域起始纵坐标（左上角），0~lcddev.height-1
 * @param[in] width  区域宽度（像素），需大于 0
 * @param[in] height 区域高度（像素），需大于 0
 * @param[in] size   字体大小，仅支持 12/16/24/32
 * @param[in] p      字符串首地址，以 '\0' 结尾，遇到非打印字符即停止
 * @param[in] color  字符串颜色，RGB565
 * @note 每行高度为 size，超出行高即停止绘制；按非叠加方式清背景。
 */
void lcd_show_string(uint16_t x, uint16_t y, uint16_t width, uint16_t height, uint8_t size, char *p, uint16_t color)
{
    uint8_t x0 = x;
    
    width += x;
    height += y;

    while ((*p <= '~') && (*p >= ' '))   /* 判断是不是非法字符! */
    {
        if (x >= width)
        {
            x = x0;
            y += size;
        }

        if (y >= height)
        {
            break;      /* 退出 */
        }

        lcd_show_char(x, y, *p, size, 0, color);
        x += size / 2;
        p++;
    }
}
















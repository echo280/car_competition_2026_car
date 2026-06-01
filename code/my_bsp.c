#include "my_bsp.h"

/*硬件部分初始化代码*/

/**  @brief 蜂鸣器响
  *  @param count：蜂鸣器响的次数
  *  @note 无
  *  @retval 无
  */
void bee(uint8 count)
{
    uint8 i;
    for(i=0;i<count;i++)
    {
        gpio_set_level(BEEP, GPIO_HIGH);                      // BEEP 响
        system_delay_ms(100);
        gpio_set_level(BEEP, GPIO_LOW);                       // BEEP 停
        system_delay_ms(100);
    }
}

/**  @brief 硬件外设初始化函数
  *  @param 无
  *  @note 注意部分硬件初始化的顺序
  *  @retval 无
  */

#define IPS200_TYPE     (IPS200_TYPE_SPI)                                 // 并口两寸屏 这里宏定义填写 IPS200_TYPE_PARALLEL8
void bsp_init(void)
{
    //蜂鸣器引脚初始化
    gpio_init(BEEP, GPO, GPIO_LOW, GPO_PUSH_PULL);
    //屏幕初始化
    ips200_set_dir(IPS200_PORTAIT);
    ips200_set_font(IPS200_8X16_FONT);
    ips200_set_color(RGB565_RED, RGB565_BLACK);
    ips200_init(IPS200_TYPE);
    interrupt_global_enable(0);
    ips200_show_string(10*8,1*16,"Start Init");
    bee(1);
    //按键初始化
    button_init();
    ips200_show_string(1*8,2*16,"button_init OK!");
    bee(1);
    //编码器初始化
    encoder_init();
    ips200_show_string(1*8,3*16,"encoder_init OK!");
    bee(1);
    //电机初始化
    motor_init();
    ips200_show_string(1*8,4*16,"motor_init OK!");
    bee(1);
    ips200_show_string(1*8,5*16,"basics_init OK!");
    //陀螺仪部分初始化
    ips200_show_string(1*8, 6*16, "imu660ra init...");
        while(imu660ra_init())              
        {
            ips200_show_string(1*8, 7*16, "imu660ra FAIL!");
            system_delay_ms(500);
        }
    offset();
    ips200_show_string(1*8, 7*16, "imu660ra OK!   ");
    bee(1);
    ips200_show_string(1*8,8*16,"bsp init OK!");
    bee(1);
    ips200_clear(); 
}



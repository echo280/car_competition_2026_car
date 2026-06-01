/*
 * pit_timer.c
 *
 *  Created on: 2026锟斤拷4锟斤拷11锟斤拷
 *      Author: 86197
 */

#include "pit_timer.h"
#include "control.h"
#include "data_link.h"
#include "math.h"
#include <stdio.h>

// pit0 1ms锟斤拷时   锟斤拷 IMU锟斤拷锟捷采硷拷锟斤拷锟斤拷imu_jiesuan.c锟斤拷pit0_handler锟叫达拷锟斤拷锟斤拷
// pit1 50ms锟斤拷时  锟斤拷 锟斤拷时/锟斤拷志位
// pit2           锟斤拷 锟斤拷锟斤拷
// pit3 10ms锟斤拷时  锟斤拷 锟斤拷锟斤拷锟剿讹拷锟斤拷锟斤拷


/**
 * @brief PIT3 10ms锟叫断达拷锟斤拷锟斤拷锟斤拷
 * @note  锟斤拷锟斤拷锟剿讹拷锟斤拷锟狡ｏ拷锟劫度伙拷 + 锟角度伙拷
 *
 * 锟斤拷锟斤拷锟斤拷锟教ｏ拷
 *   1. IMU锟斤拷锟斤拷锟斤拷锟斤拷 PIT0(1ms) 锟叫采硷拷锟斤拷希锟統aw, now_g, encoder[] 锟斤拷锟窖革拷锟铰ｏ拷
 *   2. 锟剿达拷锟斤拷锟斤拷 control_handler() 执锟叫ｏ拷
 *      - 锟角度伙拷PID锟斤拷target_angle 锟斤拷 omega锟斤拷锟斤拷转锟斤拷锟斤拷锟斤拷
 *      - 锟斤拷锟斤拷锟剿讹拷学锟斤拷锟姐：(vx, vy, omega) 锟斤拷 4锟斤拷锟斤拷锟侥匡拷锟斤拷俣锟�
 *      - 锟劫度伙拷PID锟斤拷目锟斤拷锟劫讹拷 vs 锟斤拷锟斤拷锟斤拷实锟斤拷值 锟斤拷 PWM锟斤拷锟�
 */
int delay_button_time=0;
int delay_button_state=0;
IFX_INTERRUPT(cc60_pit_ch1_isr, 0, CCU6_0_CH1_ISR_PRIORITY)
{
    interrupt_global_enable(0);                     // 锟斤拷锟斤拷锟叫讹拷嵌锟斤拷
    pit_clear_flag(CCU60_CH1);
    control_handler();
}

IFX_INTERRUPT(cc61_pit_ch0_isr, 0, CCU6_1_CH0_ISR_PRIORITY)
{
    interrupt_global_enable(0);                     // 锟斤拷锟斤拷锟叫讹拷嵌锟斤拷
    pit_clear_flag(CCU61_CH0);

    // 处理数传接收帧
    dl_process();

    if(key_num_get() == 1){
        delay_button_state = 1;
    }
    if(delay_button_state == 1){
        delay_button_time = delay_button_time + 50;
    }
    if (delay_button_time == 5000){
        control_enable = 1;
        delay_button_time = 0;
    }

}


IFX_INTERRUPT(cc61_pit_ch1_isr, 0, CCU6_1_CH1_ISR_PRIORITY)
{
    interrupt_global_enable(0);                     // 锟斤拷锟斤拷锟叫讹拷嵌锟斤拷
    pit_clear_flag(CCU61_CH1);
}

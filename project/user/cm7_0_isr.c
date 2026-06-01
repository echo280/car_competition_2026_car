/*********************************************************************************************************************
* CYT4BB Opensourec Library 即（ CYT4BB 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 文件名称          cm7_0_isr
* 功能说明          四轮麦克纳姆轮小车 - CM7_0 中断服务函数
*                   移植自 TC264 car_competition_2026_car/user/isr.c
* 修改记录
* 日期              作者                备注
* 2024-1-9      pudding            first version
* 2026-5-31     J                  小车移植：PIT控制+IMU+数据链+串口FIFO
********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "IMU_jiesuan.h"
#include "control.h"
#include "data_link.h"

extern fifo_struct uart_data_fifo;

// **************************** PIT中断函数 ****************************

// PIT_CH0: 1ms — IMU数据采集 + 姿态解算
void pit0_ch0_isr()
{
    pit_isr_flag_clear(PIT_CH0);
    get_imu_data();
}

// PIT_CH1: 10ms — 底盘运动控制
void pit0_ch1_isr()
{
    pit_isr_flag_clear(PIT_CH1);
    control_handler();
}

// PIT_CH2: 50ms — 数据链处理 + 按键延时
void pit0_ch2_isr()
{
    pit_isr_flag_clear(PIT_CH2);

    // 数传帧处理
    dl_process();

    // 按键长按启动（按住5秒 = 5000ms / 50ms = 100次）
    {
        static int delay_button_time = 0;
        static int delay_button_state = 0;

        if (key_num_get() == 1) {
            delay_button_state = 1;
        }
        if (delay_button_state == 1) {
            delay_button_time += 50;
        }
        if (delay_button_time >= 5000) {
            control_enable = 1;
            delay_button_time = 0;
        }
    }
}

// ---- 以下 PIT 通道保留为空 ----
void pit0_ch10_isr() { pit_isr_flag_clear(PIT_CH10); }
void pit0_ch11_isr() { pit_isr_flag_clear(PIT_CH11); }
void pit0_ch12_isr() { pit_isr_flag_clear(PIT_CH12); }
void pit0_ch13_isr() { pit_isr_flag_clear(PIT_CH13); }
void pit0_ch14_isr() { pit_isr_flag_clear(PIT_CH14); }
void pit0_ch15_isr() { pit_isr_flag_clear(PIT_CH15); }
void pit0_ch16_isr() { pit_isr_flag_clear(PIT_CH16); }
void pit0_ch17_isr() { pit_isr_flag_clear(PIT_CH17); }
void pit0_ch18_isr() { pit_isr_flag_clear(PIT_CH18); }
void pit0_ch19_isr() { pit_isr_flag_clear(PIT_CH19); }
void pit0_ch20_isr() { pit_isr_flag_clear(PIT_CH20); }
void pit0_ch21_isr() { pit_isr_flag_clear(PIT_CH21); tsl1401_collect_pit_handler(); }
// **************************** PIT中断函数 ****************************


// **************************** 串口中断函数 ****************************

// 串口0 默认作为调试串口 + 数传接收
void uart0_isr(void)
{
    if (uart_isr_mask(UART_0)) {
        // 接收中断：数据写入FIFO + 数据链解析
        uint8 get_data;
        if (uart_query_byte(UART_0, &get_data)) {
            fifo_write_buffer(&uart_data_fifo, &get_data, 1);
            dl_rx_byte(get_data);
        }

#if DEBUG_UART_USE_INTERRUPT
        debug_interrupr_handler();
#endif
    }
}

void uart1_isr(void)
{
    if (uart_isr_mask(UART_1)) {
        wireless_module_uart_handler();
    }
}

void uart2_isr(void)
{
    if (uart_isr_mask(UART_2)) {
        gnss_uart_callback();
    }
}

void uart3_isr(void)
{
    if (uart_isr_mask(UART_3)) {
        // 预留
    }
}

void uart4_isr(void)
{
    if (uart_isr_mask(UART_4)) {
        uart_receiver_handler();
    }
}

void uart5_isr(void)
{
    if (uart_isr_mask(UART_5)) {
        // 预留
    }
}

void uart6_isr(void)
{
    if (uart_isr_mask(UART_6)) {
        // 预留
    }
}
// **************************** 串口中断函数 ****************************


// **************************** 外部中断函数 ****************************
void gpio_0_exti_isr() {}
void gpio_1_exti_isr()
{
    if (exti_flag_get(P01_0)) { }
    if (exti_flag_get(P01_1)) { }
}
void gpio_2_exti_isr()
{
    if (exti_flag_get(P02_0)) { }
    if (exti_flag_get(P02_4)) { }
}
void gpio_3_exti_isr()  {}
void gpio_4_exti_isr()  {}
void gpio_5_exti_isr()  {}
void gpio_6_exti_isr()  {}
void gpio_7_exti_isr()  {}
void gpio_8_exti_isr()  {}
void gpio_9_exti_isr()  {}
void gpio_10_exti_isr() {}
void gpio_11_exti_isr() {}
void gpio_12_exti_isr() {}
void gpio_13_exti_isr() {}
void gpio_14_exti_isr() {}
void gpio_15_exti_isr() {}
void gpio_16_exti_isr() {}
void gpio_17_exti_isr() {}
void gpio_18_exti_isr() {}
void gpio_19_exti_isr() {}
void gpio_20_exti_isr() {}
void gpio_21_exti_isr() {}
void gpio_22_exti_isr() {}
void gpio_23_exti_isr() {}
// **************************** 外部中断函数 ****************************

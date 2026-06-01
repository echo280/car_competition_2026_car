/*********************************************************************************************************************
* CYT4BB Opensourec Library （CYT4BB 开源库）：一个基于官方 SDK 接口的二次开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 文件名称          main_cm7_0
* 功能说明          四轮麦克纳姆轮小车控制程序 - CM7_0 主程序
*                   移植自 TC264 car_competition_2026_car/user/cpu0_main.c
* 修改记录
* 日期             作者              备注
* 2024-1-4       pudding            first version
* 2026-5-22      J                  飞控移植：IMU + PID + 电调 + LoRa遥控
* 2026-5-31      J                  小车移植：麦克纳姆轮底盘控制
********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "my_bsp.h"
#include "control.h"
#include "pid.h"
#include "IMU_jiesuan.h"
#include "data_link.h"
#include "motor.h"

// **************************** 代码区域 ****************************

#define UART_INDEX      (DEBUG_UART_INDEX)
#define UART_BAUDRATE   (DEBUG_UART_BAUDRATE)
#define UART_TX_PIN     (DEBUG_UART_TX_PIN)
#define UART_RX_PIN     (DEBUG_UART_RX_PIN)

uint8 uart_get_data[64];
uint8 fifo_get_data[64];
uint8 get_data = 0;
uint32 fifo_data_count = 0;

fifo_struct uart_data_fifo;

int main(void)
{
    clock_init(SYSTEM_CLOCK_250M);              // 时钟配置及系统初始化<务必保留>
    debug_init();                               // 调试串口信息初始化

    printf("\r\n========================================\r\n");
    printf("  CYT4BB7 麦克纳姆轮小车控制\r\n");
    printf("========================================\r\n\r\n");

    // ========== 1. BSP 初始化 ==========
    bsp_init();
    printf("[INIT] BSP init OK\r\n");

    // ========== 2. PID 初始化 ==========
    PID_Init();
    printf("[INIT] PID init OK\r\n");

    // ========== 3. 启动 PIT 定时中断 ==========
    pit_ms_init(PIT_CH0, 1);                    // PIT_CH0: 1ms  IMU数据采集
    pit_ms_init(PIT_CH1, 10);                   // PIT_CH1: 10ms 底盘运动控制
    pit_ms_init(PIT_CH2, 50);                   // PIT_CH2: 50ms 数传/数据链
    printf("[INIT] PIT timers started: CH0=1ms, CH1=10ms, CH2=50ms\r\n");

    // ========== 4. 串口/FIFO 初始化 ==========
    fifo_init(&uart_data_fifo, FIFO_DATA_8BIT, uart_get_data, 64);
    uart_init(UART_INDEX, UART_BAUDRATE, UART_TX_PIN, UART_RX_PIN);
    uart_rx_interrupt(UART_INDEX, 1);
    printf("[INIT] UART+FIFO init OK\r\n");

    printf("========================================\r\n");
    printf("  小车就绪，等待按键启动\r\n");
    printf("  按住按键5秒后自动启动\r\n");
    printf("========================================\r\n\r\n");

    // ========== 5. 主循环 ==========
    while (true)
    {
        // 处理收到的串口数据（转发回显）
        fifo_data_count = fifo_used(&uart_data_fifo);
        if (fifo_data_count != 0) {
            fifo_read_buffer(&uart_data_fifo, fifo_get_data, &fifo_data_count, FIFO_READ_AND_CLEAN);
            uart_write_string(UART_INDEX, "\r\nUART get data:");
            uart_write_buffer(UART_INDEX, fifo_get_data, fifo_data_count);
        }
    }
}

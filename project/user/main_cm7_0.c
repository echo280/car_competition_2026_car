/*********************************************************************************************************************
* CYT4BB Opensourec Library （CYT4BB 开源库）：一个基于官�?SDK 接口的二次开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 文件名称          main_cm7_0
* 功能说明          四轴飞行器姿态模式飞�?- CM7_0 主程�?
* 修改记录
* 日期             作�?              备注
* 2024-1-4       pudding            first version
* 2026-5-22      J                  飞控移植：IMU + PID + 电调 + LoRa遥控
********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "uav_debug.h"
#include "imu_process.h"
#include "lora_receiver.h"
#include "small_driver_uart_control.h"
#include "flight_control.h"
#include "pid.h"
#include "zf_device_pmw3901.h"

// **************************** 代码区域 ****************************

int main(void)
{
    clock_init(SYSTEM_CLOCK_250M);      // 时钟配置及系统初始化<务必保留>
    debug_init();                       // 调试串口信息初始�?(UART_0, 115200)
    debug_interface_setup();

    debug_printf("\r\n========================================\r\n");
    debug_printf("  CYT4BB7 四轴飞控 - 姿态模式\r\n");
    debug_printf("========================================\r\n");

    // ========== 1. 初始�?LoRa 接收�?==========
    debug_printf("[INIT] LoRa 接收机初始化...\r\n");
    lora_receiver_init();
    debug_printf("[INIT] LoRa 接收�?OK (UART_3, 115200)\r\n");

    // ========== 2. 初始化四合一电调 ==========
    debug_printf("[INIT] 四合一电调初始�?..\r\n");
    small_driver_uart_init();
    debug_printf("[INIT] 电调 OK (UART_4, 460800)\r\n");

    // ========== 3. 初始�?IMU ==========
    debug_printf("[INIT] IMU 模块初始�?..\r\n");
    uint8 result = imu_process_init();
    if (result != 0)
    {
        debug_printf("[ERROR] IMU 初始化失败，错误�? %d\r\n", result);
        while (1);
    }
    debug_printf("[INIT] IMU 模块 OK\r\n");

    system_delay_ms(100);  // 等待 IMU 稳定

    // ========== 3.5. 初始PMW3901 光流 ==========
    debug_printf("[INIT] PMW3901 initing?..\r\n");
    if (pmw3901_init() != 0)
    {
        debug_printf("[ERROR] PMW3901 init failed!\r\n");
        while (1);
    }
    debug_printf("[INIT] PMW3901  OK\r\n");

    // ========== 4. 陀螺仪零漂校准 ==========
    debug_printf("[CALIB] 陀螺仪零漂校准中，请保持飞机静�?..\r\n");
    imu_calibrate_gyro(500);
    debug_printf("[CALIB] 校准完成: GX=%.4f GY=%.4f GZ=%.4f deg/s\r\n",
                 imu_data.gyro_x_offset, imu_data.gyro_y_offset, imu_data.gyro_z_offset);

    // ========== 5. 预热滤波�?==========
    debug_printf("[CALIB] 预热滤波�?..\r\n");
    for (uint8 i = 0; i < 100; i++)
    {
        imu_read_data();
        imu_update_attitude(0.005f);
        system_delay_ms(5);
    }
    imu_reset_attitude();
    debug_printf("[CALIB] 姿态零点已设定\r\n");

    // ========== 6. 初始化飞�?==========
    flight_control_init();
    flight_control_set_calibrated();
    debug_printf("[INIT] 飞控模块 OK\r\n");

    // ========== 7. 启动 PIT 定时中断 (200Hz) ==========
    // PIT_CH0 �?5ms 触发一次，�?ISR 中执�?flight_control_update()
    pit_ms_init(PIT_CH0, 5);
    debug_printf("[INIT] PIT_CH0 200Hz 飞控中断已启动\r\n");

    debug_printf("========================================\r\n");
    debug_printf("  飞控就绪，等待解锁\r\n");
    debug_printf("  拨动 switch_key[0] (�?) 解锁起飞\r\n");
    debug_printf("========================================\r\n\r\n");

    // ========== 8. 主循�?==========
    while (true)
    {
        // 调试命令处理
        uav_debug_task();

        // �?20ms 读取一次光流数�?
        {
            static uint16 flow_cnt = 0;
            flow_cnt++;
            if (flow_cnt >= 4)
            {
                pmw3901_get_motion();
                // Correct direction (invert raw axes)
                int16 dx = -pmw3901_delta_x;
                int16 dy = -pmw3901_delta_y;
                static int32 pos_x = 0, pos_y = 0;
                pos_x += dx;
                pos_y += dy;
                debug_printf("[FLOW] dX:%6d dY:%6d | Pos X:%8ld Y:%8ld\r\n",
                             dx, dy, pos_x, pos_y);
                pmw3901_get_motion();
            }
        }

        // �?500ms 打印一次飞控状�?
        {
            static uint16 print_cnt = 0;
            print_cnt++;
            if (print_cnt >= 100)
            {
                print_cnt = 0;
                debug_printf("[FC] Roll:%7.2f Pitch:%7.2f Yaw:%7.2f | "
                             "Target: R%7.2f P%7.2f | "
                             "Throt:%5d | %s | LoRa:%s\r\n",
                             imu_data.roll_deg, imu_data.pitch_deg, imu_data.yaw_deg,
                             fc_get_target_roll_deg(), fc_get_target_pitch_deg(),
                             fc_get_throttle(),
                             fc_is_armed() ? "ARMED" : "DISARM",
                             lora_rx_state_flag ? "OK" : "LOST");
            }
        }

        system_delay_ms(5);
    }
}

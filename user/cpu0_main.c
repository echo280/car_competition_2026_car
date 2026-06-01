/*********************************************************************************************************************
* TC264 Opensourec Library 即（TC264 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件是 TC264 开源库的一部分
*
* TC264 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          cpu0_main
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          ADS v1.10.2
* 适用平台          TC264D
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2022-09-15       pudding            first version
********************************************************************************************************************/
#include "zf_common_headfile.h"
#pragma section all "cpu0_dsram"
// 将本语句与#pragma section all restore语句之间的全局变量都放在CPU0的RAM中

// 本例程是开源库空工程 可用作移植或者测试各类内外设
// 本例程是开源库空工程 可用作移植或者测试各类内外设
// 本例程是开源库空工程 可用作移植或者测试各类内外设

// **************************** 代码区域 ****************************

#define UART_INDEX              (DEBUG_UART_INDEX   )                           // 默认 UART_0
#define UART_BAUDRATE           (DEBUG_UART_BAUDRATE)                           // 默认 115200
#define UART_TX_PIN             (DEBUG_UART_TX_PIN  )                           // 默认 UART0_TX_P14_0
#define UART_RX_PIN             (DEBUG_UART_RX_PIN  )                           // 默认 UART0_RX_P14_1

uint8 image_copy[MT9V03X_H][MT9V03X_W];

//#define WIFI_SSID_TEST          "OnePlus"
//#define WIFI_PASSWORD_TEST      "13792486"  // 如果需要连接的WIFI 没有密码则需要将 这里 替换为 NULL

#define WIFI_SSID_TEST          "vivo X200s"
#define WIFI_PASSWORD_TEST      "lzy923006"  // 如果需要连接的WIFI 没有密码则需要将 这里 替换为 NULL

#define IPS200_TYPE     (IPS200_TYPE_PARALLEL8)

//数传部分

#define MAX_FLOAT_NUM 1024  // 最大允许接收的小数个数
float receive_data_array[MAX_FLOAT_NUM]; // 存储最终解析出来的小数
uint8 uart_get_data[64];                                                        // 串口接收数据缓冲区
uint8 fifo_get_data[64];                                                        // fifo 输出读出缓冲区

uint8  get_data = 0;                                                            // 接收数据变量
uint32 fifo_data_count = 0;                                                     // fifo 数据个数

fifo_struct uart_data_fifo;


int core0_main(void)
{
    clock_init();                   // 获取时钟频率<务必保留>
    debug_init();                   // 初始化默认调试串口
    while(wifi_spi_init(WIFI_SSID_TEST, WIFI_PASSWORD_TEST))
    {
        printf("\r\n connect wifi failed. \r\n");
        system_delay_ms(100);                                                   // 初始化失败 等待 100ms
    }
    printf("\r\n module version:%s",wifi_spi_version);                          // 模块固件版本
    printf("\r\n module mac    :%s",wifi_spi_mac_addr);                         // 模块 MAC 信息
    printf("\r\n module ip     :%s",wifi_spi_ip_addr_port);                     // 模块 IP 地址

//     zf_device_wifi_spi.h 文件内的宏定义可以更改模块连接(建立) WIFI 之后，是否自动连接 TCP 服务器、创建 UDP 连接
    if(0 == WIFI_SPI_AUTO_CONNECT)                                              // 如果没有开启自动连接 就需要手动连接目标 IP
    {
        while(wifi_spi_socket_connect(                                          // 向指定目标 IP 的端口建立 UDP 连接
            "UDP",                                                              // 指定使用UDP方式通讯
            WIFI_SPI_TARGET_IP,                                                 // 指定远端的IP地址，填写上位机的IP地址
            WIFI_SPI_TARGET_PORT,                                               // 指定远端的端口号，填写上位机的端口号，通常上位机默认是8080
            WIFI_SPI_LOCAL_PORT))                                               // 指定本机的端口号
        {
            // 如果一直建立失败 考虑一下是不是没有接硬件复位
            printf("\r\n Connect UDP Servers error, try again.");
            system_delay_ms(100);                                               // 建立连接失败 等待 100ms
        }
    }

    // 推荐先初始化摄像头，后初始化逐飞助手
    mt9v03x_init();

    // 逐飞助手初始化 数据传输使用高速WIFI SPI
    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIFI_SPI);

    // 如果要发送图像信息，则务必调用seekfree_assistant_camera_information_config函数进行必要的参数设置
    // 如果需要发送边线则还需调用seekfree_assistant_camera_boundary_config函数设置边线的信息


    // 此处编写用户代码 例如外设初始化代码等
    bsp_init();
    PID_Init();

    // ====== 启动定时器中断 ======
    pit_ms_init(CCU60_CH0, 1);            // CCU60_CH0: 1ms   IMU数据采集
    pit_ms_init(CCU60_CH1, 10);           // CCU60_CH1: 10ms  底盘运动控制
    pit_ms_init(CCU61_CH0, 50);           // CCU61_CH0: 50ms  计时/标志

    // 此处编写用户代码 例如外设初始化代码等
    cpu_wait_event_ready();         // 等待所有核心初始化完毕

    // 发送总钻风图像信息(仅包含原始图像信息)
    seekfree_assistant_camera_information_config(SEEKFREE_ASSISTANT_MT9V03X, image_copy[0], MT9V03X_W, MT9V03X_H);

    //数传部分
    fifo_init(&uart_data_fifo, FIFO_DATA_8BIT, uart_get_data, 64);              // 初始化 fifo 挂载缓冲区

    uart_init(UART_INDEX, UART_BAUDRATE, UART_TX_PIN, UART_RX_PIN);             // 初始化串口
    uart_rx_interrupt(UART_INDEX, 1);                                           // 开启 UART_INDEX 的接收中断

    uart_write_string(UART_INDEX, "UART Text.");                                // 输出测试信息
    uart_write_byte(UART_INDEX, '\r');                                          // 输出回车
    uart_write_byte(UART_INDEX, '\n');                                          // 输出换行
    while (TRUE)
    {
        // 此处编写需要循环执行的代码


        ips200_show_int(10*15,1*16,15,6);
        ips200_show_int(10*15,2*16,15,6);
//        ips200_show_int(10*8,1*16,fifo_get_data[0],6);
//        ips200_show_int(10*8,2*16,fifo_get_data[1],6);
//        ips200_show_int(10*8,3*16,encoder[2],6);
//        ips200_show_int(10*8,4*16,encoder[3],6);
//          ips200_show_float(0, 0, yaw, 2, 3);
//          ips200_show_int(10*8,1*16,motor_pid_1.pwm_out,6);
//          ips200_show_int(10*8,2*16,motor_pid_2.pwm_out,6);
//          ips200_show_int(10*8,3*16,motor_pid_3.pwm_out,6);
//          ips200_show_int(10*8,4*16,motor_pid_4.pwm_out,6);


        if(mt9v03x_finish_flag)
        {
            mt9v03x_finish_flag = 0;

            // 在发送前将图像备份再进行发送，这样可以避免图像出现撕裂的问题
            memcpy(image_copy[0], mt9v03x_image[0], MT9V03X_IMAGE_SIZE);

//           ips200_displayimage03x((const uint8 *)mt9v03x_image, MT9V03X_W, MT9V03X_H);                       // 显示原始图像
//            ips200_show_gray_image(0, 0, (const uint8 *)mt9v03x_image, MT9V03X_W, MT9V03X_H, 240, 180, 64);     // 显示二值化图像
            // 发送图像
            seekfree_assistant_camera_send();
            // 如果使用UDP协议传输数据则推荐在数据全部发送到模块之后立即调用wifi_spi_udp_send_now()函数，以告知模块立即将收到的数据发送到网络上
            // 如果没有立即调用则模块会在持续2毫秒未收到数据后，将数据发送到网络上
            // 调用wifi_spi_udp_send_now()前传输给模块的数据数量建议不要超过40960字节
             wifi_spi_udp_send_now();
        }

//        fifo_data_count = fifo_used(&uart_data_fifo);                           // 查看 fifo 是否有数据
//        if(fifo_data_count != 0)                                                // 读取到数据了
//        {
//            fifo_read_buffer(&uart_data_fifo, fifo_get_data, &fifo_data_count, FIFO_READ_AND_CLEAN);    // 将 fifo 中数据读出并清空 fifo 挂载的缓冲
//            uart_write_string(UART_INDEX, "\r\nUART get data:");                // 输出测试信息
//            uart_write_buffer(UART_INDEX, fifo_get_data, fifo_data_count);      // 将读取到的数据发送出去
//            ips200_show_int(10*8,1*16,fifo_get_data[0],6);
//            ips200_show_int(10*8,2*16,fifo_get_data[1],6);
//
//        }
//        if(fifo_data_count >= 4) // 确保缓冲区里至少有4个字节
//        {
//            float receive_float;
//            // 从 fifo_get_data 的起始地址开始，拷贝4个字节到 float 变量的地址中
//            memcpy(&receive_float, &fifo_get_data[0], 4);
//
//            // 现在 receive_float 就是你想要的小数了
//            ips200_show_float(0, 0, receive_float, 3, 2);
//        }
        // --- 串口协议解析开始 ---
//        fifo_data_count = fifo_used(&uart_data_fifo);
//
//        // 协议最小长度: 帧头(2) + 个数(1) + 校验(1) + 帧尾(1) = 5 字节
//        if(fifo_data_count >= 5)
//        {
//            uint8 head_check[1];
//            uint32 single_len = 1;
//
//            // 1. 读取第一个字节，检查是否是 0xAA
//            fifo_read_buffer(&uart_data_fifo, head_check, &single_len, FIFO_READ_AND_CLEAN);
//            if(head_check[0] == 0xAA)
//            {
//                // 2. 读取第二个字节，检查是否是 0x55
//                single_len = 1;
//                fifo_read_buffer(&uart_data_fifo, head_check, &single_len, FIFO_READ_AND_CLEAN);
//                if(head_check[0] == 0x55)
//                {
//                    // 3. 此时帧头匹配成功，读取“数字个数 N”
//                    uint8 data_num;
//                    single_len = 1;
//                    fifo_read_buffer(&uart_data_fifo, &data_num, &single_len, FIFO_READ_AND_CLEAN);
//
//                    // 计算剩下应该还有多少字节：数据(N*4) + 校验(1) + 帧尾(1)
//                    uint32 remain_len = data_num * 4 + 2;
//
//                    // 等待后续数据完全到达（如果还没到齐，这部分逻辑会跳过，下次循环再处理）
//                    // 注意：实际应用中建议加一个超时判断，防止程序卡死在这里
//                    if(fifo_used(&uart_data_fifo) >= remain_len)
//                    {
//                        uint8 raw_payload[202]; // 确保数组足够大
//                        uint32 read_actual = remain_len;
//                        fifo_read_buffer(&uart_data_fifo, raw_payload, &read_actual, FIFO_READ_AND_CLEAN);
//
//                        // 4. 检查帧尾 (最后一位)
//                        if(raw_payload[remain_len - 1] == 0xFF)
//                        {
//                            // 5. 解析数据
//                            for(int i = 0; i < data_num; i++)
//                            {
//                                if(i < MAX_FLOAT_NUM)
//                                {
//                                    // 从 raw_payload 中每 4 位提取出一个 float
//                                    memcpy(&receive_data_array[i], &raw_payload[i * 4], 4);
//                                }
//                            }
//
//                            // --- 解析成功！在这里使用 receive_data_array ---
//                            for(int i = 1; i < 20; i++)
//                            {
//                                uint16 show_y = i * 16;
//                                if(show_y < ips200_height_max - 16)
//                                {
//                                    // 先在左边显示序号 "01:", "02:" 等
//                                    ips200_show_int(10, show_y, i, 2);
//
//                                    // 然后在右边显示对应的浮点值
//                                    ips200_show_float(40, show_y, receive_data_array[i], 3, 2);
//                                }
//                            }
//                            //            ips200_show_int(10*8,1*16,fifo_get_data[0],6);
//                            //            ips200_show_int(10*8,2*16,fifo_get_data[1],6);
//                        }
//                    }
//                }
//            }
//        }



        // 此处编写需要循环执行的代码
    }
}

#pragma section all restore
// **************************** 代码区域 ****************************

///*********************************************************************************************************************
//* TC264 Opensourec Library 即（TC264 开源库）是一个基于官方 SDK 接口的第三方开源库
//* Copyright (c) 2022 SEEKFREE 逐飞科技
//*
//* 本文件是 TC264 开源库的一部分
//*
//* TC264 开源库 是免费软件
//* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
//* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
//*
//* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
//* 甚至没有隐含的适销性或适合特定用途的保证
//* 更多细节请参见 GPL
//*
//* 您应该在收到本开源库的同时收到一份 GPL 的副本
//* 如果没有，请参阅<https://www.gnu.org/licenses/>
//*
//* 额外注明：
//* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
//* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
//* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
//* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
//*
//* 文件名称          cpu0_main
//* 公司名称          成都逐飞科技有限公司
//* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
//* 开发环境          ADS v1.10.2
//* 适用平台          TC264D
//* 店铺链接          https://seekfree.taobao.com/
//*
//* 修改记录
//* 日期              作者                备注
//* 2022-09-15       pudding            first version
//* 2026-04-22       user               扩大FIFO缓冲区到256字节，支持接收大帧数据
//********************************************************************************************************************/
//#include "zf_common_headfile.h"
//#pragma section all "cpu0_dsram"
//// 将本语句与#pragma section all restore语句之间的全局变量都放在CPU0的RAM中
//
//// 本例程是开源库空工程 可用作移植或者测试各类内外设
//// 本例程是开源库空工程 可用作移植或者测试各类内外设
//// 本例程是开源库空工程 可用作移植或者测试各类内外设
//
//// **************************** 代码区域 ****************************
//
//#define UART_INDEX              (DEBUG_UART_INDEX   )                           // 默认 UART_0
//#define UART_BAUDRATE           (DEBUG_UART_BAUDRATE)                           // 默认 115200
//#define UART_TX_PIN             (DEBUG_UART_TX_PIN  )                           // 默认 UART0_TX_P14_0
//#define UART_RX_PIN             (DEBUG_UART_RX_PIN  )                           // 默认 UART0_RX_P14_1
//
//uint8 image_copy[MT9V03X_H][MT9V03X_W];
//
////#define WIFI_SSID_TEST          "OnePlus"
////#define WIFI_PASSWORD_TEST      "13792486"  // 如果需要连接的WIFI 没有密码则需要将 这里 替换为 NULL
//
////#define WIFI_SSID_TEST          "a"
////#define WIFI_PASSWORD_TEST      "144519abc"  // 如果需要连接的WIFI 没有密码则需要将 这里 替换为 NULL
//
//#define IPS200_TYPE     (IPS200_TYPE_PARALLEL8)
//
////数传部分
//
//#define MAX_FLOAT_NUM 50  // 最大允许接收的小数个数
//float receive_data_array[MAX_FLOAT_NUM]; // 存储最终解析出来的小数
//uint8 uart_get_data[256];               // 串口接收数据缓冲区（扩大为256）
//uint8 fifo_get_data[256];               // fifo 输出读出缓冲区（扩大为256）
//
//uint8  get_data = 0;                    // 接收数据变量
//uint32 fifo_data_count = 0;             // fifo 数据个数
//
//fifo_struct uart_data_fifo;
//
//
//int core0_main(void)
//{
//    clock_init();                   // 获取时钟频率<务必保留>
//    debug_init();                   // 初始化默认调试串口
////    while(wifi_spi_init(WIFI_SSID_TEST, WIFI_PASSWORD_TEST))
////    {
////        printf("\r\n connect wifi failed. \r\n");
////        system_delay_ms(100);                                                   // 初始化失败 等待 100ms
////    }
////    printf("\r\n module version:%s",wifi_spi_version);                          // 模块固件版本
////    printf("\r\n module mac    :%s",wifi_spi_mac_addr);                         // 模块 MAC 信息
////    printf("\r\n module ip     :%s",wifi_spi_ip_addr_port);                     // 模块 IP 地址
//
//    // zf_device_wifi_spi.h 文件内的宏定义可以更改模块连接(建立) WIFI 之后，是否自动连接 TCP 服务器、创建 UDP 连接
////    if(0 == WIFI_SPI_AUTO_CONNECT)                                              // 如果没有开启自动连接 就需要手动连接目标 IP
////    {
////        while(wifi_spi_socket_connect(                                          // 向指定目标 IP 的端口建立 UDP 连接
////            "UDP",                                                              // 指定使用UDP方式通讯
////            WIFI_SPI_TARGET_IP,                                                 // 指定远端的IP地址，填写上位机的IP地址
////            WIFI_SPI_TARGET_PORT,                                               // 指定远端的端口号，填写上位机的端口号，通常上位机默认是8080
////            WIFI_SPI_LOCAL_PORT))                                               // 指定本机的端口号
////        {
////            // 如果一直建立失败 考虑一下是不是没有接硬件复位
////            printf("\r\n Connect UDP Servers error, try again.");
////            system_delay_ms(100);                                               // 建立连接失败 等待 100ms
////        }
////    }
//
//    // 推荐先初始化摄像头，后初始化逐飞助手
//    mt9v03x_init();
//
//    // 逐飞助手初始化 数据传输使用高速WIFI SPI
////    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIFI_SPI);
//
//    // 如果要发送图像信息，则务必调用seekfree_assistant_camera_information_config函数进行必要的参数设置
//    // 如果需要发送边线则还需调用seekfree_assistant_camera_boundary_config函数设置边线的信息
//
//
//    // 此处编写用户代码 例如外设初始化代码等
//    bsp_init();
//    PID_Init();
//
//    // ====== 启动定时器中断 ======
//    pit_ms_init(CCU60_CH0, 1);            // CCU60_CH0: 1ms   IMU数据采集
//    pit_ms_init(CCU60_CH1, 10);           // CCU60_CH1: 10ms  底盘运动控制
//    pit_ms_init(CCU61_CH0, 50);           // CCU61_CH0: 50ms  计时/标志
//
//    // 此处编写用户代码 例如外设初始化代码等
//    cpu_wait_event_ready();         // 等待所有核心初始化完毕
//
//    // 发送总钻风图像信息(仅包含原始图像信息)
////    seekfree_assistant_camera_information_config(SEEKFREE_ASSISTANT_MT9V03X, image_copy[0], MT9V03X_W, MT9V03X_H);
//
//    // 如果使用UDP协议传输数据则推荐在数据全部发送到模块之后立即调用wifi_spi_udp_send_now()函数，以告知模块立即将收到的数据发送到网络上
//    // 如果没有立即调用则模块会在持续2毫秒未收到数据后，将数据发送到网络上
//    // 调用wifi_spi_udp_send_now()前传输给模块的数据数量建议不要超过40960字节
//    // wifi_spi_udp_send_now();
//
//    //数传部分
//    fifo_init(&uart_data_fifo, FIFO_DATA_8BIT, uart_get_data, 256);             // 初始化 fifo 挂载缓冲区（扩大为256）
//
//    uart_init(UART_INDEX, UART_BAUDRATE, UART_TX_PIN, UART_RX_PIN);             // 初始化串口
//    uart_rx_interrupt(UART_INDEX, 1);                                           // 开启 UART_INDEX 的接收中断
//
//    uart_write_string(UART_INDEX, "UART Text.");                                // 输出测试信息
//    uart_write_byte(UART_INDEX, '\r');                                          // 输出回车
//    uart_write_byte(UART_INDEX, '\n');                                          // 输出换行
//    while (TRUE)
//    {
//        // 此处编写需要循环执行的代码
//
//
//        ips200_show_int(10*8,1*16,12,6);
//        ips200_show_int(10*8,2*16,15,6);
////        ips200_show_int(10*8,1*16,fifo_get_data[0],6);
////        ips200_show_int(10*8,2*16,fifo_get_data[1],6);
////        ips200_show_int(10*8,3*16,encoder[2],6);
////        ips200_show_int(10*8,4*16,encoder[3],6);
////          ips200_show_float(0, 0, yaw, 2, 3);
////          ips200_show_int(10*8,1*16,motor_pid_1.pwm_out,6);
////          ips200_show_int(10*8,2*16,motor_pid_2.pwm_out,6);
////          ips200_show_int(10*8,3*16,motor_pid_3.pwm_out,6);
////          ips200_show_int(10*8,4*16,motor_pid_4.pwm_out,6);
//
//
//        if(mt9v03x_finish_flag)
//        {
//            mt9v03x_finish_flag = 0;
//
//            // 在发送前将图像备份再进行发送，这样可以避免图像出现撕裂的问题
//            memcpy(image_copy[0], mt9v03x_image[0], MT9V03X_IMAGE_SIZE);
//
////           ips200_displayimage03x((const uint8 *)mt9v03x_image, MT9V03X_W, MT9V03X_H);                       // 显示原始图像
////            ips200_show_gray_image(0, 0, (const uint8 *)mt9v03x_image, MT9V03X_W, MT9V03X_H, 240, 180, 64);     // 显示二值化图像
//            // 发送图像
////            seekfree_assistant_camera_send();
//            // 如果使用UDP协议传输数据则推荐在数据全部发送到模块之后立即调用wifi_spi_udp_send_now()函数，以告知模块立即将收到的数据发送到网络上
//            // 如果没有立即调用则模块会在持续2毫秒未收到数据后，将数据发送到网络上
//            // 调用wifi_spi_udp_send_now()前传输给模块的数据数量建议不要超过40960字节
//            // wifi_spi_udp_send_now();
//        }
//
//        fifo_data_count = fifo_used(&uart_data_fifo);                           // 查看 fifo 是否有数据
////        if(fifo_data_count != 0)                                                // 读取到数据了
////        {
////            fifo_read_buffer(&uart_data_fifo, fifo_get_data, &fifo_data_count, FIFO_READ_AND_CLEAN);    // 将 fifo 中数据读出并清空 fifo 挂载的缓冲
////            uart_write_string(UART_INDEX, "\r\nUART get data:");                // 输出测试信息
////            uart_write_buffer(UART_INDEX, fifo_get_data, fifo_data_count);      // 将读取到的数据发送出去
////            ips200_show_int(10*8,1*16,fifo_get_data[0],6);
////            ips200_show_int(10*8,2*16,fifo_get_data[1],6);
////
////        }
////        if(fifo_data_count >= 4) // 确保缓冲区里至少有4个字节
////        {
////            float receive_float;
////            // 从 fifo_get_data 的起始地址开始，拷贝4个字节到 float 变量的地址中
////            memcpy(&receive_float, &fifo_get_data[0], 4);
////
////            // 现在 receive_float 就是你想要的小数了
////            ips200_show_float(0, 0, receive_float, 3, 2);
////        }
//        // --- 串口协议解析开始 ---
//        fifo_data_count = fifo_used(&uart_data_fifo);
//
//        // 协议最小长度: 帧头(2) + 个数(1) + 校验(1) + 帧尾(1) = 5 字节
//        if(fifo_data_count >= 5)
//        {
//            uint8 head_check[1];
//            uint32 single_len = 1;
//
//            // 1. 读取第一个字节，检查是否是 0xAA
//            fifo_read_buffer(&uart_data_fifo, head_check, &single_len, FIFO_READ_AND_CLEAN);
//            if(head_check[0] == 0xAA)
//            {
//                // 2. 读取第二个字节，检查是否是 0x55
//                single_len = 1;
//                fifo_read_buffer(&uart_data_fifo, head_check, &single_len, FIFO_READ_AND_CLEAN);
//                if(head_check[0] == 0x55)
//                {
//                    // 3. 此时帧头匹配成功，读取"数字个数 N"
//                    uint8 data_num;
//                    single_len = 1;
//                    fifo_read_buffer(&uart_data_fifo, &data_num, &single_len, FIFO_READ_AND_CLEAN);
//
//                    // 计算剩下应该还有多少字节：数据(N*4) + 校验(1) + 帧尾(1)
//                    uint32 remain_len = data_num * 4 + 2;
//
//                    // 等待后续数据完全到达（如果还没到齐，这部分逻辑会跳过，下次循环再处理）
//                    // 注意：实际应用中建议加一个超时判断，防止程序卡死在这里
//                    if(fifo_used(&uart_data_fifo) >= remain_len)
//                    {
//                        uint8 raw_payload[202]; // 确保数组足够大
//                        uint32 read_actual = remain_len;
//                        fifo_read_buffer(&uart_data_fifo, raw_payload, &read_actual, FIFO_READ_AND_CLEAN);
//
//                        // 4. 检查帧尾 (最后一位)
//                        if(raw_payload[remain_len - 1] == 0xFF)
//                        {
//                            // 5. 解析数据
//                            for(int i = 0; i < data_num; i++)
//                            {
//                                if(i < MAX_FLOAT_NUM)
//                                {
//                                    // 从 raw_payload 中每 4 位提取出一个 float
//                                    memcpy(&receive_data_array[i], &raw_payload[i * 4], 4);
//                                }
//                            }
//
//                            // --- 解析成功！在这里使用 receive_data_array ---
//                            ips200_show_float(10*8, 3*16, receive_data_array[0], 3, 2);
//                            ips200_show_float(10*8, 4*16, receive_data_array[1], 3, 2);
//                            ips200_show_float(10*8, 5*16, receive_data_array[2], 3, 2);
//                            //            ips200_show_int(10*8,1*16,fifo_get_data[0],6);
//                            //            ips200_show_int(10*8,2*16,fifo_get_data[1],6);
//                        }
//                    }
//                }
//            }
//        }
//
//
//
//        // 此处编写需要循环执行的代码
//    }
//
//
//
//
//}
//
//#pragma section all restore
//// **************************** 代码区域 ****************************

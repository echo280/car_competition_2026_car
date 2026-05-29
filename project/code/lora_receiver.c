/*********************************************************************************************************************
* 文件名称          lora_receiver
* 功能说明          LORA3A22 遥控接收机驱动实现
********************************************************************************************************************/

#include "lora_receiver.h"
#include <string.h>

static uint8  rx_buffer[LORA_FRAME_LEN];
static uint8  rx_length = 0;

lora_receiver_data_t lora_rx_data = {0};
uint8  lora_rx_finish_flag = 0;
uint8  lora_rx_state_flag  = 1;     // 默认认为已连接
uint16 lora_rx_response_time = 0;

//-------------------------------------------------------------------------------------------------------------------
// 函数名称     lora_receiver_uart_isr
// 功能说明     UART 接收中断处理（逐字节解析帧）
// 调用位置     在 cm7_0_isr.c 的 UART3 ISR 中调用
//-------------------------------------------------------------------------------------------------------------------
void lora_receiver_uart_isr(void)
{
    uint8 dat;

    // 从 UART FIFO 中读取所有可用字节
    while (uart_query_byte(LORA_RECEIVER_UART, &dat))
    {
        // 帧头检测
        if ((1 == rx_length) && (LORA_FRAME_HEADER != rx_buffer[0]))
        {
            rx_length = 0;
        }

        rx_buffer[rx_length++] = dat;

        // 收满一帧
        if (LORA_FRAME_LEN <= rx_length)
        {
            // 和校验
            uint8 sum = 0;
            uint8 saved_sum = rx_buffer[1];
            rx_buffer[1] = 0;
            for (uint8 i = 0; i < LORA_FRAME_LEN; i++)
                sum += rx_buffer[i];

            if (sum == saved_sum)
            {
                // 校验通过，字节序转换（大端 → 小端）
                uint8 temp[8];
                temp[0] = rx_buffer[3];  temp[1] = rx_buffer[2];
                temp[2] = rx_buffer[5];  temp[3] = rx_buffer[4];
                temp[4] = rx_buffer[7];  temp[5] = rx_buffer[6];
                temp[6] = rx_buffer[9];  temp[7] = rx_buffer[8];
                memcpy(&rx_buffer[2], temp, 8);

                rx_buffer[1] = saved_sum;
                memcpy((uint8 *)&lora_rx_data, rx_buffer, sizeof(lora_rx_data));

                lora_rx_finish_flag = 1;
                lora_rx_state_flag  = 1;
                lora_rx_response_time = 0;
            }

            rx_length = 0;
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数名称     lora_receiver_feed_watchdog
// 功能说明     喂狗 + 超时检测，在飞控 200Hz 中断中调用
//-------------------------------------------------------------------------------------------------------------------
void lora_receiver_feed_watchdog(void)
{
    lora_rx_response_time++;
    // 500ms 无数据判定为断开
    if (lora_rx_response_time > 500 / 5)
    {
        lora_rx_state_flag = 0;
        lora_rx_response_time = 0;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数名称     lora_receiver_init
// 功能说明     初始化 LoRa 接收机串口
//-------------------------------------------------------------------------------------------------------------------
void lora_receiver_init(void)
{
    uart_init(LORA_RECEIVER_UART, LORA_RECEIVER_BAUDRATE,
              LORA_RECEIVER_TX_PIN, LORA_RECEIVER_RX_PIN);
    uart_rx_interrupt(LORA_RECEIVER_UART, 1);
}

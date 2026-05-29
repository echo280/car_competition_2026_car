/*********************************************************************************************************************
* 文件名称          lora_receiver
* 功能说明          LORA3A22 遥控接收机驱动（适配 CYT4BB7）
* 移植自           逐飞科技 zf_device_lora3a22
*
* 使用说明：
*   1. 调用 lora_receiver_init() 初始化
*   2. 在 UART ISR 中调用 lora_receiver_uart_isr()
*   3. 在 200Hz 飞控循环中调用 lora_receiver_feed_watchdog()
*   4. 读取 lora_receiver_data 获取遥控数据
*
* 串口配置（在此文件中修改）：
*   LORA_RECEIVER_UART      - 串口号, 默认 UART_3
*   LORA_RECEIVER_TX_PIN    - TX 引脚, 默认 UART3_TX_P17_2
*   LORA_RECEIVER_RX_PIN    - RX 引脚, 默认 UART3_RX_P17_1
********************************************************************************************************************/

#ifndef _LORA_RECEIVER_H_
#define _LORA_RECEIVER_H_

#include "zf_common_headfile.h"

// ==================== 串口配置（按需修改） ====================
#define LORA_RECEIVER_UART          (UART_3)
#define LORA_RECEIVER_TX_PIN        (UART3_TX_P17_2)
#define LORA_RECEIVER_RX_PIN        (UART3_RX_P17_1)
#define LORA_RECEIVER_BAUDRATE      (115200)

#define LORA_FRAME_LEN              (18)
#define LORA_FRAME_HEADER           (0xA3)

// ==================== 遥控数据结构 ====================
typedef struct
{
    uint8  head;                    // 帧头 0xA3
    uint8  sum_check;               // 和校验

    int16  joystick[4];
    // joystick[0]: 左摇杆垂直 → Pitch 俯仰
    // joystick[1]: 左摇杆水平 → Roll  横滚
    // joystick[2]: 右摇杆垂直 → Throttle 油门
    // joystick[3]: 右摇杆水平 → Yaw   偏航

    uint8  key[4];                  // 按键: 1=按下, 0=释放
    // key[0]: 左摇杆按键
    // key[1]: 右摇杆按键
    // key[2]: 左侧侧面按键
    // key[3]: 右侧侧面按键

    uint8  switch_key[4];           // 拨杆开关: 1=上拨, 0=下拨
    // switch_key[0]: 左侧拨杆1
    // switch_key[1]: 左侧拨杆2
    // switch_key[2]: 右侧拨杆1
    // switch_key[3]: 右侧拨杆2
} lora_receiver_data_t;

// ==================== 全局变量 ====================
extern lora_receiver_data_t lora_rx_data;   // 解析后的遥控数据
extern uint8  lora_rx_finish_flag;          // 接收到一帧新数据 = 1
extern uint8  lora_rx_state_flag;           // 连接状态: 1=已连接, 0=断开
extern uint16 lora_rx_response_time;        // 距上次收到数据的计时（在飞控中断中累加）

// ==================== 函数声明 ====================
void lora_receiver_init(void);              // 初始化 LoRa 接收机
void lora_receiver_uart_isr(void);          // UART 中断处理（在 cm7_0_isr.c 中调用）
void lora_receiver_feed_watchdog(void);     // 喂狗 + 超时检测（在 200Hz 飞控中调用）

#endif

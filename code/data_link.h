/*
 * data_link.h
 *
 * 匿名科技 V4 数传模块通信驱动
 * 硬件连接：使用 DEBUG_UART (UART0, P14_0/P14_1, 115200)
 * 模块已完成配对，串口透传模式
 */

#ifndef CODE_DATA_LINK_H_
#define CODE_DATA_LINK_H_

#include "zf_common_headfile.h"

// ============ 帧协议定义 ============
// 帧格式: HEAD1 HEAD2 CMD LEN DATA[0..LEN-1] CHECKSUM
// CHECKSUM = (CMD + LEN + DATA[0] + ... + DATA[LEN-1]) & 0xFF

#define DL_HEAD1            0xAA
#define DL_HEAD2            0x55
#define DL_MAX_DATA_LEN     32          // 单帧最大数据长度

// ============ 命令字定义 ============
#define CMD_SET_SPEED       0x01        // 设置速度: vx(int16) vy(int16) angle(int16, 0.1度)
#define CMD_SET_ENABLE      0x02        // 使能/停止: enable(uint8)
#define CMD_HEARTBEAT       0x03        // 心跳包
#define CMD_SET_PID         0x04        // 设置PID参数 (预留)

// 车端上报命令字
#define CMD_REPORT_STATUS   0x81        // 上报状态: yaw(int16) encoder[4](int16) enable(uint8)
#define CMD_REPORT_ACK      0x82        // 应答

// ============ 接收状态机状态 ============
typedef enum
{
    DL_WAIT_HEAD1 = 0,
    DL_WAIT_HEAD2,
    DL_WAIT_CMD,
    DL_WAIT_LEN,
    DL_WAIT_DATA,
    DL_WAIT_CHECK,
} dl_rx_state_e;

// ============ 接收帧结构 ============
typedef struct
{
    uint8   cmd;
    uint8   len;
    uint8   data[DL_MAX_DATA_LEN];
} dl_frame_t;

// ============ 接收完成标志与帧缓冲 ============
extern volatile uint8    dl_rx_flag;        // 收到完整帧标志
extern dl_frame_t        dl_rx_frame;       // 接收到的帧

// ============ 函数接口 ============

/**
 * @brief 串口接收字节处理（在 UART0 RX 中断中调用）
 * @param byte 接收到的一个字节
 */
void dl_rx_byte(uint8 byte);

/**
 * @brief 处理接收到的帧（在主循环或定时中断中调用）
 */
void dl_process(void);

/**
 * @brief 发送状态上报帧
 * @param yaw_deg   当前航向角 (度, 浮点)
 * @param enc       编码器值数组 [4]
 * @param enable    使能状态
 */
void dl_send_status(float yaw_deg, int16 enc[4], uint8 enable);

/**
 * @brief 发送原始帧
 * @param cmd  命令字
 * @param data 数据指针
 * @param len  数据长度
 */
void dl_send_frame(uint8 cmd, const uint8 *data, uint8 len);

#endif /* CODE_DATA_LINK_H_ */

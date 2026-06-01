/*
 * data_link.c
 *
 * 匿名科技 V4 数传模块通信驱动
 * 硬件连接：使用 DEBUG_UART (UART0, P14_0/P14_1, 115200)
 */

#include "data_link.h"
#include "control.h"
#include "encoder.h"
#include "imu_jiesuan.h"

// ============ 接收状态机变量 ============
static dl_rx_state_e rx_state = DL_WAIT_HEAD1;
static uint8  rx_cmd;
static uint8  rx_len;
static uint8  rx_idx;
static uint8  rx_checksum;
static uint8  rx_buf[DL_MAX_DATA_LEN];

volatile uint8    dl_rx_flag  = 0;
dl_frame_t        dl_rx_frame = {0};

// ============ 辅助: int16 小端编解码 ============
static inline void put_int16(uint8 *buf, int16 val)
{
    buf[0] = (uint8)(val & 0xFF);
    buf[1] = (uint8)((val >> 8) & 0xFF);
}

static inline int16 get_int16(const uint8 *buf)
{
    return (int16)((uint16)buf[0] | ((uint16)buf[1] << 8));
}

/*******************************************************************************
 * @brief 串口接收字节处理 -- 在 UART0 RX 中断中调用
 ******************************************************************************/
void dl_rx_byte(uint8 byte)
{
    switch(rx_state)
    {
    case DL_WAIT_HEAD1:
        if(byte == DL_HEAD1) rx_state = DL_WAIT_HEAD2;
        break;

    case DL_WAIT_HEAD2:
        if(byte == DL_HEAD2)
            rx_state = DL_WAIT_CMD;
        else
            rx_state = DL_WAIT_HEAD1;
        break;

    case DL_WAIT_CMD:
        rx_cmd = byte;
        rx_checksum = byte;
        rx_state = DL_WAIT_LEN;
        break;

    case DL_WAIT_LEN:
        rx_len = byte;
        rx_checksum += byte;
        rx_idx = 0;
        if(rx_len == 0)
            rx_state = DL_WAIT_CHECK;
        else if(rx_len > DL_MAX_DATA_LEN)
            rx_state = DL_WAIT_HEAD1;   // 长度非法，丢弃
        else
            rx_state = DL_WAIT_DATA;
        break;

    case DL_WAIT_DATA:
        rx_buf[rx_idx++] = byte;
        rx_checksum += byte;
        if(rx_idx >= rx_len)
            rx_state = DL_WAIT_CHECK;
        break;

    case DL_WAIT_CHECK:
        if((rx_checksum & 0xFF) == byte)
        {
            // 校验通过，存入帧缓冲
            dl_rx_frame.cmd = rx_cmd;
            dl_rx_frame.len = rx_len;
            memcpy(dl_rx_frame.data, rx_buf, rx_len);
            dl_rx_flag = 1;
        }
        rx_state = DL_WAIT_HEAD1;
        break;

    default:
        rx_state = DL_WAIT_HEAD1;
        break;
    }
}

/*******************************************************************************
 * @brief 发送一帧数据
 ******************************************************************************/
void dl_send_frame(uint8 cmd, const uint8 *data, uint8 len)
{
    uint8 checksum = cmd + len;
    uint8 header[4] = {DL_HEAD1, DL_HEAD2, cmd, len};

    uart_write_buffer(DEBUG_UART_INDEX, header, 4);

    if(len > 0 && data != NULL)
    {
        uart_write_buffer(DEBUG_UART_INDEX, (uint8 *)data, len);
        for(uint8 i = 0; i < len; i++)
            checksum += data[i];
    }

    uart_write_byte(DEBUG_UART_INDEX, checksum & 0xFF);
}

/*******************************************************************************
 * @brief 处理收到的帧 -- 在主循环或定时中断中周期调用
 ******************************************************************************/
void dl_process(void)
{
    if(!dl_rx_flag) return;
    dl_rx_flag = 0;

    switch(dl_rx_frame.cmd)
    {
    case CMD_SET_SPEED:
        // data: vx(int16) + vy(int16) + angle(int16, 单位0.1度)
        if(dl_rx_frame.len >= 6)
        {
            target_vx    = (float)get_int16(&dl_rx_frame.data[0]);
            target_vy    = (float)get_int16(&dl_rx_frame.data[2]);
            target_angle = (float)get_int16(&dl_rx_frame.data[4]) * 0.1f;
        }
        break;

    case CMD_SET_ENABLE:
        // data: enable(uint8)
        if(dl_rx_frame.len >= 1)
        {
            control_enable = dl_rx_frame.data[0];
        }
        break;

    case CMD_HEARTBEAT:
    {
        // 收到心跳，回复状态
        int16 enc[4] = {(int16)encoder[0], (int16)encoder[1],
                        (int16)encoder[2], (int16)encoder[3]};
        dl_send_status(yaw, enc, control_enable);
        break;
    }

    default:
        break;
    }
}

/*******************************************************************************
 * @brief 上报车辆状态
 ******************************************************************************/
void dl_send_status(float yaw_deg, int16 enc[4], uint8 enable)
{
    uint8 buf[13];
    // yaw * 10 -> int16
    put_int16(&buf[0], (int16)(yaw_deg * 10.0f));
    // 4个编码器
    put_int16(&buf[2],  enc[0]);
    put_int16(&buf[4],  enc[1]);
    put_int16(&buf[6],  enc[2]);
    put_int16(&buf[8],  enc[3]);
    // 使能状态
    buf[10] = enable;
    // target_vx, target_vy (简要)
    put_int16(&buf[11], (int16)target_vx);

    dl_send_frame(CMD_REPORT_STATUS, buf, 13);
}

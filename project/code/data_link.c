/*
 * data_link.c
 *
 * CYT4BB7 port - Serial data link protocol
 * Frame: 0xAA 0x55 CMD LEN DATA[0..N-1] CHECKSUM
 * Ported from TC264 car_competition_2026_car/code/data_link.c
 */

#include "data_link.h"
#include "control.h"
#include "encoder.h"
#include "IMU_jiesuan.h"

static dl_rx_state_e rx_state = DL_WAIT_HEAD1;
static uint8 rx_cmd, rx_len, rx_idx, rx_checksum;
static uint8 rx_buf[DL_MAX_DATA_LEN];

volatile uint8 dl_rx_flag  = 0;
dl_frame_t     dl_rx_frame = {0};

static inline void put_int16(uint8 *buf, int16 val)
{
    buf[0] = (uint8)(val & 0xFF);
    buf[1] = (uint8)((val >> 8) & 0xFF);
}

static inline int16 get_int16(const uint8 *buf)
{
    return (int16)((uint16)buf[0] | ((uint16)buf[1] << 8));
}

// Called from UART RX ISR for each received byte
void dl_rx_byte(uint8 byte)
{
    switch (rx_state) {
    case DL_WAIT_HEAD1:
        if (byte == DL_HEAD1) rx_state = DL_WAIT_HEAD2;
        break;
    case DL_WAIT_HEAD2:
        if (byte == DL_HEAD2)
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
        if (rx_len == 0)
            rx_state = DL_WAIT_CHECK;
        else if (rx_len > DL_MAX_DATA_LEN)
            rx_state = DL_WAIT_HEAD1;
        else
            rx_state = DL_WAIT_DATA;
        break;
    case DL_WAIT_DATA:
        rx_buf[rx_idx++] = byte;
        rx_checksum += byte;
        if (rx_idx >= rx_len)
            rx_state = DL_WAIT_CHECK;
        break;
    case DL_WAIT_CHECK:
        if ((rx_checksum & 0xFF) == byte) {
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

void dl_send_frame(uint8 cmd, const uint8 *data, uint8 len)
{
    uint8 checksum = cmd + len;
    uint8 header[4] = {DL_HEAD1, DL_HEAD2, cmd, len};

    uart_write_buffer(DEBUG_UART_INDEX, header, 4);

    if (len > 0 && data != NULL) {
        uart_write_buffer(DEBUG_UART_INDEX, (uint8 *)data, len);
        for (uint8 i = 0; i < len; i++)
            checksum += data[i];
    }
    uart_write_byte(DEBUG_UART_INDEX, checksum & 0xFF);
}

// Called from PIT_CH2 (50ms) interrupt
void dl_process(void)
{
    if (!dl_rx_flag) return;
    dl_rx_flag = 0;

    switch (dl_rx_frame.cmd) {
    case CMD_SET_SPEED:
        if (dl_rx_frame.len >= 6) {
            target_vx    = (float)get_int16(&dl_rx_frame.data[0]);
            target_vy    = (float)get_int16(&dl_rx_frame.data[2]);
            target_angle = (float)get_int16(&dl_rx_frame.data[4]) * 0.1f;
        }
        break;
    case CMD_SET_ENABLE:
        if (dl_rx_frame.len >= 1) {
            control_enable = dl_rx_frame.data[0];
        }
        break;
    case CMD_HEARTBEAT: {
        int16 enc[4] = {(int16)encoder[0], (int16)encoder[1],
                        (int16)encoder[2], (int16)encoder[3]};
        dl_send_status(yaw, enc, control_enable);
        break;
    }
    default:
        break;
    }
}

void dl_send_status(float yaw_deg, int16 enc[4], uint8 enable)
{
    uint8 buf[13];
    put_int16(&buf[0], (int16)(yaw_deg * 10.0f));
    put_int16(&buf[2],  enc[0]);
    put_int16(&buf[4],  enc[1]);
    put_int16(&buf[6],  enc[2]);
    put_int16(&buf[8],  enc[3]);
    buf[10] = enable;
    put_int16(&buf[11], (int16)target_vx);
    dl_send_frame(CMD_REPORT_STATUS, buf, 13);
}

/*
 * data_link.h
 *
 * CYT4BB7 port - Serial data link protocol
 * Frame: HEAD1 HEAD2 CMD LEN DATA[0..N-1] CHECKSUM
 * Ported from TC264 car_competition_2026_car/code/data_link.h
 */

#ifndef CODE_DATA_LINK_H_
#define CODE_DATA_LINK_H_

#include "zf_common_headfile.h"

#define DL_HEAD1            0xAA
#define DL_HEAD2            0x55
#define DL_MAX_DATA_LEN     32

// Commands
#define CMD_SET_SPEED       0x01
#define CMD_SET_ENABLE      0x02
#define CMD_HEARTBEAT       0x03
#define CMD_SET_PID         0x04

#define CMD_REPORT_STATUS   0x81
#define CMD_REPORT_ACK      0x82

typedef enum {
    DL_WAIT_HEAD1 = 0,
    DL_WAIT_HEAD2,
    DL_WAIT_CMD,
    DL_WAIT_LEN,
    DL_WAIT_DATA,
    DL_WAIT_CHECK,
} dl_rx_state_e;

typedef struct {
    uint8   cmd;
    uint8   len;
    uint8   data[DL_MAX_DATA_LEN];
} dl_frame_t;

extern volatile uint8 dl_rx_flag;
extern dl_frame_t     dl_rx_frame;

void dl_rx_byte(uint8 byte);
void dl_process(void);
void dl_send_status(float yaw_deg, int16 enc[4], uint8 enable);
void dl_send_frame(uint8 cmd, const uint8 *data, uint8 len);

#endif /* CODE_DATA_LINK_H_ */

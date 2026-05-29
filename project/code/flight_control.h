/*********************************************************************************************************************
* 文件名称          flight_control
* 功能说明          四轴飞行器姿态模式飞控（裸机 + PIT中断驱动）
*
* 架构：
*   PIT_CH0 中断 (5ms / 200Hz)
*     └─ flight_control_update()
*          ├─ 读取 IMU 姿态 (imu_data 全局变量)
*          ├─ 读取遥控数据 (lora_rx_data 全局变量)
*          ├─ PID 串级控制 (角度外环 → 角速度内环)
*          ├─ 电机混控 (X字型四轴)
*          └─ ESC 输出 (small_driver_set_duty)
*
* 电机布局 (X字型, 俯视):
*        M3(顺)     M2(逆)
*            \     /
*             +---+
*            /     \
*        M4(逆)     M1(顺)
*
* 混控公式:
*   M1 = throttle - roll - pitch + yaw
*   M2 = throttle + roll - pitch - yaw
*   M3 = throttle + roll + pitch + yaw
*   M4 = throttle - roll + pitch - yaw
*
* 安全机制:
*   - switch_key[0] = 1 时解锁（可以起飞）
*   - switch_key[0] = 0 时上锁（电机停转）
*   - 遥控断开时自动上锁
*   - 倾角超过 45° 时自动上锁
********************************************************************************************************************/

#ifndef _FLIGHT_CONTROL_H_
#define _FLIGHT_CONTROL_H_

#include "zf_common_headfile.h"

// ESC 占空比范围
#define ESC_DUTY_MIN        0
#define ESC_DUTY_MAX        10000
#define ESC_DUTY_IDLE       300     // 解锁后怠速（防止电机停转）

// 姿态限幅
#define MAX_TILT_ANGLE_DEG  45.0f

void flight_control_init(void);             // 飞控初始化
void flight_control_update(float dt);       // 飞控主循环（在 PIT ISR 中调用, dt=0.005f）
void flight_control_set_calibrated(void);   // 标记 IMU 校准完成

// 查询函数（供主循环打印用）
float  fc_get_target_roll_deg(void);
float  fc_get_target_pitch_deg(void);
int16  fc_get_throttle(void);
uint8  fc_is_armed(void);

#endif

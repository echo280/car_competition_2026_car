/*
 * IMU_jiesuan.c
 *
 *  Created on: 2026年4月11日
 *      Author: 86197
 */



#include "zf_common_headfile.h"
#include "math.h"

/*******************************************************************************
 * IMU660RA 数据采集与姿态解算
 *
 * 使用 IMU660RA（6轴：陀螺仪 + 加速度计）
 * - Yaw 角通过陀螺仪Z轴积分得到
 * - Roll/Pitch 通过卡尔曼滤波融合加速度计和陀螺仪
 * - Z轴角速度 now_g 经过一阶低通滤波
 ******************************************************************************/

#define RAD_TO_DEG      57.2957795f
#define IMU_DT          0.001f          // 1ms采样周期（PIT0 1ms中断）
#define ALPHA_GYRO      0.3f            // Z轴角速度低通滤波系数（越小越平滑）
#define GYRO_DEADZONE   0.15f           // 角速度死区（度/s），防止静止漂移

// 陀螺仪零偏
static float g_bias_x = 0;
static float g_bias_y = 0;
static float g_bias_z = 0;

// 姿态角输出
float yaw   = 0;
float roll  = 0;
float pitch = 0;

// Z轴角速度（度/s），低通滤波后
float now_g = 0;

// 滤波后的陀螺仪角速度（度/s）
static float gz_filtered = 0;
static float gx_filtered = 0;
static float gy_filtered = 0;

// 卡尔曼滤波器变量（用于Roll和Pitch）
static float k_roll = 0, k_pitch = 0;
static float e_p[2][2] = {{1,0},{0,1}};
static float k_k[2][2] = {{0,0},{0,0}};
static float Q_noise = 0.025f;
static float R_noise = 0.3f;

// 计数器：控制编码器采样分频
static int8 imu_time_cnt = 0;

/**
 * @brief 卡尔曼滤波融合Roll和Pitch
 */
static void kalman_update(float gx_dps, float gy_dps, float ax, float ay, float az)
{
    float v_roll, v_pitch;
    float a_roll, a_pitch;

    // 陀螺仪预测角速度
    v_roll  = gx_dps;
    v_pitch = gy_dps;

    // 状态预测
    float g_roll  = k_roll  + v_roll  * IMU_DT;
    float g_pitch = k_pitch + v_pitch * IMU_DT;

    // 协方差预测
    e_p[0][0] += Q_noise;
    e_p[1][1] += Q_noise;

    // 卡尔曼增益
    k_k[0][0] = e_p[0][0] / (e_p[0][0] + R_noise);
    k_k[1][1] = e_p[1][1] / (e_p[1][1] + R_noise);

    // 加速度计测量角度
    a_roll  = atan2(ay, az) * RAD_TO_DEG;
    a_pitch = -atan(ax / sqrt(az * az + ay * ay)) * RAD_TO_DEG;

    // 卡尔曼更新
    k_roll  = g_roll  + k_k[0][0] * (a_roll  - g_roll);
    k_pitch = g_pitch + k_k[1][1] * (a_pitch - g_pitch);

    // 更新协方差
    e_p[0][0] = (1 - k_k[0][0]) * e_p[0][0];
    e_p[1][1] = (1 - k_k[1][1]) * e_p[1][1];

    roll  = k_roll;
    pitch = k_pitch;
}

/**
 * @brief 陀螺仪零偏校准
 * @note  调用时机：上电后、PIT定时器启动前、机器人静止状态
 *        采集1000次取平均值，耗时约1秒
 */
void offset(void)
{
    int16 n;
    g_bias_x = 0;
    g_bias_y = 0;
    g_bias_z = 0;

    for(n = 0; n < 1000; n++)
    {
        system_delay_ms(1);
        imu660ra_get_gyro();
        g_bias_x += imu660ra_gyro_transition(imu660ra_gyro_x);
        g_bias_y += imu660ra_gyro_transition(imu660ra_gyro_y);
        g_bias_z += imu660ra_gyro_transition(imu660ra_gyro_z);
    }
    g_bias_x /= 1000.0f;
    g_bias_y /= 1000.0f;
    g_bias_z /= 1000.0f;
}

/**
 * @brief 读取IMU数据并更新姿态角
 * @note  在 PIT0 1ms 中断中调用
 */
void get_imu_data(void)
{
    float gx_raw, gy_raw, gz_raw;
    float ax_raw, ay_raw, az_raw;

    // 读取陀螺仪原始数据，转换为度/s
    imu660ra_get_gyro();
    gx_raw = imu660ra_gyro_transition(imu660ra_gyro_x) - g_bias_x;
    gy_raw = imu660ra_gyro_transition(imu660ra_gyro_y) - g_bias_y;
    gz_raw = imu660ra_gyro_transition(imu660ra_gyro_z) - g_bias_z;

    // 一阶低通滤波
    gx_filtered = gx_raw * ALPHA_GYRO + gx_filtered * (1 - ALPHA_GYRO);
    gy_filtered = gy_raw * ALPHA_GYRO + gy_filtered * (1 - ALPHA_GYRO);
    gz_filtered = gz_raw * ALPHA_GYRO + gz_filtered * (1 - ALPHA_GYRO);

    // 读取加速度计数据，转换为g
    imu660ra_get_acc();
    ax_raw = imu660ra_acc_transition(imu660ra_acc_x);
    ay_raw = imu660ra_acc_transition(imu660ra_acc_y);
    az_raw = imu660ra_acc_transition(imu660ra_acc_z);

    // 卡尔曼融合Roll/Pitch
    kalman_update(gx_filtered, gy_filtered, ax_raw, ay_raw, az_raw);

    // Yaw角积分（陀螺仪Z轴），带死区
    if(gz_filtered > GYRO_DEADZONE || gz_filtered < -GYRO_DEADZONE)
    {
        yaw -= gz_filtered * IMU_DT;
    }

    // 限制Yaw角范围 -180 ~ 180
    if(yaw > 180.0f)  yaw -= 360.0f;
    if(yaw < -180.0f) yaw += 360.0f;

    // 每5ms更新一次角速度输出（与编码器采样同步）
    imu_time_cnt++;
    if(imu_time_cnt >= 5)
    {
        imu_time_cnt = 0;
        now_g = gz_filtered;        // 更新当前角速度（度/s）
        get_encoder();              // 读取编码器值
    }
}

/**
 * @brief 航向角清零
 */
void yaw_reset(void)
{
    yaw = 0;
}

/**
 * @brief  1ms中断处理函数
 */
IFX_INTERRUPT(cc60_pit_ch0_isr, 0, CCU6_0_CH0_ISR_PRIORITY)
{
    interrupt_global_enable(0);                     // 开启中断嵌套
    pit_clear_flag(CCU60_CH0);
    get_imu_data();

}

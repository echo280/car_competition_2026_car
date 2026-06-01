/*
 * IMU_jiesuan.c
 *
 * CYT4BB7 port - IMU660RA data acquisition & attitude calculation
 * Kalman filter for Roll/Pitch, gyro integration for Yaw
 * Ported from TC264 car_competition_2026_car/code/IMU_jiesuan.c
 */

#include "zf_common_headfile.h"
#include "math.h"

#define RAD_TO_DEG      57.2957795f
#define IMU_DT          0.001f
#define ALPHA_GYRO      0.3f
#define GYRO_DEADZONE   0.15f

static float g_bias_x = 0;
static float g_bias_y = 0;
static float g_bias_z = 0;

float yaw   = 0;
float roll  = 0;
float pitch = 0;
float now_g = 0;

static float gz_filtered = 0;
static float gx_filtered = 0;
static float gy_filtered = 0;

static float k_roll = 0, k_pitch = 0;
static float e_p[2][2] = {{1, 0}, {0, 1}};
static float k_k[2][2] = {{0, 0}, {0, 0}};
static float Q_noise = 0.025f;
static float R_noise = 0.3f;

static int8 imu_time_cnt = 0;

static void kalman_update(float gx_dps, float gy_dps, float ax, float ay, float az)
{
    float v_roll, v_pitch;
    float a_roll, a_pitch;

    v_roll  = gx_dps;
    v_pitch = gy_dps;

    float g_roll  = k_roll  + v_roll  * IMU_DT;
    float g_pitch = k_pitch + v_pitch * IMU_DT;

    e_p[0][0] += Q_noise;
    e_p[1][1] += Q_noise;

    k_k[0][0] = e_p[0][0] / (e_p[0][0] + R_noise);
    k_k[1][1] = e_p[1][1] / (e_p[1][1] + R_noise);

    a_roll  = atan2(ay, az) * RAD_TO_DEG;
    a_pitch = -atan(ax / sqrt(az * az + ay * ay)) * RAD_TO_DEG;

    k_roll  = g_roll  + k_k[0][0] * (a_roll  - g_roll);
    k_pitch = g_pitch + k_k[1][1] * (a_pitch - g_pitch);

    e_p[0][0] = (1 - k_k[0][0]) * e_p[0][0];
    e_p[1][1] = (1 - k_k[1][1]) * e_p[1][1];

    roll  = k_roll;
    pitch = k_pitch;
}

void offset(void)
{
    int16 n;
    g_bias_x = 0;
    g_bias_y = 0;
    g_bias_z = 0;

    for (n = 0; n < 1000; n++) {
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

void get_imu_data(void)
{
    float gx_raw, gy_raw, gz_raw;
    float ax_raw, ay_raw, az_raw;

    imu660ra_get_gyro();
    gx_raw = imu660ra_gyro_transition(imu660ra_gyro_x) - g_bias_x;
    gy_raw = imu660ra_gyro_transition(imu660ra_gyro_y) - g_bias_y;
    gz_raw = imu660ra_gyro_transition(imu660ra_gyro_z) - g_bias_z;

    gx_filtered = gx_raw * ALPHA_GYRO + gx_filtered * (1 - ALPHA_GYRO);
    gy_filtered = gy_raw * ALPHA_GYRO + gy_filtered * (1 - ALPHA_GYRO);
    gz_filtered = gz_raw * ALPHA_GYRO + gz_filtered * (1 - ALPHA_GYRO);

    imu660ra_get_acc();
    ax_raw = imu660ra_acc_transition(imu660ra_acc_x);
    ay_raw = imu660ra_acc_transition(imu660ra_acc_y);
    az_raw = imu660ra_acc_transition(imu660ra_acc_z);

    kalman_update(gx_filtered, gy_filtered, ax_raw, ay_raw, az_raw);

    if (gz_filtered > GYRO_DEADZONE || gz_filtered < -GYRO_DEADZONE) {
        yaw -= gz_filtered * IMU_DT;
    }

    if (yaw > 180.0f)  yaw -= 360.0f;
    if (yaw < -180.0f) yaw += 360.0f;

    imu_time_cnt++;
    if (imu_time_cnt >= 5) {
        imu_time_cnt = 0;
        now_g = gz_filtered;
        get_encoder();
    }
}

void yaw_reset(void)
{
    yaw = 0;
}

// Note: The PIT_CH0 ISR for 1ms IMU data is in cm7_0_isr.c

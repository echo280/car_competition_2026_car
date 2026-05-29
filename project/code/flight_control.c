/*********************************************************************************************************************
* 文件名称          flight_control
* 功能说明          四轴飞行器姿态模式飞控实现
********************************************************************************************************************/

#include "flight_control.h"
#include "imu_process.h"
#include "pid.h"
#include "lora_receiver.h"
#include "small_driver_uart_control.h"
#include <math.h>

// ==================== 飞控状态 ====================
static uint8  fc_armed       = 0;       // 解锁标志
static uint8  fc_calibrated  = 0;       // IMU 校准完成标志
static float  target_roll    = 0;       // 目标 Roll 角 (rad)
static float  target_pitch   = 0;       // 目标 Pitch 角 (rad)
static float  target_yaw     = 0;       // 目标 Yaw 角 (rad), 累加
static float  base_throttle  = 0;       // 基础油门 (0 ~ 10000)

// 偏航角累加锁（遥控有输入时锁住）
static float  yaw_lock       = 0;
static uint8  yaw_locked     = 0;

// 摇杆中位死区
#define JOYSTICK_DEADZONE     30

// 摇杆 → 角度映射系数
// joystick 范围约 ±1000, 映射到 ±30° = ±0.52 rad
#define JOYSTICK_TO_ANGLE      0.00052f    // 1000 * 0.00052 = 0.52 rad ≈ 30°

// 摇杆 → 角速度映射（Yaw 直接用角速度环）
#define JOYSTICK_TO_YAW_RATE   0.0035f     // 1000 * 0.0035 = 3.5 rad/s ≈ 200°/s

#define DEG_TO_RAD_F            0.0174532925f

//-------------------------------------------------------------------------------------------------------------------
// 函数名称     normalize_radian
// 功能说明     将角度归一化到 [-PI, PI]
//-------------------------------------------------------------------------------------------------------------------
static float normalize_radian(float angle)
{
    const float TWO_PI = 2.0f * 3.14159265f;
    while (angle > 3.14159265f)  angle -= TWO_PI;
    while (angle < -3.14159265f) angle += TWO_PI;
    return angle;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数名称     deadzone
// 功能说明     死区处理
//-------------------------------------------------------------------------------------------------------------------
static float deadzone(float val, float threshold)
{
    if (fabs(val) < threshold) return 0;
    return val;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数名称     flight_control_init
//-------------------------------------------------------------------------------------------------------------------
void flight_control_init(void)
{
    // 重置所有 PID
    PID_Reset(&RollPID);     PID_Reset(&RollRatePID);
    PID_Reset(&PitchPID);    PID_Reset(&PitchRatePID);
    PID_Reset(&YawPID);      PID_Reset(&YawRatePID);

    fc_armed      = 0;
    fc_calibrated = 0;
    target_roll   = 0;
    target_pitch  = 0;
    target_yaw    = 0;
    base_throttle = 0;
    yaw_lock      = 0;
    yaw_locked    = 0;

    // 电调解锁输出零（安全）
    small_driver_set_duty(0, 0, 0, 0);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数名称     flight_control_update
// 功能说明     飞控主循环，在 PIT ISR 中每 5ms 调用一次
//-------------------------------------------------------------------------------------------------------------------
void flight_control_update(float dt)
{
    // ---- 1. LoRa 看门狗 ----
    lora_receiver_feed_watchdog();

    // ---- 1.5 读取 IMU 并更新姿态 ----
    imu_read_data();
    imu_update_attitude(dt);

    // ---- 2. 读取遥控数据 ----
    if (lora_rx_finish_flag)
    {
        lora_rx_finish_flag = 0;

        // 摇杆值（已做死区）
        float joy_pitch = deadzone((float)lora_rx_data.joystick[0], JOYSTICK_DEADZONE);
        float joy_roll  = deadzone((float)lora_rx_data.joystick[1], JOYSTICK_DEADZONE);
        float joy_throt = (float)lora_rx_data.joystick[2];
        float joy_yaw   = deadzone((float)lora_rx_data.joystick[3], JOYSTICK_DEADZONE);

        // 油门：只取正半段（摇杆回中为0, 上推为正）
        if (joy_throt < 0) joy_throt = 0;

        // 目标角度 = 摇杆输入映射（仅姿态模式）
        target_roll  = joy_roll  * JOYSTICK_TO_ANGLE;
        target_pitch = joy_pitch * JOYSTICK_TO_ANGLE;

        // Yaw: 角速度模式，输入直接作为角速度目标
        {
            float yaw_rate_target = joy_yaw * JOYSTICK_TO_YAW_RATE;
            target_yaw += yaw_rate_target * dt;
            target_yaw = normalize_radian(target_yaw);

            if (fabs(joy_yaw) > JOYSTICK_DEADZONE)
            {
                if (!yaw_locked)
                {
                    yaw_lock = target_yaw;
                    yaw_locked = 1;
                }
                // 有输入时锁住不漂移
            }
            else
            {
                yaw_locked = 0;
            }
        }

        // 油门直接映射到 ESC 占空比
        // 油门范围约 0~1000, 映射到 0~ESC_DUTY_MAX
        if (joy_throt > JOYSTICK_DEADZONE)
        {
            base_throttle = joy_throt / 1000.0f * (float)ESC_DUTY_MAX;
            if (base_throttle > (float)ESC_DUTY_MAX) base_throttle = (float)ESC_DUTY_MAX;
        }
        else
        {
            base_throttle = 0;
        }
    }

    // ---- 3. 解锁/上锁逻辑 ----
    // switch_key[0] = 1 → 解锁; switch_key[0] = 0 → 上锁
    uint8 arm_switch = lora_rx_data.switch_key[0];

    if (arm_switch && lora_rx_state_flag && fc_calibrated)
    {
        if (!fc_armed)
        {
            fc_armed = 1;
            // 解锁时记录当前 Yaw 为目标
            target_yaw = imu_data.yaw;
            yaw_lock = target_yaw;

            // 重置 PID 防止突变
            PID_Reset(&RollPID);     PID_Reset(&RollRatePID);
            PID_Reset(&PitchPID);    PID_Reset(&PitchRatePID);
            PID_Reset(&YawPID);      PID_Reset(&YawRatePID);
        }
    }
    else
    {
        if (fc_armed)
        {
            fc_armed = 0;
            base_throttle = 0;
            target_roll  = 0;
            target_pitch = 0;
            PID_Reset(&RollPID);     PID_Reset(&RollRatePID);
            PID_Reset(&PitchPID);    PID_Reset(&PitchRatePID);
            PID_Reset(&YawPID);      PID_Reset(&YawRatePID);
        }
    }

    // ---- 4. 遥控断开 → 自动上锁 ----
    if (!lora_rx_state_flag && fc_armed)
    {
        fc_armed = 0;
        base_throttle = 0;
    }

    // ---- 5. 飞控运算 ----
    int16 m1, m2, m3, m4;

    if (fc_armed)
    {
        // --- 串级 PID ---
        // 角度外环
        PID_Update(&RollPID,  target_roll,  imu_data.roll);
        PID_Update(&PitchPID, target_pitch, imu_data.pitch);

        // Yaw: 直接用角速度内环
        float yaw_error = normalize_radian(target_yaw - imu_data.yaw);
        PID_Update(&YawPID, yaw_error, 0);

        // 角速度内环
        PID_Update(&RollRatePID,  RollPID.output,  imu_data.gyro_x);
        PID_Update(&PitchRatePID, PitchPID.output, imu_data.gyro_y);
        PID_Update(&YawRatePID,   YawPID.output,   imu_data.gyro_z);

        // --- 电机混控 (X字型) ---
        // WHEELTEC 混控公式:
        //   M1 = BASE - Roll - Pitch + Yaw
        //   M2 = BASE + Roll - Pitch - Yaw
        //   M3 = BASE + Roll + Pitch + Yaw
        //   M4 = BASE - Roll + Pitch - Yaw
        float bt = base_throttle;
        m1 = (int16)(bt - RollRatePID.output - PitchRatePID.output + YawRatePID.output);
        m2 = (int16)(bt + RollRatePID.output - PitchRatePID.output - YawRatePID.output);
        m3 = (int16)(bt + RollRatePID.output + PitchRatePID.output + YawRatePID.output);
        m4 = (int16)(bt - RollRatePID.output + PitchRatePID.output - YawRatePID.output);

        // --- 限幅 ---
        if (m1 < ESC_DUTY_MIN) m1 = ESC_DUTY_MIN;
        if (m1 > ESC_DUTY_MAX) m1 = ESC_DUTY_MAX;
        if (m2 < ESC_DUTY_MIN) m2 = ESC_DUTY_MIN;
        if (m2 > ESC_DUTY_MAX) m2 = ESC_DUTY_MAX;
        if (m3 < ESC_DUTY_MIN) m3 = ESC_DUTY_MIN;
        if (m3 > ESC_DUTY_MAX) m3 = ESC_DUTY_MAX;
        if (m4 < ESC_DUTY_MIN) m4 = ESC_DUTY_MIN;
        if (m4 > ESC_DUTY_MAX) m4 = ESC_DUTY_MAX;

        // --- 安全保护：倾角过大自动上锁 ---
        float max_tilt = MAX_TILT_ANGLE_DEG * DEG_TO_RAD_F;
        if (fabs(imu_data.pitch) > max_tilt || fabs(imu_data.roll) > max_tilt)
        {
            fc_armed = 0;
            base_throttle = 0;
            m1 = m2 = m3 = m4 = 0;
        }
    }
    else
    {
        // 未解锁 → 电机全停
        m1 = m2 = m3 = m4 = 0;
    }

    // ---- 6. 发送 ESC 指令 ----
    small_driver_set_duty(m1, m2, m3, m4);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数名称     flight_control_set_calibrated
// 功能说明     外部调用，标记 IMU 校准完成（由 main 在开机校准时调用）
//-------------------------------------------------------------------------------------------------------------------
void flight_control_set_calibrated(void)
{
    fc_calibrated = 1;
}

// ==================== 查询函数 ====================
#define RAD_TO_DEG_F 57.295779513f

float fc_get_target_roll_deg(void)
{
    return target_roll * RAD_TO_DEG_F;
}

float fc_get_target_pitch_deg(void)
{
    return target_pitch * RAD_TO_DEG_F;
}

int16 fc_get_throttle(void)
{
    return (int16)base_throttle;
}

uint8 fc_is_armed(void)
{
    return fc_armed;
}

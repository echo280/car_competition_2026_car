/*********************************************************************************************************************
* 文件名称          pid
* 功能说明          PID 控制器模块实现
* 移植自           WHEELTEC F570 飞控
********************************************************************************************************************/

#include "pid.h"
#include <math.h>

//-------------------------------------------------------------------------------------------------------------------
// 函数名称     PID_Reset
// 功能说明     重置 PID 控制器状态（清空积分、微分、输出）
//-------------------------------------------------------------------------------------------------------------------
void PID_Reset(PIDControllerType_t *pid)
{
    pid->intergral   = 0;
    pid->output      = 0;
    pid->prev_error  = 0;
    pid->derivative  = 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数名称     PID_Update
// 功能说明     更新 PID 控制器（积分分离 + 微分低通滤波 + 输出限幅）
//-------------------------------------------------------------------------------------------------------------------
void PID_Update(PIDControllerType_t *pid, float target, float current)
{
    float error = target - current;

    // 积分分离：仅在误差小于阈值时积累积分
    if (fabs(error) < pid->IntegralThreshold)
        pid->intergral += error;

    // 微分项，一阶低通滤波
    float tmp_derivative = (error - pid->prev_error);
    pid->derivative = pid->alpha * tmp_derivative + (1.0f - pid->alpha) * pid->derivative;
    pid->prev_error = error;

    // 积分限幅
    if (pid->intergral > pid->LimitIntegralMax) pid->intergral = pid->LimitIntegralMax;
    if (pid->intergral < pid->LimitIntegralMin) pid->intergral = pid->LimitIntegralMin;

    // PID 公式
    pid->output = pid->kp * error + pid->ki * pid->intergral + pid->kd * pid->derivative;

    // 输出限幅
    if (pid->output > pid->LimitOutputMax) pid->output = pid->LimitOutputMax;
    if (pid->output < pid->LimitOutputMin) pid->output = pid->LimitOutputMin;
}

// ==================== 姿态角速度内环 (Rate Loop) ====================

// Roll 角速度内环
PIDControllerType_t RollRatePID = {
    .kp = 85.0f,  .ki = 0.0f,  .kd = 0.0f,
    .LimitIntegralMax = 3.5f,   .LimitIntegralMin = -3.5f,
    .LimitOutputMax    = 500.0f, .LimitOutputMin    = -500.0f,
    .IntegralThreshold = 0.35f,  // 20°/s 开始积分
    .alpha = 0.8f,
    .prev_error = 0, .intergral = 0, .derivative = 0, .output = 0
};

// Pitch 角速度内环
PIDControllerType_t PitchRatePID = {
    .kp = 85.0f,  .ki = 0.0f,  .kd = 0.0f,
    .LimitIntegralMax = 3.5f,   .LimitIntegralMin = -3.5f,
    .LimitOutputMax    = 500.0f, .LimitOutputMin    = -500.0f,
    .IntegralThreshold = 0.35f,
    .alpha = 0.8f,
    .prev_error = 0, .intergral = 0, .derivative = 0, .output = 0
};

// Yaw 角速度内环
PIDControllerType_t YawRatePID = {
    .kp = 200.0f, .ki = 0.0f,  .kd = 0.0f,
    .LimitIntegralMax = 1.04f,  .LimitIntegralMin = -1.04f,
    .LimitOutputMax    = 500.0f, .LimitOutputMin    = -500.0f,
    .IntegralThreshold = 0.17f,  // 10°/s 开始积分
    .alpha = 0.8f,
    .prev_error = 0, .intergral = 0, .derivative = 0, .output = 0
};

// ==================== 姿态角度外环 (Angle Loop) ====================

// Roll 角度外环
PIDControllerType_t RollPID = {
    .kp = 4.2f,   .ki = 0.0f,  .kd = 0.0f,
    .LimitIntegralMax = 0.52f,  .LimitIntegralMin = -0.52f,   // ±30°
    .LimitOutputMax    = 1.7f,  .LimitOutputMin    = -1.7f,   // 最大 ±100°/s
    .IntegralThreshold = 0.2f,  // ~10° 开始积分
    .alpha = 0.9f,
    .prev_error = 0, .intergral = 0, .derivative = 0, .output = 0
};

// Pitch 角度外环
PIDControllerType_t PitchPID = {
    .kp = 4.2f,   .ki = 0.0f,  .kd = 0.0f,
    .LimitIntegralMax = 0.52f,  .LimitIntegralMin = -0.52f,
    .LimitOutputMax    = 1.7f,  .LimitOutputMin    = -1.7f,
    .IntegralThreshold = 0.2f,
    .alpha = 0.9f,
    .prev_error = 0, .intergral = 0, .derivative = 0, .output = 0
};

// Yaw 角度外环
PIDControllerType_t YawPID = {
    .kp = 6.0f,   .ki = 0.0f,  .kd = 0.0f,
    .LimitIntegralMax = 0.52f,  .LimitIntegralMin = -0.52f,
    .LimitOutputMax    = 3.7f,  .LimitOutputMin    = -3.7f,
    .IntegralThreshold = 0.2f,
    .alpha = 1.0f,
    .prev_error = 0, .intergral = 0, .derivative = 0, .output = 0
};

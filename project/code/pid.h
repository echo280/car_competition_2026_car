/*********************************************************************************************************************
* 文件名称          pid
* 功能说明          PID 控制器模块
* 移植自           WHEELTEC F570 飞控
********************************************************************************************************************/

#ifndef _PID_H_
#define _PID_H_

typedef struct
{
    float kp;                   // 比例增益
    float ki;                   // 积分增益
    float kd;                   // 微分增益
    float prev_error;           // 上一次误差
    float intergral;            // 积分项累加
    float derivative;           // 微分项
    float output;               // 控制器输出
    float LimitIntegralMax;     // 积分上限
    float LimitIntegralMin;     // 积分下限
    float LimitOutputMax;       // 输出上限
    float LimitOutputMin;       // 输出下限
    float IntegralThreshold;    // 积分分离阈值
    float alpha;                // 微分项一阶低通滤波系数 (0~1)
} PIDControllerType_t;

void PID_Reset(PIDControllerType_t *pid);
void PID_Update(PIDControllerType_t *pid, float target, float current);

// 姿态模式用到的 PID 实例声明
extern PIDControllerType_t RollRatePID, PitchRatePID, YawRatePID;
extern PIDControllerType_t RollPID, PitchPID, YawPID;

#endif

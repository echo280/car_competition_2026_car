/*
 * pid.h
 *
 *  Created on: 2026年4月11日
 *      Author: 86197
 */

#ifndef CODE_PID_H_
#define CODE_PID_H_

#include "zf_common_headfile.h"

//电机PID参数结构体
typedef struct{
    float kp;
    float ki;
    float kd;
    int err;
    int last_err;
    int prev_err;
    int out;
    int pwm_out;
}motor_pid;

typedef struct{
    float kp;
    float ki;
    float kd;
    float err;
    float last_err;
    float prev_err;
    float out;
    float pwm_out;
    int16 xianfu;
}pid1;

typedef struct{
    float kp;
    float ki;
    float kd;
    float err;
    float last_err;
    float err_itg;
    float out;
    int16 xianfu;
}pid2;

typedef struct{

    float Kp;                   // 比例项系数
    float Ki;                   // 积分项系数
    float Kd;                   // 微分项系数

    float Err_Now;              // 当前误差
    float Err_ABS;              // 误差绝对值
    float Err_Last;             // 上次误差
    float Err_Prev;             // 上上次误差
    float Err_Sum;              // 误差累积

    float Output;               // 输出
    int16 Out_Max;              // 输出限幅
    float Out_Last;             // 上次输出

}PIDTypeDef_t;                  // 位置式PID结构体

extern PIDTypeDef_t left_cards_X;
extern PIDTypeDef_t left_cards_Y;
extern PIDTypeDef_t left_cards_A;

extern PIDTypeDef_t right_cards_X;
extern PIDTypeDef_t right_cards_Y;
extern PIDTypeDef_t right_cards_A;

extern PIDTypeDef_t left_ku_X;
extern PIDTypeDef_t left_ku_Y;
extern PIDTypeDef_t left_ku_A;

extern PIDTypeDef_t right_ku_X;
extern PIDTypeDef_t right_ku_Y;
extern PIDTypeDef_t right_ku_A;

extern PIDTypeDef_t track_pid;
extern PIDTypeDef_t jubu_track_pid;

extern int show_pwm[5];
extern pid1 angle_speed_pid;
extern pid2 angle_pid;
extern pid2 weizhi_err;
extern pid2 dingwei_pid_x;
extern pid2 dingwei_pid_y;

extern motor_pid motor_pid_1;
extern motor_pid motor_pid_2;
extern motor_pid motor_pid_3;
extern motor_pid motor_pid_4;
void PID_Init(void);
void speed_c_1(int target,int encoder);
void speed_c_2(int target,int encoder);
void speed_c_3(int target,int encoder);
void speed_c_4(int target,int encoder);

float angle_speed(float target,float r_speed);
int angle(float target,float r_angle);
int err_pid(float target,float err);
//void location_pid(PIDTypeDef_t *p, int tar, int now);






#endif /* CODE_PID_H_ */

/*
 * pid.h
 *
 * CYT4BB7 port - Car motor speed & angle PID controllers
 * Ported from TC264 car_competition_2026_car/code/pid.h
 */

#ifndef CODE_PID_H_
#define CODE_PID_H_

#include "zf_common_headfile.h"

// Incremental PID for motor speed control
typedef struct {
    float kp;
    float ki;
    float kd;
    int err;
    int last_err;
    int prev_err;
    int out;
    int pwm_out;
} motor_pid;

// Position-type PID for angular rate control
typedef struct {
    float kp;
    float ki;
    float kd;
    float err;
    float last_err;
    float prev_err;
    float out;
    float pwm_out;
    int16 xianfu;
} pid1;

// Position-type PID for angle/position control
typedef struct {
    float kp;
    float ki;
    float kd;
    float err;
    float last_err;
    float err_itg;
    float out;
    int16 xianfu;
} pid2;

extern int show_pwm[5];
extern pid1 angle_speed_pid;
extern pid2 angle_pid;
extern pid2 weizhi_err;

extern motor_pid motor_pid_1;
extern motor_pid motor_pid_2;
extern motor_pid motor_pid_3;
extern motor_pid motor_pid_4;

void PID_Init(void);
void speed_c_1(int target, int encoder_val);
void speed_c_2(int target, int encoder_val);
void speed_c_3(int target, int encoder_val);
void speed_c_4(int target, int encoder_val);

float angle_speed(float target, float r_speed);
int angle(float target, float r_angle);
int err_pid(float target, float err);

#endif /* CODE_PID_H_ */

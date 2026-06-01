/*
 * pid.c
 *
 * CYT4BB7 port - Car motor speed & angle PID controllers
 * Ported from TC264 car_competition_2026_car/code/pid.c
 */

#include "pid.h"
#include "motor.h"
#include "encoder.h"
#include "math.h"

// Motor 1~4 PID structs
motor_pid motor_pid_1;
motor_pid motor_pid_2;
motor_pid motor_pid_3;
motor_pid motor_pid_4;

pid1 angle_speed_pid;
pid2 angle_pid  = {3, 0, 1.5, 0, 0, 0, 0, 100};
pid2 weizhi_err = {-4.2, 0, -1.7, 0, 0, 0, 0, 120};

int show_pwm[5] = {0};

// Integer clamp
static int xianfu_int(int date, int max)
{
    if (date > max) date = max;
    else if (date < -max) date = -max;
    return date;
}

// Float clamp
static float xianfu_float(float date, float max)
{
    if (date > max) date = max;
    else if (date < -max) date = -max;
    return date;
}

static float my_abs(float x)
{
    if (x <= 0) x = -x;
    return x;
}

// ============ Motor speed PID (incremental) ============

void speed_c_1(int target, int encoder_val)
{
    motor_pid_1.err = target - encoder_val;
    if (abs(motor_pid_1.err) < 3) motor_pid_1.err = 0;

    motor_pid_1.out = motor_pid_1.kp * (motor_pid_1.err - motor_pid_1.last_err)
                    + motor_pid_1.ki * motor_pid_1.err
                    + motor_pid_1.kd * (motor_pid_1.err - 2 * motor_pid_1.last_err + motor_pid_1.prev_err);
    motor_pid_1.prev_err = motor_pid_1.last_err;
    motor_pid_1.last_err = motor_pid_1.err;

    motor_pid_1.pwm_out += motor_pid_1.out;
    motor_pid_1.pwm_out = xianfu_int(motor_pid_1.pwm_out, 1000);
    go_motor_1(motor_pid_1.pwm_out);
}

void speed_c_2(int target, int encoder_val)
{
    motor_pid_2.err = target - encoder_val;
    if (abs(motor_pid_2.err) < 3) motor_pid_2.err = 0;

    motor_pid_2.out = motor_pid_2.kp * (motor_pid_2.err - motor_pid_2.last_err)
                    + motor_pid_2.ki * motor_pid_2.err
                    + motor_pid_2.kd * (motor_pid_2.err - 2 * motor_pid_2.last_err + motor_pid_2.prev_err);
    motor_pid_2.prev_err = motor_pid_2.last_err;
    motor_pid_2.last_err = motor_pid_2.err;

    motor_pid_2.pwm_out += motor_pid_2.out;
    motor_pid_2.pwm_out = xianfu_int(motor_pid_2.pwm_out, 1000);
    go_motor_2(-motor_pid_2.pwm_out);
}

void speed_c_3(int target, int encoder_val)
{
    motor_pid_3.err = target - encoder_val;
    if (abs(motor_pid_3.err) < 3) motor_pid_3.err = 0;

    motor_pid_3.out = motor_pid_3.kp * (motor_pid_3.err - motor_pid_3.last_err)
                    + motor_pid_3.ki * motor_pid_3.err
                    + motor_pid_3.kd * (motor_pid_3.err - 2 * motor_pid_3.last_err + motor_pid_3.prev_err);
    motor_pid_3.prev_err = motor_pid_3.last_err;
    motor_pid_3.last_err = motor_pid_3.err;

    motor_pid_3.pwm_out += motor_pid_3.out;
    motor_pid_3.pwm_out = xianfu_int(motor_pid_3.pwm_out, 1000);
    go_motor_3(-motor_pid_3.pwm_out);
}

void speed_c_4(int target, int encoder_val)
{
    motor_pid_4.err = target - encoder_val;
    if (abs(motor_pid_4.err) < 3) motor_pid_4.err = 0;

    motor_pid_4.out = motor_pid_4.kp * (motor_pid_4.err - motor_pid_4.last_err)
                    + motor_pid_4.ki * motor_pid_4.err
                    + motor_pid_4.kd * (motor_pid_4.err - 2 * motor_pid_4.last_err + motor_pid_4.prev_err);
    motor_pid_4.prev_err = motor_pid_4.last_err;
    motor_pid_4.last_err = motor_pid_4.err;

    motor_pid_4.pwm_out += motor_pid_4.out;
    motor_pid_4.pwm_out = xianfu_int(motor_pid_4.pwm_out, 1000);
    go_motor_4(motor_pid_4.pwm_out);
}

// ============ Angle rate PID (incremental, position-type output) ============

float angle_speed(float target, float r_speed)
{
    angle_speed_pid.err = target - r_speed;
    if (fabs(angle_speed_pid.err) < 2) angle_speed_pid.err = 0;

    angle_speed_pid.out = angle_speed_pid.kp * (angle_speed_pid.err - angle_speed_pid.last_err)
                        + angle_speed_pid.ki * angle_speed_pid.err
                        + angle_speed_pid.kd * (angle_speed_pid.err - 2 * angle_speed_pid.last_err + angle_speed_pid.prev_err);
    angle_speed_pid.prev_err = angle_speed_pid.last_err;
    angle_speed_pid.last_err = angle_speed_pid.err;

    angle_speed_pid.pwm_out += angle_speed_pid.out;
    angle_speed_pid.pwm_out = xianfu_float(angle_speed_pid.pwm_out, (float)angle_speed_pid.xianfu);
    return angle_speed_pid.pwm_out;
}

// ============ Angle PID (position-type) ============

int angle(float target, float r_angle)
{
    angle_pid.err = target - r_angle;
    angle_pid.err_itg += angle_pid.err;

    angle_pid.out = angle_pid.kp * angle_pid.err
                  + angle_pid.ki * angle_pid.err_itg
                  + angle_pid.kd * (angle_pid.err - angle_pid.last_err);
    angle_pid.last_err = angle_pid.err;

    angle_pid.err_itg = xianfu_float(angle_pid.err_itg, 1500);
    angle_pid.out = xianfu_float(angle_pid.out, 300);

    if (my_abs(angle_pid.out) < 0.1) angle_pid.out = 0;
    return (int)angle_pid.out;
}

// ============ Position/Error PID ============

int err_pid(float target, float err)
{
    weizhi_err.err = target - err;
    weizhi_err.err_itg += weizhi_err.err;

    weizhi_err.out = weizhi_err.kp * weizhi_err.err
                   + weizhi_err.ki * weizhi_err.err_itg
                   + weizhi_err.kd * (weizhi_err.err - weizhi_err.last_err);
    weizhi_err.last_err = weizhi_err.err;

    weizhi_err.err_itg = xianfu_float(weizhi_err.err_itg, 1500);
    weizhi_err.out = xianfu_float(weizhi_err.out, (float)weizhi_err.xianfu);
    return (int)weizhi_err.out;
}

// ============ PID Init ============

void PID_Init(void)
{
    motor_pid_1.kp = -12;
    motor_pid_1.ki = -0.6;
    motor_pid_1.kd = 0;

    motor_pid_2.kp = -1;
    motor_pid_2.ki = -1;
    motor_pid_2.kd = 0;

    motor_pid_3.kp = -1;
    motor_pid_3.ki = -1;
    motor_pid_3.kd = 0;

    motor_pid_4.kp = -12;
    motor_pid_4.ki = -0.6;
    motor_pid_4.kd = 0;
}

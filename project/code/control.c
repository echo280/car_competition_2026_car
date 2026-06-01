/*
 * control.c
 *
 * CYT4BB7 port - Mecanum chassis control (dual-loop PID)
 * Ported from TC264 car_competition_2026_car/code/control.c
 */

#include "control.h"
#include "motor.h"
#include "encoder.h"
#include "pid.h"
#include "IMU_jiesuan.h"
#include "math.h"

int run_timer = 0;

float target_vx = 0;
float target_vy = 0;
float target_angle = 0;
uint8 control_enable = 0;

static float motor_target[4] = {0};

static float clamp_f(float val, float max_val)
{
    if (val > max_val)  return max_val;
    if (val < -max_val) return -max_val;
    return val;
}

static void mecanum_resolve(float vx, float vy, float omega)
{
    // X-configuration mecanum kinematics
    motor_target[0] = vx + vy + omega;  // FL
    motor_target[1] = vx - vy - omega;  // FR
    motor_target[2] = vx - vy + omega;  // RL
    motor_target[3] = vx + vy - omega;  // RR
}

void chassis_control(float vx, float vy, float target_ang)
{
    float omega;

    // Outer loop: angle PID → omega
    omega = (float)angle(target_ang, yaw);

    // Kinematics resolution
    mecanum_resolve(vx, vy, omega);

    // Inner loop: 4-channel speed PID → PWM
    speed_c_1((int)motor_target[0], encoder[0]);
    speed_c_2((int)motor_target[1], encoder[1]);
    speed_c_3((int)motor_target[2], encoder[2]);
    speed_c_4((int)motor_target[3], encoder[3]);
}

void chassis_run(float vx, float vy, float omega)
{
    mecanum_resolve(vx, vy, omega);

    speed_c_1((int)motor_target[0], encoder[0]);
    speed_c_2((int)motor_target[1], encoder[1]);
    speed_c_3((int)motor_target[2], encoder[2]);
    speed_c_4((int)motor_target[3], encoder[3]);
}

void chassis_stop(void)
{
    target_vx = 0;
    target_vy = 0;
    motor_target[0] = 0;
    motor_target[1] = 0;
    motor_target[2] = 0;
    motor_target[3] = 0;
    motor_stop();
}

// Called from PIT_CH1 (10ms) interrupt
void control_handler(void)
{
    if (control_enable) {
        run_timer++;

        if (run_timer < 200) {
            target_vx = 30.0f; target_vy = 0; target_angle = 0;
        } else if (run_timer < 400) {
            target_vx = 0; target_vy = -20.0f; target_angle = 0;
        } else if (run_timer < 450) {
            target_vx = 20.0f; target_vy = 0; target_angle = 0;
        } else if (run_timer < 550) {
            target_vx = 0; target_vy = -20.0f; target_angle = 0;
        } else if (run_timer < 750) {
            target_vx = 20.0f; target_vy = 0; target_angle = 0;
        } else if (run_timer < 1000) {
            target_vx = 0; target_vy = 20.0f; target_angle = 0;
        } else if (run_timer < 1150) {
            target_vx = 20.0f; target_vy = 0; target_angle = 0;
        } else {
            target_vx = 0; target_vy = 0; target_angle = 0;
        }

        chassis_control(target_vx, target_vy, target_angle);
    } else {
        chassis_stop();
    }
}

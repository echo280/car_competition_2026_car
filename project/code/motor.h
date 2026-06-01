/*
 * motor.h
 *
 * CYT4BB7 port - Motor PWM control (4-wheel mecanum)
 * PWM: 17kHz via TCPWM
 * Ported from TC264 car_competition_2026_car/code/motor.h
 */

#ifndef CODE_MOTOR_H_
#define CODE_MOTOR_H_

#include "zf_common_headfile.h"

#define MAX_DUTY  (50)

// CYT4BB7 motor pins (verified against zf_driver_gpio.h + zf_driver_pwm.h)
// Encoder channels (7,20,27,58) reserved — motor PWM avoids these
#define MOTOR1_PWM  (TCPWM_CH24_P09_0)   // P09_0, TCPWM CH24
#define MOTOR1_DIR  (P09_1)              // P09_1
#define MOTOR2_PWM  (TCPWM_CH26_P19_1)   // P19_1, TCPWM CH26
#define MOTOR2_DIR  (P19_4)              // P19_4
#define MOTOR3_PWM  (TCPWM_CH28_P22_6)   // P22_6, TCPWM CH28
#define MOTOR3_DIR  (P22_5)              // P22_5
#define MOTOR4_PWM  (TCPWM_CH30_P20_0)   // P20_0, TCPWM CH30
#define MOTOR4_DIR  (P20_1)              // P20_1

void motor_init(void);
void motor_stop(void);
void go_motor_1(int speed);
void go_motor_2(int speed);
void go_motor_3(int speed);
void go_motor_4(int speed);

#endif /* CODE_MOTOR_H_ */

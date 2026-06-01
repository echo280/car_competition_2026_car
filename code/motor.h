/*
 * motor.h
 *
 *  Created on: 2025年10月8日
 *      Author: 86197
 */

#ifndef CODE_MOTOR_H_
#define CODE_MOTOR_H_

//宏定义
#define MAX_DUTY                         (50)
//电机宏定义
#define MOTOR1_PWM (ATOM0_CH5_P02_5)
#define MOTOR1_DIR (P02_4)
#define MOTOR2_PWM (ATOM0_CH7_P02_7)
#define MOTOR2_DIR (P02_6)
#define MOTOR3_PWM (ATOM0_CH3_P21_5)
#define MOTOR3_DIR (P21_4)
#define MOTOR4_PWM (ATOM0_CH1_P21_3)
#define MOTOR4_DIR (P21_2)

//函数声明
void motor_int(void);
void motor_stop(void);
void go_motor_1(int speed);
void go_motor_4(int speed);
void go_motor_2(int speed);
void go_motor_3(int speed);

#endif /* CODE_MOTOR_H_ */

/*
 * motor.c
 *
 *  Created on: 2025年10月8日
 *      Author: 86197
 */
#include "zf_common_headfile.h"
#include "motor.h"

//电机初始化
void motor_init(void){
    gpio_init(MOTOR1_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);
      pwm_init(MOTOR1_PWM, 17000, 0);

    gpio_init(MOTOR2_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);
      pwm_init(MOTOR2_PWM, 17000, 0);

    gpio_init(MOTOR3_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);
      pwm_init(MOTOR3_PWM, 17000, 0);

    gpio_init(MOTOR4_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);
      pwm_init(MOTOR4_PWM, 17000, 0);
}

//电机 失能（停止）
void motor_stop(void)
{
    pwm_set_duty(MOTOR1_PWM, 0);
    pwm_set_duty(MOTOR2_PWM, 0);
    pwm_set_duty(MOTOR3_PWM, 0);
    pwm_set_duty(MOTOR4_PWM, 0);
}

//左后电机驱动
void go_motor_2(int speed)
{
    if(speed>0)
    {
        gpio_set_level(MOTOR2_DIR, GPIO_LOW);
        pwm_set_duty(MOTOR2_PWM, speed);
    }
    else
    {
        gpio_set_level(MOTOR2_DIR, GPIO_HIGH);
        pwm_set_duty(MOTOR2_PWM, -speed);
    }

}

//左前电机驱动
void go_motor_1(int speed)
{
    if(speed>0)
    {
        gpio_set_level(MOTOR1_DIR, GPIO_HIGH);
        pwm_set_duty(MOTOR1_PWM, speed);
    }
    else
    {
        gpio_set_level(MOTOR1_DIR, GPIO_LOW);
        pwm_set_duty(MOTOR1_PWM, -speed);
    }
}

//右后电机驱动
void go_motor_3(int speed)
{
    if(speed>0)
    {
        gpio_set_level(MOTOR3_DIR, GPIO_LOW);
        pwm_set_duty(MOTOR3_PWM, speed);
    }
    else
    {
        gpio_set_level(MOTOR3_DIR, GPIO_HIGH);
        pwm_set_duty(MOTOR3_PWM, -speed);
    }
}

//左后电机驱动
void go_motor_4(int speed)
{
    if(speed>0)
    {
        gpio_set_level(MOTOR4_DIR, GPIO_HIGH);
        pwm_set_duty(MOTOR4_PWM, speed);
    }
    else
    {
        gpio_set_level(MOTOR4_DIR, GPIO_LOW);
        pwm_set_duty(MOTOR4_PWM, -speed);
    }
}

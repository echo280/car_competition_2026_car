/*
 * control.c
 *
 *  Created on: 2026年4月11日
 *      Author: 86197
 */

#include "control.h"
#include "motor.h"
#include "encoder.h"
#include "pid.h"
#include "imu_jiesuan.h"
#include "math.h"

int run_timer;
/*******************************************************************************
 * 麦克纳姆轮底盘控制实现
 *
 * 麦轮运动学（X型安装）：
 *
 *      电机1(前左)    电机2(前右)
 *         \\            //
 *          \\          //
 *           +--------+
 *           |        |
 *           | 底 盘  |
 *           |        |
 *           +--------+
 *          //          \\
 *         //            \\
 *      电机3(后左)    电机4(后右)
 *
 *   motor1_speed =  vx - vy - omega
 *   motor2_speed =  vx + vy + omega
 *   motor3_speed =  vx + vy - omega
 *   motor4_speed =  vx - vy + omega
 *
 * 控制架构：
 *   外环 - 角度环（位置式PID）：target_angle → omega
 *   内环 - 速度环（增量式PID）：target_speed → PWM
 ******************************************************************************/

// ============ 全局控制变量 ============
float target_vx = 0;               // 目标前进速度
float target_vy = 0;               // 目标横移速度
float target_angle = 0;             // 目标航向角（度）
uint8 control_enable = 0;          // 控制使能标志

// ============ 4个电机的目标速度 ============
static float motor_target[4] = {0};

// ============ 限幅函数 ============
static float clamp_f(float val, float max_val)
{
    if(val > max_val)  return max_val;
    if(val < -max_val) return -max_val;
    return val;
}

/*******************************************************************************
 * @brief 麦轮运动学解算
 * @param vx     前进速度
 * @param vy     横移速度
 * @param omega  旋转速度
 * @note  将底盘速度分解到4个电机的目标转速
 ******************************************************************************/

static void mecanum_resolve(float vx, float vy, float omega)
{
    // 标准 X型 麦轮解算
        motor_target[0] = vx + vy + omega;   // 1.左前
        motor_target[1] = vx - vy - omega;   // 2.右前
        motor_target[2] = vx - vy + omega;   // 3.左后
        motor_target[3] = vx + vy - omega;   // 4.右后
}

/*******************************************************************************
 * @brief 底盘运动控制（带角度闭环）
 * @param vx     前进速度分量
 * @param vy     横移速度分量
 * @param target 目标航向角（度）
 ******************************************************************************/
void chassis_control(float vx, float vy, float target_ang)
{



    float omega;

    // 角度环：位置式PID
    // 输入：目标角度 和 当前yaw角
    // 输出：旋转速度分量 omega
    omega = (float)angle(target_ang, yaw);
   // omega = 10;
    // 角速度环：增量式PID（角速度内环，可选）
    // omega = angle_speed(omega, now_g);

    // 麦轮运动学解算
    mecanum_resolve(vx, vy, omega);

    // 4路电机速度PID闭环
    speed_c_1((int)motor_target[0], encoder[0]);
    speed_c_2((int)motor_target[1], encoder[1]);
    speed_c_3((int)motor_target[2], encoder[2]);
    speed_c_4((int)motor_target[3], encoder[3]);

//    speed_c_1(20, encoder[0]);
//    speed_c_2(20, encoder[1]);
//    speed_c_3(20, encoder[2]);
//    speed_c_4(20, encoder[3]);
}

/*******************************************************************************
 * @brief 底盘运动控制（直接指定角速度，不经角度环）
 * @param vx     前进速度分量
 * @param vy     横移速度分量
 * @param omega  旋转速度分量
 ******************************************************************************/
void chassis_run(float vx, float vy, float omega)
{
    // 麦轮运动学解算
    mecanum_resolve(vx, vy, omega);

    // 4路电机速度PID闭环
    speed_c_1((int)motor_target[0], encoder[0]);
    speed_c_2((int)motor_target[1], encoder[1]);
    speed_c_3((int)motor_target[2], encoder[2]);
    speed_c_4((int)motor_target[3], encoder[3]);
}

/*******************************************************************************
 * @brief 底盘急停
 ******************************************************************************/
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

/*******************************************************************************
 * @brief 控制主函数（在PIT3 10ms中断中调用）
 *
 * 调用链：
 *   PIT3中断(10ms) → control_handler()
 *                       ├→ chassis_control()   // 带角度环
 *                       │    ├→ angle()         // 角度PID → omega
 *                       │    ├→ mecanum_resolve()  // 运动学解算
 *                       │    └→ speed_c_1~4()   // 速度PID → PWM
 *                       └→ 或 chassis_run()     // 不带角度环
 *
 *   PIT0中断(1ms)  → pit0_handler()
 *                       └→ get_imu_data()       // IMU数据采集+Yaw积分
 *                            └→ get_encoder()   // 编码器采集(每5ms)
 ******************************************************************************/
void control_handler(void)
{
    if(control_enable)
    {
        run_timer++;
            if(run_timer<200) // 进门
            {
                target_vx=30.0f; target_vy=0; target_angle=0; // 直走
            }
            else if(run_timer<400)//左边
            {
                // 45度斜跑，vx=30*cos(45)=21.2, vy=30*sin(45)=21.2
//                target_vx=21.2f; target_vy=21.2f; target_angle=0;
                target_vx=0; target_vy=-20.0f; target_angle=0;
            }
            else if(run_timer<450)//前进一点
            {
                // 45度斜跑，vx=30*cos(45)=21.2, vy=30*sin(45)=21.2
//                target_vx=21.2f; target_vy=21.2f; target_angle=0;
                target_vx=20.0f; target_vy=0; target_angle=0;
            }
            else if(run_timer<550)//左边走
            {
                // 45度斜跑，vx=30*cos(45)=21.2, vy=30*sin(45)=21.2
//                target_vx=21.2f; target_vy=21.2f; target_angle=0;
                target_vx=0; target_vy=-20.0f; target_angle=0;
            }
            else if(run_timer<750)//直走
            {
                // 45度斜跑，vx=30*cos(45)=21.2, vy=30*sin(45)=21.2
//                target_vx=21.2f; target_vy=21.2f; target_angle=0;
                target_vx=20.0f; target_vy=0; target_angle=0;
            }
            else if(run_timer<1000)//右边
            {
                // 45度斜跑，vx=30*cos(45)=21.2, vy=30*sin(45)=21.2
//                target_vx=21.2f; target_vy=21.2f; target_angle=0;
                target_vx=0; target_vy=20.0f; target_angle=0;
            }
            else if(run_timer<1150)//出去
            {
                // 45度斜跑，vx=30*cos(45)=21.2, vy=30*sin(45)=21.2
//                target_vx=21.2f; target_vy=21.2f; target_angle=0;
                target_vx=20.0f; target_vy=0; target_angle=0;
            }
            else // 停止
            {
                target_vx=0; target_vy=0; target_angle=0;
            }
        chassis_control(target_vx, target_vy, target_angle);

    }
    else
    {
        chassis_stop();
    }
}




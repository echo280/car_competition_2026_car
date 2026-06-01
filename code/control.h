/*
 * control.h
 *
 *  Created on: 2026年4月11日
 *      Author: 86197
 */

#ifndef CODE_CONTROL_H_
#define CODE_CONTROL_H_


#include "zf_common_headfile.h"

/*******************************************************************************
 * 麦克纳姆轮底盘控制
 *
 * 控制架构：
 *   外环：角度环（位置式PID）—— 目标航向角 → 输出角速度分量 omega
 *   内环：速度环（增量式PID）—— 目标转速 → 输出PWM给电机
 *
 * 接口函数：
 *   chassis_control(vx, vy, target_angle)
 *     vx: 前进方向速度（编码器单位）正=前进
 *     vy: 横向速度（编码器单位）正=右移
 *     target_angle: 目标航向角（度）
 *
 *   chassis_run(vx, vy, omega)
 *     不经过角度环，直接指定旋转角速度分量
 *
 * 调用位置：在 PIT3 10ms定时中断中调用
 ******************************************************************************/

// ============ 目标速度设置 ============
extern float target_vx;            // 目标前进速度
extern float target_vy;            // 目标横移速度
extern float target_angle;         // 目标航向角（度）
extern uint8 control_enable;       // 控制使能标志

// ============ 底盘控制函数 ============

/**
 * @brief 底盘运动控制（带角度闭环）
 * @param vx     前进速度分量（编码器单位），正=前进
 * @param vy     横移速度分量（编码器单位），正=右移
 * @param angle  目标航向角（度）
 */
void chassis_control(float vx, float vy, float angle);

/**
 * @brief 底盘运动控制（直接指定角速度，无角度闭环）
 * @param vx     前进速度分量
 * @param vy     横移速度分量
 * @param omega  旋转速度分量（编码器单位），正=逆时针
 */
void chassis_run(float vx, float vy, float omega);

/**
 * @brief 底盘急停
 */
void chassis_stop(void);

/**
 * @brief 控制函数（在10ms PIT3中断中调用）
 */
void control_handler(void);


#endif /* CODE_CONTROL_H_ */

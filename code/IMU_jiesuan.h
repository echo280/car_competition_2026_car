/*
 * IMU_jiesuan.h
 *
 *  Created on: 2026年4月11日
 *      Author: 86197
 */

#ifndef CODE_IMU_JIESUAN_H_
#define CODE_IMU_JIESUAN_H_


extern float yaw;           // 航向角（度）
extern float now_g;          // 当前Z轴角速度（度/s），低通滤波后
extern float roll, pitch;   // 横滚角、俯仰角（度）

void offset(void);          // 陀螺仪零偏校准（上电静止时调用）
void get_imu_data(void);    // 读取IMU数据（在1ms中断中调用）
void yaw_reset(void);       // 航向角清零



#endif /* CODE_IMU_JIESUAN_H_ */

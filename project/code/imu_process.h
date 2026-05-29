/*********************************************************************************************************************
* 文件名称          imu_process
* 功能说明          IMU660RB陀螺仪数据读取与处理模块
* 创建日期          2026-03-07
********************************************************************************************************************/

#ifndef _IMU_PROCESS_H_
#define _IMU_PROCESS_H_

#include "zf_common_typedef.h"

// IMU数据结构体
typedef struct
{
    // 角速度和加速度原始数据
    int16 gyro_x_raw;
    int16 gyro_y_raw;
    int16 gyro_z_raw;
    int16 acc_x_raw;
    int16 acc_y_raw;
    int16 acc_z_raw;

    // 转换后的实际物理量
    float gyro_x;           // 角速度 单位: °/s
    float gyro_y;
    float gyro_z;
    float acc_x;            // 加速度 单位: g
    float acc_y;
    float acc_z;

    // 零漂校准值
    float gyro_x_offset;
    float gyro_y_offset;
    float gyro_z_offset;

    // 六面校准参数（加速度计）                                                                                                                                                                                       
    float acc_x_offset;     // 加速度计零偏                                                                                                                                                                           
    float acc_y_offset;                                                                                                                                                                                               
    float acc_z_offset;                                                                                                                                                                                               
    float acc_x_scale;      // 加速度计灵敏度系数                                                                                                                                                                     
    float acc_y_scale;                                                                                                                                                                                                
    float acc_z_scale;  
    
    // 姿态角（通过互补滤波计算）                                                                                                                                                                                     
    float pitch;            // 俯仰角 单位: rad                                                                                                                                                                       
    float roll;             // 横滚角 单位: rad                                                                                                                                                                       
    float yaw;              // 偏航角 单位: rad                                                                                                                                                                       

    // 姿态角（角度制）                                                                                                                                                                                     
    float pitch_deg;        // 俯仰角 单位: °                                                                                                                                                                         
    float roll_deg;         // 横滚角 单位: °                                                                                                                                                                         
    float yaw_deg;          // 偏航角 单位: °                                                                                                                                                                         
         

} imu_data_t;

// 全局IMU数据
extern imu_data_t imu_data;

// 函数声明
uint8 imu_process_init(void);                      // 初始化IMU处理模块
void imu_read_data(void);                          // 读取IMU原始数据
void imu_calibrate_gyro(uint16 sample_count);      // 陀螺仪零漂校准
void imu_update_attitude(float dt);                // 更新姿态角（Mahony互补滤波，dt为时间间隔，单位：秒）                                                                                                            
void imu_reset_attitude(void);                     // 重置姿态角（将当前姿态设为零点）
void imu_process_task(void);                       // IMU处理任务（周期调用）

// void imu_six_side_calibration(void);            // 六面校准主函数 
// void imu_apply_six_side_calibration(void);      // 应用六面校准参数 

#endif

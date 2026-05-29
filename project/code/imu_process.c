/*********************************************************************************************************************
* CYT4BB Imu process Interface
* 文件名称          imu_process
* 功能说明          IMU660RB陀螺仪数据读取与处理模块
* 作者              J
* 版本信息          v1.0
* 创建日期          2026-03-06
********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "zf_device_imu660rb.h"
#include "imu_process.h"
#include <math.h>

// 全局IMU数据
imu_data_t imu_data = {0};

// 静态变量
static uint8 imu_calibrated = 0;        // 校准标志

// Mahony 互补滤波参数
#define Kp 2.0f                         // 比例增益，控制加速度计修正陀螺仪的强度
#define Ki 0.005f                       // 积分增益，消除陀螺仪零漂
#define DEG_TO_RAD 0.017453292519943295f  // π/180
#define RAD_TO_DEG 57.29577951308232f     // 180/π

// 四元数姿态表示
static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;

// 误差积分累加器
static float eInt[3] = {0.0f, 0.0f, 0.0f};

// 零点姿态角（用于减去开机时的初始角度）
static float zero_roll = 0.0f;
static float zero_pitch = 0.0f;
static float zero_yaw = 0.0f;

//-------------------------------------------------------------------------------------------------------------------
// 函数名称     imu_process_init
// 功能说明     初始化IMU处理模块
// 参数说明     void
// 返回参数     uint8           0-成功 1-失败
// 使用示例     imu_process_init();
// 备注信息     复用逐飞库的imu660rb_init函数
//-------------------------------------------------------------------------------------------------------------------
uint8 imu_process_init(void)
{
    uint8 result = imu660rb_init();

    //0-成功 1-失败
    if(result == 0)
    {
        // 初始化数据结构
        imu_data.gyro_x_offset = 0.0f;
        imu_data.gyro_y_offset = 0.0f;
        imu_data.gyro_z_offset = 0.0f;
        imu_data.pitch = 0.0f;
        imu_data.roll = 0.0f;
        imu_data.yaw = 0.0f;
        imu_data.pitch_deg = 0.0f;
        imu_data.roll_deg = 0.0f;
        imu_data.yaw_deg = 0.0f;

        // 初始化四元数和误差积分
        q0 = 1.0f;
        q1 = 0.0f;
        q2 = 0.0f;
        q3 = 0.0f;
        eInt[0] = 0.0f;
        eInt[1] = 0.0f;
        eInt[2] = 0.0f;

        zero_roll = 0.0f;
        zero_pitch = 0.0f;
        zero_yaw = 0.0f;

        imu_calibrated = 0;
    }

    return result;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数名称     imu_read_data
// 功能说明     读取IMU原始数据并转换为实际物理量
// 参数说明     void
// 返回参数     void
// 使用示例     imu_read_data();
// 备注信息     复用逐飞库的读取和转换函数
//-------------------------------------------------------------------------------------------------------------------
void imu_read_data(void)
{
    // 读取陀螺仪原始数据
    imu660rb_get_gyro();
    imu_data.gyro_x_raw = imu660rb_gyro_x;
    imu_data.gyro_y_raw = imu660rb_gyro_y;
    imu_data.gyro_z_raw = imu660rb_gyro_z;

    // 读取加速度计原始数据
    imu660rb_get_acc();
    imu_data.acc_x_raw = imu660rb_acc_x;
    imu_data.acc_y_raw = imu660rb_acc_y;
    imu_data.acc_z_raw = imu660rb_acc_z;

    // 转换为实际物理量
    imu_data.gyro_x = imu660rb_gyro_transition(imu_data.gyro_x_raw);
    imu_data.gyro_y = imu660rb_gyro_transition(imu_data.gyro_y_raw);
    imu_data.gyro_z = imu660rb_gyro_transition(imu_data.gyro_z_raw);

    imu_data.acc_x = imu660rb_acc_transition(imu_data.acc_x_raw);
    imu_data.acc_y = imu660rb_acc_transition(imu_data.acc_y_raw);
    imu_data.acc_z = imu660rb_acc_transition(imu_data.acc_z_raw);

    // 应用零漂校准
    if(imu_calibrated)
    {
        imu_data.gyro_x -= imu_data.gyro_x_offset;
        imu_data.gyro_y -= imu_data.gyro_y_offset;
        imu_data.gyro_z -= imu_data.gyro_z_offset;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数名称     imu_calibrate_gyro
// 功能说明     陀螺仪零漂校准
// 参数说明     sample_count    采样次数
// 返回参数     void
// 使用示例     imu_calibrate_gyro(200);
// 备注信息     校准时请保持IMU静止，采样次数越多校准越准确
//-------------------------------------------------------------------------------------------------------------------
void imu_calibrate_gyro(uint16 sample_count)
{
    float sum_x = 0.0f;
    float sum_y = 0.0f;
    float sum_z = 0.0f;

    for(uint16 i = 0; i < sample_count; i++)
    {
        // 读取陀螺仪数据
        imu660rb_get_gyro();

        // 转换为实际物理量
        sum_x += imu660rb_gyro_transition(imu660rb_gyro_x);
        sum_y += imu660rb_gyro_transition(imu660rb_gyro_y);
        sum_z += imu660rb_gyro_transition(imu660rb_gyro_z);

        system_delay_ms(5);  // 延时5ms
    }

    // 计算平均值作为零漂
    imu_data.gyro_x_offset = sum_x / sample_count;
    imu_data.gyro_y_offset = sum_y / sample_count;
    imu_data.gyro_z_offset = sum_z / sample_count;

    imu_calibrated = 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数名称     Q_rsqrt
// 功能说明     快速平方根倒数算法（Quake III 算法）
// 参数说明     number          输入数值
// 返回参数     float           1/sqrt(number)
// 使用示例     float inv_sqrt = Q_rsqrt(x);
// 备注信息     用于向量归一化，比标准库的 1/sqrtf() 快约4倍
//-------------------------------------------------------------------------------------------------------------------
static float Q_rsqrt(float number)
{
    long i;
    float x2, y;
    const float threehalfs = 1.5f;

    x2 = number * 0.5f;
    y  = number;
    i  = *(long *)&y;
    i  = 0x5f3759df - (i >> 1);
    y  = *(float *)&i;
    y  = y * (threehalfs - (x2 * y * y));
    // y  = y * (threehalfs - (x2 * y * y));  // 第二次迭代，可提高精度

    return y;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数名称     imu_update_attitude
// 功能说明     更新姿态角（Mahony 互补滤波：陀螺仪 + 加速度计）
// 参数说明     dt              时间间隔（单位：秒）
// 返回参数     void
// 使用示例     imu_update_attitude(0.005f);  // 5ms调用一次（200Hz）
// 备注信息     使用四元数表示姿态，融合陀螺仪和加速度计数据，精度远高于简单积分
//-------------------------------------------------------------------------------------------------------------------
void imu_update_attitude(float dt)
{
    float norm;
    float vx, vy, vz;           // 估算的重力向量
    float ex, ey, ez;           // 误差向量
    float q0_t, q1_t, q2_t, q3_t; // 四元数变化量
    float halftime = dt * 0.5f; // dt/2，用于四元数微分方程

    // 提取陀螺仪数据（转换为弧度制）
    float gx = imu_data.gyro_x * DEG_TO_RAD;
    float gy = imu_data.gyro_y * DEG_TO_RAD;
    float gz = imu_data.gyro_z * DEG_TO_RAD;

    // 提取加速度计数据
    float ax = imu_data.acc_x;
    float ay = imu_data.acc_y;
    float az = imu_data.acc_z;

    // 预先计算四元数乘积，减少重复计算
    float q0q0 = q0 * q0;
    float q0q1 = q0 * q1;
    float q0q2 = q0 * q2;
    float q0q3 = q0 * q3;
    float q1q1 = q1 * q1;
    float q1q2 = q1 * q2;
    float q1q3 = q1 * q3;
    float q2q2 = q2 * q2;
    float q2q3 = q2 * q3;
    float q3q3 = q3 * q3;

    // 【估算重力方向】
    // 根据当前四元数姿态，反推出机体坐标系下的重力向量
    vx = 2.0f * (q1q3 - q0q2);
    vy = 2.0f * (q0q1 + q2q3);
    vz = 1.0f - 2.0f * (q1q1 + q2q2);

    // 【加速度计数据归一化】
    // 将加速度计测得的向量归一化为单位向量
    norm = Q_rsqrt(ax * ax + ay * ay + az * az);
    ax *= norm;
    ay *= norm;
    az *= norm;

    // 【计算误差】
    // 估算重力向量与实际测量重力向量的叉乘，得到姿态误差
    ex = ay * vz - az * vy;
    ey = az * vx - ax * vz;
    ez = ax * vy - ay * vx;

    // 【PI 误差补偿】
    // 积分误差，消除陀螺仪零漂
    eInt[0] += ex * dt;
    eInt[1] += ey * dt;
    eInt[2] += ez * dt;

    // 使用比例和积分修正陀螺仪角速度
    gx += Kp * ex + Ki * eInt[0];
    gy += Kp * ey + Ki * eInt[1];
    gz += Kp * ez + Ki * eInt[2];

    // 【步骤 5：更新四元数】
    // 四元数微分方程：dq/dt = 0.5 * q ⊗ ω
    q0_t = (-q1 * gx - q2 * gy - q3 * gz) * halftime;
    q1_t = ( q0 * gx + q2 * gz - q3 * gy) * halftime;
    q2_t = ( q0 * gy - q1 * gz + q3 * gx) * halftime;
    q3_t = ( q0 * gz + q1 * gy - q2 * gx) * halftime;

    // 一阶龙格-库塔积分
    q0 += q0_t;
    q1 += q1_t;
    q2 += q2_t;
    q3 += q3_t;

    // 【步骤 6：四元数归一化】
    // 防止积分误差导致四元数"膨胀"
    norm = Q_rsqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= norm;
    q1 *= norm;
    q2 *= norm;
    q3 *= norm;

    // 【四元数转欧拉角】
    // 转换为 Roll、Pitch、Yaw（弧度制）
    imu_data.roll  = atan2f(2.0f * q2 * q3 + 2.0f * q0 * q1, -2.0f * q1 * q1 - 2.0f * q2 * q2 + 1.0f);
    imu_data.pitch = asinf(-2.0f * q1 * q3 + 2.0f * q0 * q2);
    imu_data.yaw   = atan2f(2.0f * (q1 * q2 + q0 * q3), q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3);

    // 减去零点姿态角
    imu_data.roll  -= zero_roll;
    imu_data.pitch -= zero_pitch;
    imu_data.yaw   -= zero_yaw;

    // 转换为角度制（方便使用）
    imu_data.roll_deg  = imu_data.roll  * RAD_TO_DEG;
    imu_data.pitch_deg = imu_data.pitch * RAD_TO_DEG;
    imu_data.yaw_deg   = imu_data.yaw   * RAD_TO_DEG;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数名称     imu_reset_attitude
// 功能说明     重置姿态角（将当前姿态设为零点）
// 参数说明     void
// 返回参数     void
// 使用示例     imu_reset_attitude();
// 备注信息     用于开机校准或重新设定姿态零点
//-------------------------------------------------------------------------------------------------------------------
void imu_reset_attitude(void)
{
    zero_roll  = imu_data.roll;
    zero_pitch = imu_data.pitch;
    zero_yaw   = imu_data.yaw;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数名称     imu_process_task
// 功能说明     IMU处理任务
// 参数说明     void
// 返回参数     void
// 使用示例     在主循环中周期调用
// 备注信息     建议调用周期10ms
//-------------------------------------------------------------------------------------------------------------------
void imu_process_task(void)
{
    // 固定时间间隔 5ms = 200Hz
    // 调用者需保证以 5ms 周期调用本函数（用 system_delay_ms(5) 或 PIT 定时中断）
    const float dt = 0.005f;

    // 读取IMU数据
    imu_read_data();

    // 更新姿态角
    imu_update_attitude(dt);
}

/*********************************************************************************************************************                                                                                               
* 六面校准（默认注释，需要时取消注释）                                                                                                                                                                          
*                                                                                                                                                                                                                   
* 六面校准原理：                                                                                                                                                                                                    
* 1. 将IMU分别放置在6个面（X+, X-, Y+, Y-, Z+, Z-）上，每个面静止采集数据                                                                                                                                           
* 2. 理论上，每个轴在正面和负面时，加速度计应该读取 +1g 和 -1g                                                                                                                                                      
* 3. 通过6个面的数据，可以计算出每个轴的零偏和灵敏度系数                                                                                                                                                            
*                                                                                                                                                                                                                   
* 校准步骤：                                                                                                                                                                                                        
* 1. 将IMU水平放置（Z轴向上），按提示操作                                                                                                                                                                           
* 2. 依次将IMU放置在6个面上，每个面保持静止3秒                                                                                                                                                                      
* 3. 校准完成后，参数会自动保存到imu_data结构体中                                                                                                                                                                   
*                                                                                                                                                                                                                   
* 使用方法：                                                                                                                                                                                                        
* 1. 取消下面代码的注释                                                                                                                                                                                             
* 2. 在主程序中调用 imu_six_side_calibration() 进行校准                                                                                                                                                             
* 3. 校准完成后，在 imu_read_data() 中调用 imu_apply_six_side_calibration() 应用校准                                                                                                                                
* ********************************************************************************************************************/ 

#if 0  // 将此处改为 #if 1 以启用六面校准功能                                                                                                                                                                        
                                                                                                                                                                                                                     
//-------------------------------------------------------------------------------------------------------------------                                                                                                
// 函数名称     imu_six_side_calibration                                                                                                                                                                             
// 功能说明     六面校准主函数                                                                                                                                                                                       
// 参数说明     void                                                                                                                                                                                                 
// 返回参数     void                                                                                                                                                                                                 
// 使用示例     imu_six_side_calibration();                                                                                                                                                                          
// 备注信息     校准过程需要用户交互，按照提示将IMU放置在6个面上                                                                                                                                                     
//-------------------------------------------------------------------------------------------------------------------                                                                                                
void imu_six_side_calibration(void)                                                                                                                                                                                  
{                                                                                                                                                                                                                    
    const char* face_names[6] = {                                                                                                                                                                                    
        "Z+ (Z轴向上，水平放置)",                                                                                                                                                                                    
        "Z- (Z轴向下，倒置)",                                                                                                                                                                                        
        "X+ (X轴向上)",                                                                                                                                                                                              
        "X- (X轴向下)",                                                                                                                                                                                              
        "Y+ (Y轴向上)",                                                                                                                                                                                              
        "Y- (Y轴向下)"                                                                                                                                                                                               
    };                                                                                                                                                                                                               
                                                                                                                                                                                                                     
    float acc_data[6][3] = {0};  // 存储6个面的加速度数据 [面][轴]                                                                                                                                                   
    const uint16 sample_count = 500;  // 每个面采样500次                                                                                                                                                             
                                                                                                                                                                                                                     
    printf("========== IMU六面校准开始 ==========\r\n");                                                                                                                                                             
    printf("请按照提示将IMU放置在指定面上，每个面保持静止\r\n\r\n");                                                                                                                                                 
                                                                                                                                                                                                                     
    for(uint8 face = 0; face < 6; face++)                                                                                                                                                                            
    {                                                                                                                                                                                                                
        printf("请将IMU放置在: %s\r\n", face_names[face]);                                                                                                                                                           
        printf("放置好后，按任意键开始采集...\r\n");                                                                                                                                                                 
                                                                                                                                                                                                                     
        // 等待用户按键（这里需要根据你的系统实现按键检测）                                                                                                                                                          
        // 示例：while(!key_pressed()) { system_delay_ms(10); }                                                                                                                                                      
        system_delay_ms(3000);  // 简化处理：延时3秒                                                                                                                                                                 
                                                                                                                                                                                                                     
        printf("正在采集数据...\r\n");                                                                                                                                                                               
                                                                                                                                                                                                                     
        float sum_x = 0.0f, sum_y = 0.0f, sum_z = 0.0f;                                                                                                                                                              
                                                                                                                                                                                                                     
        for(uint16 i = 0; i < sample_count; i++)                                                                                                                                                                     
        {                                                                                                                                                                                                            
            imu660rb_get_acc();                                                                                                                                                                                      
            sum_x += imu660rb_acc_transition(imu660rb_acc_x);                                                                                                                                                        
            sum_y += imu660rb_acc_transition(imu660rb_acc_y);                                                                                                                                                        
            sum_z += imu660rb_acc_transition(imu660rb_acc_z);                                                                                                                                                        
            system_delay_ms(5);                                                                                                                                                                                      
        }                                                                                                                                                                                                            
                                                                                                                                                                                                                     
        // 计算平均值                                                                                                                                                                                                
        acc_data[face][0] = sum_x / sample_count;                                                                                                                                                                    
        acc_data[face][1] = sum_y / sample_count;                                                                                                                                                                    
        acc_data[face][2] = sum_z / sample_count;                                                                                                                                                                    
                                                                                                                                                                                                                     
        printf("采集完成: X=%.3f, Y=%.3f, Z=%.3f\r\n\r\n",                                                                                                                                                           
               acc_data[face][0], acc_data[face][1], acc_data[face][2]);                                                                                                                                             
    }                                                                                                                                                                                                                
                                                                                                                                                                                                                     
    // 计算校准参数                                                                                                                                                                                                  
    // 对于每个轴：正面和负面的平均值是零偏的2倍，差值是灵敏度的2倍                                                                                                                                                  
                                                                                                                                                                                                                     
    // Z轴校准（面0是Z+，面1是Z-）                                                                                                                                                                                   
    imu_data.acc_z_offset = (acc_data[0][2] + acc_data[1][2]) / 2.0f;                                                                                                                                                
    imu_data.acc_z_scale = 2.0f / (acc_data[0][2] - acc_data[1][2]);                                                                                                                                                 
                                                                                                                                                                                                                     
    // X轴校准（面2是X+，面3是X-）                                                                                                                                                                                   
    imu_data.acc_x_offset = (acc_data[2][0] + acc_data[3][0]) / 2.0f;                                                                                                                                                
    imu_data.acc_x_scale = 2.0f / (acc_data[2][0] - acc_data[3][0]);                                                                                                                                                 
                                                                                                                                                                                                                     
    // Y轴校准（面4是Y+，面5是Y-）                                                                                                                                                                                   
    imu_data.acc_y_offset = (acc_data[4][1] + acc_data[5][1]) / 2.0f;                                                                                                                                                
    imu_data.acc_y_scale = 2.0f / (acc_data[4][1] - acc_data[5][1]);                                                                                                                                                 
                                                                                                                                                                                                                     
    printf("========== 六面校准完成 ==========\r\n");                                                                                                                                                                
    printf("校准参数：\r\n");                                                                                                                                                                                        
    printf("X轴: offset=%.4f, scale=%.4f\r\n", imu_data.acc_x_offset, imu_data.acc_x_scale);                                                                                                                         
    printf("Y轴: offset=%.4f, scale=%.4f\r\n", imu_data.acc_y_offset, imu_data.acc_y_scale);                                                                                                                         
    printf("Z轴: offset=%.4f, scale=%.4f\r\n", imu_data.acc_z_offset, imu_data.acc_z_scale);                                                                                                                         
    printf("====================================\r\n");                                                                                                                                                              
                                                                                                                                                                                                                     
    // 将校准参数保存到Flash中，下次上电自动加载                                                                                                                                                               
    // save_calibration_to_flash(&imu_data);                                                                                                                                                                         
}                                                                                                                                                                                                                    
                                                                                                                                                                                                                     
//-------------------------------------------------------------------------------------------------------------------                                                                                                
// 函数名称     imu_apply_six_side_calibration                                                                                                                                                                       
// 功能说明     应用六面校准参数到加速度计数据                                                                                                                                                                       
// 参数说明     void                                                                                                                                                                                                 
// 返回参数     void                                                                                                                                                                                                 
// 使用示例     在 imu_read_data() 中调用                                                                                                                                                                            
// 备注信息     需要在读取加速度数据后调用                                                                                                                                                                           
//-------------------------------------------------------------------------------------------------------------------                                                                                                
void imu_apply_six_side_calibration(void)                                                                                                                                                                            
{                                                                                                                                                                                                                    
    // 应用零偏和灵敏度校准                                                                                                                                                                                          
    imu_data.acc_x = (imu_data.acc_x - imu_data.acc_x_offset) * imu_data.acc_x_scale;                                                                                                                                
    imu_data.acc_y = (imu_data.acc_y - imu_data.acc_y_offset) * imu_data.acc_y_scale;                                                                                                                                
    imu_data.acc_z = (imu_data.acc_z - imu_data.acc_z_offset) * imu_data.acc_z_scale;                                                                                                                                
}                                                                                                                                                                                                                    
                                                                                                                                                                                                                     
#endif  // 六面校准功能结束                                                                                                                                                                                          
                                               
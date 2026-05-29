/*********************************************************************************************************************
* IMU660RB 数据读取与处理模块使用说明
********************************************************************************************************************/

# IMU660RB 陀螺仪数据处理模块

## 功能特点

1. **复用逐飞库**：完全基于逐飞库已实现的IMU660RB驱动
2. **数据读取**：读取陀螺仪和加速度计原始数据并转换为物理量
3. **零漂校准**：支持陀螺仪零漂自动校准
4. **姿态解算**：通过陀螺仪积分计算姿态角（pitch/roll/yaw）
5. **周期任务**：提供周期调用接口，自动计算时间间隔

## 使用方法

### 1. 在main.c中包含头文件

```c
#include "imu_process.h"
```

### 2. 初始化IMU模块

```c
int main(void)
{
    clock_init(SYSTEM_CLOCK_250M);
    debug_init();

    // 初始化IMU
    if(imu_process_init() == 0)
    {
        // 初始化成功
        // 可选：进行陀螺仪零漂校准（保持IMU静止）
        imu_calibrate_gyro(200);  // 采样200次
    }

    while(true)
    {
        // 周期调用IMU处理任务
        imu_process_task();

        // 使用IMU数据
        // ...
    }
}
```

### 3. 读取IMU数据

```c
// 方式1：使用周期任务（推荐）
imu_process_task();  // 自动读取数据并更新姿态角

// 访问数据
float gyro_x = imu_data.gyro_x;      // 角速度 X轴 (°/s)
float gyro_y = imu_data.gyro_y;      // 角速度 Y轴 (°/s)
float gyro_z = imu_data.gyro_z;      // 角速度 Z轴 (°/s)

float acc_x = imu_data.acc_x;        // 加速度 X轴 (g)
float acc_y = imu_data.acc_y;        // 加速度 Y轴 (g)
float acc_z = imu_data.acc_z;        // 加速度 Z轴 (g)

float pitch = imu_data.pitch;        // 俯仰角 (°)
float roll = imu_data.roll;          // 横滚角 (°)
float yaw = imu_data.yaw;            // 偏航角 (°)

// 方式2：手动读取数据
imu_read_data();                     // 仅读取数据，不更新姿态角
imu_update_attitude(0.01f);          // 手动更新姿态角（dt=10ms）
```

### 4. 陀螺仪零漂校准

```c
// 在IMU静止状态下进行校准
imu_calibrate_gyro(200);  // 采样200次，耗时约1秒
```

## 数据结构说明

```c
typedef struct
{
    // 原始数据（16位整数）
    int16 gyro_x_raw, gyro_y_raw, gyro_z_raw;
    int16 acc_x_raw, acc_y_raw, acc_z_raw;

    // 转换后的物理量（浮点数）
    float gyro_x, gyro_y, gyro_z;    // 角速度 (°/s)
    float acc_x, acc_y, acc_z;        // 加速度 (g)

    // 零漂校准值
    float gyro_x_offset, gyro_y_offset, gyro_z_offset;

    // 姿态角
    float pitch, roll, yaw;           // 俯仰/横滚/偏航角 (°)

} imu_data_t;

extern imu_data_t imu_data;  // 全局IMU数据
```

## API函数说明

| 函数名 | 功能 | 参数 | 返回值 |
|--------|------|------|--------|
| `imu_process_init()` | 初始化IMU模块 | 无 | 0-成功 1-失败 |
| `imu_read_data()` | 读取IMU数据 | 无 | 无 |
| `imu_calibrate_gyro()` | 陀螺仪零漂校准 | sample_count: 采样次数 | 无 |
| `imu_update_attitude()` | 更新姿态角 | dt: 时间间隔(秒) | 无 |
| `imu_process_task()` | IMU周期任务 | 无 | 无 |

## 注意事项

1. **硬件连接**：请参考 `zf_device_imu660rb.h` 中的引脚定义
2. **通信方式**：默认使用硬件SPI，可通过 `IMU660RB_USE_SOFT_IIC` 切换为软件IIC
3. **校准时机**：建议在系统启动后、IMU静止状态下进行零漂校准
4. **姿态解算**：当前使用简单的陀螺仪积分，精度有限，建议后续升级为互补滤波或卡尔曼滤波
5. **调用周期**：建议 `imu_process_task()` 的调用周期为10ms

## 完整示例代码

```c
#include "zf_common_headfile.h"
#include "imu_process.h"

int main(void)
{
    clock_init(SYSTEM_CLOCK_250M);
    debug_init();

    // 初始化IMU
    if(imu_process_init() != 0)
    {
        // 初始化失败
        while(1);
    }

    // 延时等待IMU稳定
    system_delay_ms(100);

    // 陀螺仪零漂校准（保持静止）
    imu_calibrate_gyro(200);

    while(true)
    {
        // 周期调用IMU处理任务（建议10ms）
        imu_process_task();

        // 打印IMU数据（示例）
        printf("Gyro: X=%.2f Y=%.2f Z=%.2f (°/s)\r\n",
               imu_data.gyro_x, imu_data.gyro_y, imu_data.gyro_z);
        printf("Acc:  X=%.2f Y=%.2f Z=%.2f (g)\r\n",
               imu_data.acc_x, imu_data.acc_y, imu_data.acc_z);
        printf("Attitude: Pitch=%.2f Roll=%.2f Yaw=%.2f (°)\r\n",
               imu_data.pitch, imu_data.roll, imu_data.yaw);

        system_delay_ms(10);
    }
}
```

## 后续优化建议

1. 实现互补滤波或卡尔曼滤波，融合加速度计和陀螺仪数据，提高姿态解算精度
2. 添加磁力计支持（如果硬件支持），实现完整的9轴姿态解算
3. 添加数据滤波功能，降低噪声影响
4. 实现姿态角的加速度计修正，防止陀螺仪积分漂移

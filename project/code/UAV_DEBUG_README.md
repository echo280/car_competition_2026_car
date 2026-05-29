# UAV调试接口使用说明

## 概述
这是一个为CYT4BB7核心板开发的飞跃雷区组别无人机调试接口，运行在M7_0核心上。提供了参数调试、数据监控、命令解析等功能。

## 功能特性

### 1. 参数管理
- 支持多种数据类型（uint8/int8/uint16/int16/uint32/int32/float）
- 参数范围限制，防止设置错误值
- 实时读写参数，无需重启
- 最多支持20个参数

### 2. 命令系统
- 可扩展的命令系统
- 支持自定义命令
- 命令回显和历史记录
- 退格键支持

### 3. 数据监控
- 实时显示飞行姿态（横滚、俯仰、偏航）
- 高度、电池电压��控
- 飞行模式和解锁状态显示

### 4. 串口通信
- 基于逐飞科技UART驱动
- 默认使用UART0（115200波特率）
- 支持格式化输出和二进制数据传输

## 文件说明

```
project/code/
├── uav_debug.h              # 调试���口头文件
├── uav_debug.c              # 调试接口实现
└── uav_debug_example.c      # 使用示例
```

## 快速开始

### 1. 在main_cm7_0.c中添加代码

```c
#include "zf_common_headfile.h"
#include "uav_debug.h"

// 定义飞控参数
float pid_roll_kp = 1.5f;
float pid_roll_ki = 0.1f;
float pid_roll_kd = 0.05f;

int main(void)
{
    clock_init(SYSTEM_CLOCK_250M);
    debug_init();

    // 初始化调试接口
    uav_debug_init();

    // 注册参数
    debug_param_register("roll_kp", PARAM_TYPE_FLOAT, &pid_roll_kp, 0.0f, 10.0f);
    debug_param_register("roll_ki", PARAM_TYPE_FLOAT, &pid_roll_ki, 0.0f, 5.0f);
    debug_param_register("roll_kd", PARAM_TYPE_FLOAT, &pid_roll_kd, 0.0f, 2.0f);

    while(true)
    {
        // 调试任务
        uav_debug_task();

        // 你的飞控代码
        // ...
    }
}
```

### 2. 编译配置

在IAR工程中添加以下文件：
- `project/code/uav_debug.c`

确保包含路径正确：
- `project/code`

## 串口命令使用

### 基本命令

| 命令 | 说明 | 示例 |
|------|------|------|
| help | 显示所有可用命令 | `help` |
| list | 列出所有参数 | `list` |
| get | 获取参数值 | `get roll_kp` |
| set | 设置参数值 | `set roll_kp 2.0` |
| monitor | 显示监控数据 | `monitor` |

### 使用示例

```
> help
=== Available Commands ===
  help         - Show command list
  get          - Get parameter value
  set          - Set parameter value
  list         - List all parameters
  monitor      - Show monitor data

> list
=== Parameter List ===
Name             Type     Value      Min        Max
------------------------------------------------------------
roll_kp          float    1.50       0.00       10.00
roll_ki          float    0.10       0.00       5.00
roll_kd          float    0.05       0.00       2.00

> get roll_kp
roll_kp = 1.50

> set roll_kp 2.0
Set 'roll_kp' = 2.00

> monitor
=== UAV Monitor Data ===
Roll:     0.00 deg
Pitch:    0.00 deg
Yaw:      0.00 deg
Altitude: 0.00 m
Battery:  12.60 V
Mode:     0
Armed:    NO
```

## API参考

### 初始化函数

```c
void uav_debug_init(void);
```
初始化调试接口，注册默认命令。

### 参数管理

```c
uint8 debug_param_register(const char *name, param_type_enum type,
                           void *value, float min_val, float max_val);
```
注册一个可调试的参数。

参数：
- `name`: 参数名称（最长15字符）
- `type`: 参数类型（PARAM_TYPE_FLOAT等）
- `value`: 参数值的指针
- `min_val`: 最小值
- `max_val`: 最大值

返回：1-成功，0-失败

```c
uint8 debug_param_set(const char *name, float value);
float debug_param_get(const char *name);
```
设置/获取参数值。

### 命令管理

```c
uint8 debug_cmd_register(const char *cmd, cmd_callback_t callback,
                         const char *description);
```
注册自定义命令。

示例：
```c
void cmd_arm(char *args)
{
    debug_printf("Arming motors...\r\n");
    // 解锁电机代码
}

debug_cmd_register("arm", cmd_arm, "Arm the motors");
```

### 数据监控

```c
void debug_monitor_update(uav_monitor_data_t *data);
void debug_monitor_print(void);
```
更新和打印监控数据。

### 输出函数

```c
void debug_printf(const char *format, ...);
void debug_send_data(uint8 *data, uint16 len);
```
格式化输出和二进制数据发送。

### 主循环任务

```c
void uav_debug_task(void);
```
在主循环中调用，处理串口命令。

## 自定义扩展

### 添加自定义命令

```c
void cmd_calibrate(char *args)
{
    debug_printf("Starting calibration...\r\n");

    // 解析参数
    if(args != NULL)
    {
        if(strcmp(args, "gyro") == 0)
        {
            // 校准陀螺仪
        }
        else if(strcmp(args, "acc") == 0)
        {
            // 校准加速度计
        }
    }
}

// 在初始化时注册
debug_cmd_register("cal", cmd_calibrate, "Calibrate sensors");
```

### 添加更多参数类型

可以根据需要在`param_type_enum`中添加新的类型，并在`debug_param_set`和`debug_param_get`中处理。

## 注意事项

1. **串口配置**：默认使用UART0，波特率115200，如需修改请在`zf_common_debug.h`中修改
2. **缓冲区大小**：默认256字节，如需处理更长命令可修改`DEBUG_BUFFER_SIZE`
3. **参数数量**：最多20个参数，可修改`MAX_PARAMS`增加
4. **线程安全**：当前版本未考虑多线程，如在中断中修改参数需注意
5. **内存占用**：约2KB RAM，主要用于参数列表和缓冲区

## 典型应用场景

### 1. PID参数调试
在飞行过程中实时调整PID参数，快速找到最优值。

### 2. 传感器校准
通过命令触发传感器校准流程。

### 3. 飞行数据记录
实时监控飞行姿态和状态。

### 4. 故障诊断
通过命令查看系统状态，定位问题。

## 后续扩展建议

1. 添加参数保存到Flash功能
2. 支持参数配置文件导入导出
3. 添加数据记录功能
4. 支持图形化上位机
5. 添加更多传感器数据监控

## 技术支持

如有问题，请参考：
- 逐飞科技官方文档
- CYT4BB7开源库示例代码
- 全国大学生智能汽车竞赛技术论坛



❯ 这个处理接收到的命令函数是怎么工作的，功能是什么 
    
● 让我详细解释一下 debug_cmd_process() 函数的工作原理和功能。                            

● Searched for 1 pattern, read 1 file (ctrl+o to expand)     
                              
● 好的，让我详细解释 debug_cmd_process() 函数的工作原理：
                                                                                                                                                                                                           功能概述
                                                                                                                                                                                                           debug_cmd_process() 是一个命令行接口处理函数，它实现了一个简单的串口终端，让你可以通过串口工具（如串口助手）与无人机进行交互调试。                                                                                                                                                                                                                                                                              
  工作流程图解                                                                                                                                                                                           

  串口接收 → 字符处理 → 命令解析 → 执行回调

  详细工作原理

  1. 串口数据读取（第326行）

  if(uart_query_byte(DEBUG_UART_INDEX, &dat))
  - 非阻塞方式查询串口是否有数据
  - 如果有数据，读取一个字节到 dat 变量
  - 默认使用 UART0（115200波特率）

  2. 字符分类处理

  情况A：回车/换行键（第328-337行）

  if(dat == '\r' || dat == '\n')
  当你按下回车键时：
  1. 在缓冲区末尾添加字符串结束符 \0
  2. 输出换行 \r\n
  3. 调用 parse_command() 解析并执行命令
  4. 清空缓冲区索引 rx_index = 0
  5. 显示新的提示符 >

  示例：
  > set roll_kp 2.0[回车]
       ↓
  解析命令 → 执行设置 → 显示结果
  >

  情况B：退格键（第339-345行）

  else if(dat == '\b' || dat == 0x7F)
  当你按下退格键时：
  1. 检查缓冲区是否有字符（rx_index > 0）
  2. 缓冲区索引减1（删除最后一个字符）
  3. 发送 \b \b 到串口（光标后退→空格覆盖→光标再后退）

  示例：
  > set roll_kp 2.0X[退格]
                    ↑ 删除这个字符
  > set roll_kp 2.0_

  情况C：普通字符（第347-351行）

  else if(rx_index < DEBUG_BUFFER_SIZE - 1)
  当你输入普通字符时：
  1. 检查缓冲区是否还有空间
  2. 将字符存入缓冲区 rx_buffer[rx_index++]
  3. 回显字符到串口（让你看到输入的内容）

  示例：
  输入 's' → 缓冲区: "s"     → 显示: > s
  输入 'e' → 缓冲区: "se"    → 显示: > se
  输入 't' → 缓冲区: "set"   → 显示: > set

  实际使用场景

  场景1：查看参数

  > get roll_kp[回车]
  roll_kp = 1.50
  >

  场景2：修改参数

  > set roll_kp 2.5[回车]
  Set 'roll_kp' = 2.50
  >

  场景3：列出所有参数

  > list[回车]
  === Parameter List ===
  Name             Type     Value      Min        Max
  ------------------------------------------------------------
  roll_kp          float    1.50       0.00       10.00
  roll_ki          float    0.10       0.00       5.00
  roll_kd          float    0.05       0.00       2.00
  >

  场景4：输入错误时使用退格

  > set roll_kp 2.5X[退格][退格]3.0[回车]
  Set 'roll_kp' = 3.00
  >

  关键特性

  1. 非阻塞设计：不会卡住主循环，需要在 while(true) 中持续调用
  2. 字符回显：输入的字符会立即显示，提供良好的交互体验
  3. 退格支持：可以修改输入错误
  4. 缓冲区保护：防止溢出（最大256字节）
  5. 命令提示符：每次执行完命令后显示 >

  调用方式

  在主循环中调用：
  while(true)
  {
      uav_debug_task();  // 内部调用 debug_cmd_process()

      // 你的飞控代码
      // ...
  }

  数据流示例

  用户输入: "set roll_kp 2.0\r"
           ↓
  逐字符接收: 's' 'e' 't' ' ' 'r' 'o' 'l' 'l' '_' 'k' 'p' ' ' '2' '.' '0' '\r'
           ↓
  缓冲区: "set roll_kp 2.0"
           ↓
  parse_command() 解析:
    - 命令: "set"
    - 参数: "roll_kp 2.0"
           ↓
  cmd_set() 执行:
    - 参数名: "roll_kp"
    - 值: 2.0
           ↓
  debug_param_set() 设置参数
           ↓
  输出: "Set 'roll_kp' = 2.00"

  这个函数实现了一个简单但功能完整的命令行界面，让你可以在飞行过程中实时调整参数，非常适合PID调试等场景！



---
版本：v1.0
日期：2026-03-07



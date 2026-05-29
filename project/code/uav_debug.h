/*********************************************************************************************************************
* CYT4BB UAV Debug Interface
* 文件名称          uav_debug
* 功能说明          飞跃雷区组别无人机调试接口
* 作者              Your Name
* 版本信息          v1.0
* 修改记录
* 日期              作者                备注
* 2026-3-7                          first version
********************************************************************************************************************/

#ifndef _UAV_DEBUG_H_
#define _UAV_DEBUG_H_

#include "zf_common_headfile.h"

// 调试接口配置
#define DEBUG_BUFFER_SIZE       256     // 调试缓冲区大小
#define MAX_PARAMS              20      // 最大参数数量
#define PARAM_NAME_LEN          16      // 参数名称长度

// 数据类型枚举
typedef enum {
    PARAM_TYPE_UINT8 = 0,
    PARAM_TYPE_INT8,
    PARAM_TYPE_UINT16,
    PARAM_TYPE_INT16,
    PARAM_TYPE_UINT32,
    PARAM_TYPE_INT32,
    PARAM_TYPE_FLOAT,
} param_type_enum;

// 参数结构体
typedef struct {
    char name[PARAM_NAME_LEN];          // 参数名称
    param_type_enum type;               // 参数类型
    void *value;                        // 参数值指针
    float min_val;                      // 最小值
    float max_val;                      // 最大值
    uint8 enable;                       // 是否启用
} debug_param_t;

// 监控数据结构体
typedef struct {
    float roll;                         // 横滚角
    float pitch;                        // 俯仰角
    float yaw;                          // 偏航角
    float altitude;                     // 高度
    float battery_voltage;              // 电池电压
    uint8 flight_mode;                  // 飞行模式
    uint8 armed;                        // 解锁状态
} uav_monitor_data_t;

// 命令回调函数类型
typedef void (*cmd_callback_t)(char *args);

// 命令结构体
typedef struct {
    char cmd[16];                       // 命令名称
    cmd_callback_t callback;            // 回调函数
    char description[32];               // 命令描述
} debug_cmd_t;

//====================================================函数声明====================================================
// 初始化调试接口
void uav_debug_init(void);

// 参数管理
uint8 debug_param_register(const char *name, param_type_enum type, void *value, float min_val, float max_val);
uint8 debug_param_set(const char *name, float value);
float debug_param_get(const char *name);
void debug_param_list(void);

// 命令管理
uint8 debug_cmd_register(const char *cmd, cmd_callback_t callback, const char *description);
void debug_cmd_process(void);

// 数据监控
void debug_monitor_update(uav_monitor_data_t *data);
void debug_monitor_print(void);

// 数据输出
void debug_printf(const char *format, ...);
void debug_send_data(uint8 *data, uint16 len);

// 调试接口设置
void debug_interface_setup(void);

// 调试任务（在主循环中调用）
void uav_debug_task(void);

//====================================================函数声明====================================================

#endif

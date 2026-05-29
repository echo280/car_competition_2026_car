/*********************************************************************************************************************
* CYT4BB UAV Debug Interface
* 文件名称          uav_debug
* 功能说明          调试接口实现
* 作者              J
* 版本信息          v1.0
* 创建日期          2026-03-05
目前把飞控一些相关参数定义在这里面用于测试调试接口，后续写控制逻辑的时候再更改
********************************************************************************************************************/

#include "uav_debug.h"
#include <stdarg.h>

// 静态变量
static debug_param_t param_list[MAX_PARAMS];
static uint8 param_count = 0;

static debug_cmd_t cmd_table[10];  // 改名避免冲突
static uint8 cmd_count = 0;

static char rx_buffer[DEBUG_BUFFER_SIZE];
static uint16 rx_index = 0;

static uav_monitor_data_t monitor_data;

// 内部函数声明
static void parse_command(char *cmd_line);
static void cmd_help(char *args);
static void cmd_get(char *args);
static void cmd_set(char *args);
static void cmd_list_params(char *args);  // 改名避免冲突
static void cmd_monitor(char *args);
static char* str_split(char *str, char delim);
static void str_trim(char *str);


// 飞控参数
float pid_roll_kp = 1.5f;
float pid_roll_ki = 0.1f;
float pid_roll_kd = 0.05f;

float pid_pitch_kp = 1.5f;
float pid_pitch_ki = 0.1f;
float pid_pitch_kd = 0.05f;

float pid_yaw_kp = 2.0f;
float pid_yaw_ki = 0.2f;
float pid_yaw_kd = 0.1f;

uint8 flight_mode = 0;
uint16 throttle_base = 1000;


/*************************************************************
 * 函数名称: str_split
 * 功能说明: 简单的字符串分割函数（替代strtok）
 ************************************************************/
static char* str_split(char *str, char delim)
{
    static char *next = NULL;
    char *start;

    if(str != NULL)
        next = str;

    if(next == NULL || *next == '\0')
        return NULL;

    start = next;

    while(*next != '\0' && *next != delim)
        next++;

    if(*next == delim)
    {
        *next = '\0';
        next++;
    }

    return start;
}

/*************************************************************
 * 函数名称: str_trim
 * 功能说明: 去除字符串首尾空格
 ************************************************************/
static void str_trim(char *str)
{
    char *start = str;
    char *end;

    // 去除前导空格
    while(*start == ' ' || *start == '\t')
        start++;

    if(start != str)
    {
        char *p = str;
        while(*start != '\0')
            *p++ = *start++;
        *p = '\0';
    }

    // 去除尾部空格
    end = str + strlen(str) - 1;
    while(end > str && (*end == ' ' || *end == '\t'))
        end--;
    *(end + 1) = '\0';
}

/*************************************************************
 * 函数名称: uav_debug_init
 * 功能说明: 初始化调试接口
 * 参数说明: 无
 * 返回参数: 无
 ************************************************************/
void uav_debug_init(void)
{
    uint8 i;

    // 清空缓冲区
    memset(rx_buffer, 0, DEBUG_BUFFER_SIZE);
    rx_index = 0;

    // 清空参数列表
    memset(param_list, 0, sizeof(param_list));
    param_count = 0;

    // 清空命令列表（手动清空，避免memset函数指针）
    for(i = 0; i < 10; i++)
    {
        memset(cmd_table[i].cmd, 0, 16);
        cmd_table[i].callback = NULL;
        memset(cmd_table[i].description, 0, 32);
    }
    cmd_count = 0;

    // 清空监控数据
    memset(&monitor_data, 0, sizeof(monitor_data));

    // 注册默认命令
    debug_cmd_register("help", cmd_help, "Show command list");
    debug_cmd_register("get", cmd_get, "Get parameter value");
    debug_cmd_register("set", cmd_set, "Set parameter value");
    debug_cmd_register("list", cmd_list_params, "List all parameters");
    debug_cmd_register("monitor", cmd_monitor, "Show monitor data");

    debug_printf("\r\n");
    debug_printf("========================================\r\n");
    debug_printf("  UAV Debug Interface v1.0\r\n");
    debug_printf("  Type 'help' for command list\r\n");
    debug_printf("========================================\r\n");
}

/*************************************************************
 * 函数名称: debug_param_register
 * 功能说明: 注册调试参数
 * 参数说明: name参数名称，param_type_enum type参数类型，*value参数值的指针，min_val/max_val最大最小值
 ************************************************************/
uint8 debug_param_register(const char *name, param_type_enum type, void *value, float min_val, float max_val)
{
    //判断参数数量是否达到最大值
    if(param_count >= MAX_PARAMS)
    {
        debug_printf("Error: Parameter list full\r\n");
        return 0;
    }

    // 检查参数是否已存在
    for(uint8 i = 0; i < param_count; i++)
    {
        if(strcmp(param_list[i].name, name) == 0)
        {
            debug_printf("Warning: Parameter '%s' already exists\r\n", name);
            return 0;
        }
    }

    // 添加参数
    strncpy(param_list[param_count].name, name, PARAM_NAME_LEN - 1);
    param_list[param_count].type = type;
    param_list[param_count].value = value;
    param_list[param_count].min_val = min_val;
    param_list[param_count].max_val = max_val;
    param_list[param_count].enable = 1;
    param_count ++;

    return 1;
}

/*************************************************************
 * 函数名称: debug_param_set
 * 功能说明: 设置参数值
 ************************************************************/
uint8 debug_param_set(const char *name, float value)
{
    for(uint8 i = 0; i < param_count; i++)
    {
        if(strcmp(param_list[i].name, name) == 0)
        {
            // 检查范围
            if(value < param_list[i].min_val || value > param_list[i].max_val)
            {
                debug_printf("Error: Value out of range [%.2f, %.2f]\r\n",
                           param_list[i].min_val, param_list[i].max_val);
                return 0;
            }

            // 根据类型设置值
            switch(param_list[i].type)
            {
                case PARAM_TYPE_UINT8:
                    *(uint8*)param_list[i].value = (uint8)value;
                    break;
                case PARAM_TYPE_INT8:
                    *(int8*)param_list[i].value = (int8)value;
                    break;
                case PARAM_TYPE_UINT16:
                    *(uint16*)param_list[i].value = (uint16)value;
                    break;
                case PARAM_TYPE_INT16:
                    *(int16*)param_list[i].value = (int16)value;
                    break;
                case PARAM_TYPE_UINT32:
                    *(uint32*)param_list[i].value = (uint32)value;
                    break;
                case PARAM_TYPE_INT32:
                    *(int32*)param_list[i].value = (int32)value;
                    break;
                case PARAM_TYPE_FLOAT:
                    *(float*)param_list[i].value = value;
                    break;
            }

            debug_printf("Set '%s' = %.2f\r\n", name, value);
            return 1;
        }
    }

    debug_printf("Error: Parameter '%s' not found\r\n", name);
    return 0;
}

/*************************************************************
 * 函数名称: debug_param_get
 * 功能说明: 获取参数值
 ************************************************************/
float debug_param_get(const char *name)
{
    for(uint8 i = 0; i < param_count; i++)
    {
        if(strcmp(param_list[i].name, name) == 0)
        {
            float value = 0;
            switch(param_list[i].type)
            {
                case PARAM_TYPE_UINT8:
                    value = *(uint8*)param_list[i].value;
                    break;
                case PARAM_TYPE_INT8:
                    value = *(int8*)param_list[i].value;
                    break;
                case PARAM_TYPE_UINT16:
                    value = *(uint16*)param_list[i].value;
                    break;
                case PARAM_TYPE_INT16:
                    value = *(int16*)param_list[i].value;
                    break;
                case PARAM_TYPE_UINT32:
                    value = *(uint32*)param_list[i].value;
                    break;
                case PARAM_TYPE_INT32:
                    value = *(int32*)param_list[i].value;
                    break;
                case PARAM_TYPE_FLOAT:
                    value = *(float*)param_list[i].value;
                    break;
            }
            return value;
        }
    }
    return 0;
}

/*************************************************************
 * 函数名称: debug_param_list
 * 功能说明: 列出所有参数
 ************************************************************/
void debug_param_list(void)
{
    debug_printf("\r\n=== Parameter List ===\r\n");
    debug_printf("%-16s %-8s %-10s %-10s %-10s\r\n", "Name", "Type", "Value", "Min", "Max");
    debug_printf("------------------------------------------------------------\r\n");

    for(uint8 i = 0; i < param_count; i++)
    {
        const char *type_str = "";
        float value = debug_param_get(param_list[i].name);

        switch(param_list[i].type)
        {
            case PARAM_TYPE_UINT8:  type_str = "uint8";  break;
            case PARAM_TYPE_INT8:   type_str = "int8";   break;
            case PARAM_TYPE_UINT16: type_str = "uint16"; break;
            case PARAM_TYPE_INT16:  type_str = "int16";  break;
            case PARAM_TYPE_UINT32: type_str = "uint32"; break;
            case PARAM_TYPE_INT32:  type_str = "int32";  break;
            case PARAM_TYPE_FLOAT:  type_str = "float";  break;
        }

        debug_printf("%-16s %-8s %-10.2f %-10.2f %-10.2f\r\n",
                   param_list[i].name, type_str, value,
                   param_list[i].min_val, param_list[i].max_val);
    }
    debug_printf("\r\n");
}

/*************************************************************
 * 函数名称: debug_cmd_register
 * 功能说明: 注册调试命令
 ************************************************************/
uint8 debug_cmd_register(const char *cmd, cmd_callback_t callback, const char *description)
{
    if(cmd_count >= 10)
    {
        return 0;
    }

    strncpy(cmd_table[cmd_count].cmd, cmd, 15);
    cmd_table[cmd_count].callback = callback;
    strncpy(cmd_table[cmd_count].description, description, 31);
    cmd_count++;

    return 1;
}

/*************************************************************
 * 函数名称: debug_cmd_process
 * 功能说明: 处理接收到的命令
 ************************************************************/
void debug_cmd_process(void)
{
    uint8 dat;

    // 读取串口数据，这里默认使用的串口0
    if(uart_query_byte(DEBUG_UART_INDEX, &dat))
    {
        if(dat == '\r' || dat == '\n')
        {
            if(rx_index > 0)
            {
                rx_buffer[rx_index] = '\0';
                debug_printf("\r\n");
                parse_command(rx_buffer);
                rx_index = 0;
                debug_printf("> ");
            }
        }
        else if(dat == '\b' || dat == 0x7F)  // 退格键
        {
            if(rx_index > 0)
            {
                rx_index--;
                debug_printf("\b \b");
            }
        }
        else if(rx_index < DEBUG_BUFFER_SIZE - 1)
        {
            rx_buffer[rx_index++] = dat;
            uart_write_byte(DEBUG_UART_INDEX, dat);  // 回显
        }
    }
}

/*************************************************************
 * 函数名称: parse_command
 * 功能说明: 解析命令
 ************************************************************/
static void parse_command(char *cmd_line)
{
    char *cmd = str_split(cmd_line, ' ');
    char *args = str_split(NULL, '\0');

    if(cmd == NULL)
        return;

    str_trim(cmd);
    if(args != NULL)
        str_trim(args);

    // 查找并执行命令
    for(uint8 i = 0; i < cmd_count; i++)
    {
        if(strcmp(cmd, cmd_table[i].cmd) == 0)
        {
            cmd_table[i].callback(args);
            return;
        }
    }

    debug_printf("Unknown command: %s\r\n", cmd);
    debug_printf("Type 'help' for command list\r\n");
}

/*************************************************************
 * 函数名称: cmd_help
 * 功能说明: 帮助命令
 ************************************************************/
static void cmd_help(char *args)
{
    debug_printf("\r\n=== Available Commands ===\r\n");
    for(uint8 i = 0; i < cmd_count; i++)
    {
        debug_printf("  %-12s - %s\r\n", cmd_table[i].cmd, cmd_table[i].description);
    }
    debug_printf("\r\n");
}

/*************************************************************
 * 函数名称: cmd_get
 * 功能说明: 获取参数命令
 ************************************************************/
static void cmd_get(char *args)
{
    if(args == NULL)
    {
        debug_printf("Usage: get <param_name>\r\n");
        return;
    }

    float value = debug_param_get(args);
    debug_printf("%s = %.2f\r\n", args, value);
}

/*************************************************************
 * 函数名称: cmd_set
 * 功能说明: 设置参数命令
 ************************************************************/
static void cmd_set(char *args)
{
    if(args == NULL)
    {
        debug_printf("Usage: set <param_name> <value>\r\n");
        return;
    }

    char *name = str_split(args, ' ');
    char *value_str = str_split(NULL, '\0');

    if(name == NULL || value_str == NULL)
    {
        debug_printf("Usage: set <param_name> <value>\r\n");
        return;
    }

    str_trim(name);
    str_trim(value_str);

    float value = func_str_to_float(value_str);
    debug_param_set(name, value);
}

/*************************************************************
 * 函数名称: cmd_list_params
 * 功能说明: 列出参数命令
 ************************************************************/
static void cmd_list_params(char *args)
{
    debug_param_list();
}

/*************************************************************
 * 函数名称: cmd_monitor
 * 功能说明: 显示监控数据命令
 ************************************************************/
static void cmd_monitor(char *args)
{
    debug_monitor_print();
}

/*************************************************************
 * 函数名称: debug_monitor_update
 * 功能说明: 更新监控数据
 ************************************************************/
void debug_monitor_update(uav_monitor_data_t *data)
{
    memcpy(&monitor_data, data, sizeof(uav_monitor_data_t));
}

/*************************************************************
 * 函数名称: debug_monitor_print
 * 功能说明: 打印监控数据
 ************************************************************/
void debug_monitor_print(void)
{
    debug_printf("\r\n=== UAV Monitor Data ===\r\n");
    debug_printf("Roll:     %.2f deg\r\n", monitor_data.roll);
    debug_printf("Pitch:    %.2f deg\r\n", monitor_data.pitch);
    debug_printf("Yaw:      %.2f deg\r\n", monitor_data.yaw);
    debug_printf("Altitude: %.2f m\r\n", monitor_data.altitude);
    debug_printf("Battery:  %.2f V\r\n", monitor_data.battery_voltage);
    debug_printf("Mode:     %d\r\n", monitor_data.flight_mode);
    debug_printf("Armed:    %s\r\n", monitor_data.armed ? "YES" : "NO");
    debug_printf("\r\n");
}

/*************************************************************
 * 函数名称: debug_printf
 * 功能说明: 格式化输出
 ************************************************************/
void debug_printf(const char *format, ...)
{
    char buffer[256];
    va_list args;
    va_start(args, format);
    vsprintf(buffer, format, args);
    va_end(args);

    uart_write_string(DEBUG_UART_INDEX, buffer);
}

/*************************************************************
 * 函数名称: debug_send_data
 * 功能说明: 发送二进制数据
 ************************************************************/
void debug_send_data(uint8 *data, uint16 len)
{
    uart_write_buffer(DEBUG_UART_INDEX, data, len);
}


/*************************************************************
 * 函数名称: debug_interface_setup
 * 功能说明: 配置调试接口
 ************************************************************/
void debug_interface_setup(void)
{
    // 初始化调试接口
    uav_debug_init();

    // 注册Roll PID参数
    debug_param_register("roll_kp", PARAM_TYPE_FLOAT, &pid_roll_kp, 0.0f, 10.0f);
    debug_param_register("roll_ki", PARAM_TYPE_FLOAT, &pid_roll_ki, 0.0f, 5.0f);
    debug_param_register("roll_kd", PARAM_TYPE_FLOAT, &pid_roll_kd, 0.0f, 2.0f);

    // 注册Pitch PID参数
    debug_param_register("pitch_kp", PARAM_TYPE_FLOAT, &pid_pitch_kp, 0.0f, 10.0f);
    debug_param_register("pitch_ki", PARAM_TYPE_FLOAT, &pid_pitch_ki, 0.0f, 5.0f);
    debug_param_register("pitch_kd", PARAM_TYPE_FLOAT, &pid_pitch_kd, 0.0f, 2.0f);

    // 注册Yaw PID参数
    debug_param_register("yaw_kp", PARAM_TYPE_FLOAT, &pid_yaw_kp, 0.0f, 10.0f);
    debug_param_register("yaw_ki", PARAM_TYPE_FLOAT, &pid_yaw_ki, 0.0f, 5.0f);
    debug_param_register("yaw_kd", PARAM_TYPE_FLOAT, &pid_yaw_kd, 0.0f, 2.0f);

    // 注册其他参数
    debug_param_register("mode", PARAM_TYPE_UINT8, &flight_mode, 0, 5);
    debug_param_register("throttle", PARAM_TYPE_UINT16, &throttle_base, 1000, 2000);

    debug_printf("Debug interface ready!\r\n");
    debug_printf("> ");
}

/*************************************************************
 * 函数名称: uav_debug_task
 * 功能说明: 调试任务（在主循环中调用）
 * 参数说明: 无
 * 返回参数: 无
 * 使用示例: 在主循环中持续调用此函数
 ************************************************************/
void uav_debug_task(void)
{
    //接受并处理命令
    debug_cmd_process();
}

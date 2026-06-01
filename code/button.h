#ifndef CODE_BUTTON_H_
#define CODE_BUTTON_H_

#include "zf_common_typedef.h"
#include "zf_device_key.h"

// 按键引脚 与逐飞驱动对应
#define KEY1                    (P20_6)
#define KEY2                    (P20_7)
#define KEY3                    (P11_2)
#define KEY4                    (P11_3)

// 开关引脚
#define SWITCH1             (P33_11)
#define SWITCH2             (P33_12)

// 必须加！逐飞key驱动要的配置
#define KEY_NUMBER      4
#define KEY_LIST        {KEY1, KEY2, KEY3, KEY4}

void button_init(void);
uint8 key_num_get(void);

#endif

#include "button.h"

void button_init(void)
{
    // 初始化 逐飞key驱动（扫描周期10ms）
    key_init(10);

    // 开关初始化
    gpio_init(SWITCH1, GPI, GPIO_HIGH, GPI_PULL_UP);
    gpio_init(SWITCH2, GPI, GPIO_HIGH, GPI_PULL_UP);
}

// 按键获取：返回1/2/3/4 代表对应按键，0表示无
uint8 key_key = 0;
uint8 key_num_get(void)
{
    key_key = 0;
    key_scanner();

    if(key_get_state(KEY_1) == KEY_SHORT_PRESS)
    {
        key_clear_state(KEY_1);
        key_key = 1;
    }
    if(key_get_state(KEY_2) == KEY_SHORT_PRESS)
    {
        key_clear_state(KEY_2);
        key_key = 2;
    }
    if(key_get_state(KEY_3) == KEY_SHORT_PRESS)
    {
        key_clear_state(KEY_3);
        key_key = 3;
    }
    if(key_get_state(KEY_4) == KEY_SHORT_PRESS)
    {
        key_clear_state(KEY_4);
        key_key = 4;
    }

    return key_key;
}

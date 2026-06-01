/*
 * button.c
 *
 * CYT4BB7 port - Button/key handling
 * Ported from TC264 car_competition_2026_car/code/button.c
 */

#include "button.h"

void button_init(void)
{
    key_init(10);
}

uint8 key_num_get(void)
{
    uint8 key_key = 0;
    key_scanner();

    if (key_get_state(KEY_1) == KEY_SHORT_PRESS) {
        key_clear_state(KEY_1);
        key_key = 1;
    }
    if (key_get_state(KEY_2) == KEY_SHORT_PRESS) {
        key_clear_state(KEY_2);
        key_key = 2;
    }
    if (key_get_state(KEY_3) == KEY_SHORT_PRESS) {
        key_clear_state(KEY_3);
        key_key = 3;
    }
    if (key_get_state(KEY_4) == KEY_SHORT_PRESS) {
        key_clear_state(KEY_4);
        key_key = 4;
    }
    if (key_get_state(KEY_5) == KEY_SHORT_PRESS) {
        key_clear_state(KEY_5);
        key_key = 5;
    }
    return key_key;
}

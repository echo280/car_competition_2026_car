/*
 * button.h
 *
 * CYT4BB7 port - Button/key handling
 * Ported from TC264 car_competition_2026_car/code/button.h
 */

#ifndef CODE_BUTTON_H_
#define CODE_BUTTON_H_

#include "zf_common_headfile.h"
#include "zf_device_key.h"

// CYT4BB7 key pins (verified against zf_driver_gpio.h)
#define KEY1    (P20_2)
#define KEY2    (P20_3)
#define KEY3    (P11_2)
#define KEY4    (P12_4)
#define KEY5    (P21_5)

// KEY_5 not in library enum — cast int literal to key_index_enum
#define KEY_5   ((key_index_enum)4)

#define KEY_NUMBER  5
#define KEY_LIST    {KEY1, KEY2, KEY3, KEY4, KEY5}

void button_init(void);
uint8 key_num_get(void);

#endif /* CODE_BUTTON_H_ */

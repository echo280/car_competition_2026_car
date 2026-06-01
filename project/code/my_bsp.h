/*
 * my_bsp.h
 *
 * CYT4BB7 port - Board support package
 * Ported from TC264 car_competition_2026_car/code/my_bsp.h
 */

#ifndef CODE_MY_BSP_H_
#define CODE_MY_BSP_H_

#include "zf_common_headfile.h"

#define BEEP  (P19_0)

void bsp_init(void);
void bee(uint8 count);

#endif /* CODE_MY_BSP_H_ */

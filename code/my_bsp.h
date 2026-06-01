/*
 * my_bsp.h
 *
 *  Created on: 2026Äê4ÔÂ11ÈÕ
 *      Author: 86197
 */

#ifndef CODE_MY_BSP_H_
#define CODE_MY_BSP_H_
#include "zf_common_headfile.h"

#define BEEP                     (P33_10)
//#define LED1                     (B9)

void bsp_init(void);

void bee(uint8 count);


#endif /* CODE_MY_BSP_H_ */

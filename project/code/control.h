/*
 * control.h
 *
 * CYT4BB7 port - Mecanum chassis control
 * Ported from TC264 car_competition_2026_car/code/control.h
 */

#ifndef CODE_CONTROL_H_
#define CODE_CONTROL_H_

#include "zf_common_headfile.h"

extern float target_vx;
extern float target_vy;
extern float target_angle;
extern uint8 control_enable;
extern int run_timer;

void chassis_control(float vx, float vy, float angle);
void chassis_run(float vx, float vy, float omega);
void chassis_stop(void);
void control_handler(void);

#endif /* CODE_CONTROL_H_ */

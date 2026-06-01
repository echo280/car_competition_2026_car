/*
 * IMU_jiesuan.h
 *
 * CYT4BB7 port - IMU data processing (ICM20602/IMU660RA)
 * Ported from TC264 car_competition_2026_car/code/IMU_jiesuan.h
 */

#ifndef CODE_IMU_JIESUAN_H_
#define CODE_IMU_JIESUAN_H_

extern float yaw;
extern float now_g;
extern float roll, pitch;

void offset(void);
void get_imu_data(void);
void yaw_reset(void);

#endif /* CODE_IMU_JIESUAN_H_ */

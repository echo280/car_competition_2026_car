/*
 * encoder.h
 *
 * CYT4BB7 port - Encoder definitions
 * Ported from TC264 car_competition_2026_car/code/encoder.h
 */

#ifndef CODE_ENCODER_H_
#define CODE_ENCODER_H_

#include "zf_common_headfile.h"

// CYT4BB7 encoder channels (adjust to actual hardware wiring)
#define ENCODER_1       (TC_CH07_ENCODER)
#define ENCODER_1_A     (TC_CH07_ENCODER_CH1_P07_6)
#define ENCODER_1_B     (TC_CH07_ENCODER_CH2_P07_7)

#define ENCODER_2       (TC_CH27_ENCODER)
#define ENCODER_2_A     (TC_CH27_ENCODER_CH1_P19_2)
#define ENCODER_2_B     (TC_CH27_ENCODER_CH2_P19_3)

#define ENCODER_3       (TC_CH20_ENCODER)
#define ENCODER_3_A     (TC_CH20_ENCODER_CH1_P08_1)
#define ENCODER_3_B     (TC_CH20_ENCODER_CH2_P08_2)

#define ENCODER_4       (TC_CH58_ENCODER)
#define ENCODER_4_A     (TC_CH58_ENCODER_CH1_P17_3)
#define ENCODER_4_B     (TC_CH58_ENCODER_CH2_P17_4)

extern int16 encoder[4];

void encoder_init(void);
void get_encoder(void);

#endif /* CODE_ENCODER_H_ */

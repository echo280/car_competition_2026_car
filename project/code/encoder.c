/*
 * encoder.c
 *
 * CYT4BB7 port - Encoder reading with low-pass filter
 * Ported from TC264 car_competition_2026_car/code/encoder.c
 */

#include "encoder.h"
#include "motor.h"

typedef struct {
    float dt;
    int16 input;
    int16 output[2];
} low_filter;

int16 encoder[4] = {0};

static low_filter encoder_filter1 = {0.2, 0, 0, 0};
static low_filter encoder_filter2 = {0.2, 0, 0, 0};
static low_filter encoder_filter3 = {0.2, 0, 0, 0};
static low_filter encoder_filter4 = {0.2, 0, 0, 0};

static int16 lowpass_filter(low_filter *in)
{
    int16 temp;
    temp = (int16)(in->input * in->dt + (1 - in->dt) * in->output[1]);
    in->output[0] = temp;
    in->output[1] = in->output[0];
    return in->output[0];
}

void encoder_init(void)
{
    encoder_quad_init(ENCODER_1, ENCODER_1_A, ENCODER_1_B);
    encoder_quad_init(ENCODER_3, ENCODER_3_A, ENCODER_3_B);
    encoder_dir_init(ENCODER_2, ENCODER_2_A, ENCODER_2_B);
    encoder_dir_init(ENCODER_4, ENCODER_4_A, ENCODER_4_B);
}

void get_encoder(void)
{
    encoder_filter1.input = encoder_get_count(ENCODER_1);
    encoder_filter2.input = -encoder_get_count(ENCODER_2);
    encoder_filter3.input = encoder_get_count(ENCODER_3);
    encoder_filter4.input = -encoder_get_count(ENCODER_4);

    encoder[0] = lowpass_filter(&encoder_filter1);
    encoder[1] = lowpass_filter(&encoder_filter2);
    encoder[2] = lowpass_filter(&encoder_filter3);
    encoder[3] = lowpass_filter(&encoder_filter4);

    // Stall protection: stop motors if encoder exceeds threshold
    if (abs(encoder[0]) > 1000 || abs(encoder[1]) > 1000
     || abs(encoder[2]) > 1000 || abs(encoder[3]) > 1000) {
        motor_stop();
    }

    encoder_clear_count(ENCODER_1);
    encoder_clear_count(ENCODER_2);
    encoder_clear_count(ENCODER_3);
    encoder_clear_count(ENCODER_4);
}

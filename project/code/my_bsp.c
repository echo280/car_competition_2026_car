/*
 * my_bsp.c
 *
 * CYT4BB7 port - Board support package initialization
 * Ported from TC264 car_competition_2026_car/code/my_bsp.c
 */

#include "my_bsp.h"
#include "button.h"

void bee(uint8 count)
{
    uint8 i;
    for (i = 0; i < count; i++) {
        gpio_set_level(BEEP, GPIO_HIGH);
        system_delay_ms(100);
        gpio_set_level(BEEP, GPIO_LOW);
        system_delay_ms(100);
    }
}

void bsp_init(void)
{
    // Buzzer
    gpio_init(BEEP, GPO, GPIO_LOW, GPO_PUSH_PULL);

    // Button init
    button_init();

    // Encoder init
    encoder_init();

    // Motor init
    motor_init();

    // IMU660RA init
    while (imu660ra_init()) {
        system_delay_ms(500);
    }
    offset();
}

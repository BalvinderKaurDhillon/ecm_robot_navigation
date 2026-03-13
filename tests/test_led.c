/*
 * test_led.c
 * Cycles the RGB color LED through red, green, blue (1 s each), then
 * all on (2 s) and off (1 s). Repeats indefinitely.
 */
#include <xc.h>
#include <stdint.h>
#include "color_led.h"

#pragma config FEXTOSC = HS
#pragma config RSTOSC = EXTOSC_4PLL
#pragma config WDTE = OFF
#pragma config PPS1WAY = OFF

#define _XTAL_FREQ 64000000

/* R=RG0, G=RE7, B=RA3 - drive directly for per-channel test */
#define LED_R  LATGbits.LATG0
#define LED_G  LATEbits.LATE7
#define LED_B  LATAbits.LATA3

void main(void)
{
    color_led_init();

    for (;;) {
        LED_R = 1; LED_G = 0; LED_B = 0;
        __delay_ms(1000);
        LED_R = 0; LED_G = 1; LED_B = 0;
        __delay_ms(1000);
        LED_R = 0; LED_G = 0; LED_B = 1;
        __delay_ms(1000);
        color_led_on();
        __delay_ms(2000);
        color_led_off();
        __delay_ms(1000);
    }
}

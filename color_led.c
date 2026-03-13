/*
 * File:   color_led.c
 * Description: Controls the three illumination LEDs (red, green, blue) on
 *              the colour click board. Used to illuminate colour cards one
 *              LED at a time for the sequential sensing method.
 * Input: None.
 * Output: Digital high/low on RG0 (red), RE7 (green), RA3 (blue).
 * Assumptions: Pins are configured as digital outputs by color_led_init().
 */

#include <xc.h>
#include "color_led.h"

/* Illumination: R=RG0, G=RE7, B=RE3 */
#define LED_R_TRIS  TRISGbits.TRISG0
#define LED_G_TRIS  TRISEbits.TRISE7
#define LED_B_TRIS  TRISAbits.TRISA3
#define LED_R_LAT   LATGbits.LATG0
#define LED_G_LAT   LATEbits.LATE7
#define LED_B_LAT   LATAbits.LATA3

/* Set R, G, B LED pins as digital outputs and clear analog select bits. */
void color_led_init(void)
{
    LED_R_TRIS = 0;
    LED_G_TRIS = 0;
    LED_B_TRIS = 0;
    ANSELGbits.ANSELG0 = 0;
    ANSELEbits.ANSELE7 = 0;
    ANSELAbits.ANSELA3 = 0;
}

/* Turn all three LEDs on (white light). */
void color_led_on(void)
{
    LED_R_LAT = 1;
    LED_G_LAT = 1;
    LED_B_LAT = 1;
}

/* Turn all three LEDs off. */
void color_led_off(void)
{
    LED_R_LAT = 0;
    LED_G_LAT = 0;
    LED_B_LAT = 0;
}

/* Turn on only the red LED (green and blue off). */
void color_led_red_only(void)
{
    LED_G_LAT = 0;
    LED_B_LAT = 0;
    LED_R_LAT = 1;
}

/* Turn on only the green LED (red and blue off). */
void color_led_green_only(void)
{
    LED_R_LAT = 0;
    LED_B_LAT = 0;
    LED_G_LAT = 1;
}

/* Turn on only the blue LED (red and green off). */
void color_led_blue_only(void)
{
    LED_R_LAT = 0;
    LED_G_LAT = 0;
    LED_B_LAT = 1;
}
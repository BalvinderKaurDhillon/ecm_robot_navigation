#include <xc.h>
#include "color_led.h"

/* Illumination: R=RG0, G=RE7, B=RE3 */
#define LED_R_TRIS  TRISGbits.TRISG0
#define LED_G_TRIS  TRISEbits.TRISE7
#define LED_B_TRIS  TRISAbits.TRISA3
#define LED_R_LAT   LATGbits.LATG0
#define LED_G_LAT   LATEbits.LATE7
#define LED_B_LAT   LATAbits.LATA3

void color_led_init(void)
{
    LED_R_TRIS = 0;
    LED_G_TRIS = 0;
    LED_B_TRIS = 0;
    ANSELGbits.ANSELG0 = 0;
    ANSELEbits.ANSELE7 = 0;
    ANSELAbits.ANSELA3 = 0;
}

void color_led_on(void)
{
    LED_R_LAT = 1;
    LED_G_LAT = 1;
    LED_B_LAT = 1;
}

void color_led_off(void)
{
    LED_R_LAT = 0;
    LED_G_LAT = 0;
    LED_B_LAT = 0;
}

void color_led_red_only(void)
{
    LED_G_LAT = 0;
    LED_B_LAT = 0;
    LED_R_LAT = 1;
}

void color_led_green_only(void)
{
    LED_R_LAT = 0;
    LED_B_LAT = 0;
    LED_G_LAT = 1;
}

void color_led_blue_only(void)
{
    LED_R_LAT = 0;
    LED_G_LAT = 0;
    LED_B_LAT = 1;
}
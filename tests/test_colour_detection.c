/*
 * File:   test_colour_detection.c
 * Description: Standalone test for the colour detection pipeline. Reads a
 *              colour card using the sequential RGB method and prints the
 *              raw and normalised values over UART so we can verify the
 *              sensor readings and nearest-neighbour matching.
 * Input: Colour sensor via I2C; UART Enter key to trigger a read.
 * Output: UART log of measured RGB ratios and identified colour name.
 * Assumptions: Calibration data is already in EEPROM.
 */

#pragma config FEXTOSC = HS
#pragma config RSTOSC = EXTOSC_4PLL
#pragma config WDTE = OFF
#pragma config PPS1WAY = OFF

#include <xc.h>
#include <stdint.h>
#include "color.h"
#include "uart.h"
#include "color_led.h"

#define _XTAL_FREQ 64000000
#define BUF_SIZE 32

static char s_buf[BUF_SIZE];

static void uart_dec16(uint16_t v)
{
    char *p = s_buf;
    uint16_t div = 10000u;
    uint8_t started = 0;
    while (div > 0u) {
        uint8_t d = (uint8_t)(v / div);
        if (d != 0u || started || div == 1u) {
            *p++ = (char)('0' + d);
            started = 1;
        }
        v %= div;
        div /= 10u;
    }
    *p = '\0';
    uart_send_string(s_buf);
}

void main(void)
{
    uart_init();
    color_click_init();
    color_load_calibration();
    color_led_init();
    color_led_on();

    for (;;) {
        Colour_t result = read_colour_with_retry();

        uart_send_string("Colour: ");
        switch(result) {
            case COLOUR_RED:        uart_send_string("RED");        break;
            case COLOUR_GREEN:      uart_send_string("GREEN");      break;
            case COLOUR_BLUE:       uart_send_string("BLUE");       break;
            case COLOUR_YELLOW:     uart_send_string("YELLOW");     break;
            case COLOUR_PINK:       uart_send_string("PINK");       break;
            case COLOUR_ORANGE:     uart_send_string("ORANGE");     break;
            case COLOUR_LIGHT_BLUE: uart_send_string("LIGHT BLUE"); break;
            case COLOUR_WHITE:      uart_send_string("WHITE");      break;
            case COLOUR_BLACK:      uart_send_string("BLACK");      break;
            case COLOUR_UNKNOWN:    uart_send_string("UNKNOWN");    break;
            default:                uart_send_string("???");        break;
        }
        uart_send_string("\r\n");

        __delay_ms(2000);
    }
}

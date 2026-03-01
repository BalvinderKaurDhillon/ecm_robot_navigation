#include <xc.h>
#include <stdint.h>
#include "color.h"
#include "uart.h"
#include "color_led.h"

#pragma config FEXTOSC = HS
#pragma config RSTOSC = EXTOSC_4PLL
#pragma config WDTE = OFF
#pragma config PPS1WAY = OFF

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
    color_led_init();
    color_led_on();
    for (;;) {
        RGBC_t reading;
        color_read_RGBC(&reading);

        uart_send_string("R:");
        uart_dec16(reading.r);
        uart_send_string(" G:");
        uart_dec16(reading.g);
        uart_send_string(" B:");
        uart_dec16(reading.b);
        uart_send_string(" C:");
        uart_dec16(reading.c);
        uart_send_string("\r\n");

        __delay_ms(500);
    }
}

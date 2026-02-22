#include <xc.h>
#include <stdint.h>
#include <stdio.h>
#include "color.h"
#include "uart.h"
#include "color_led.h"

#define _XTAL_FREQ 64000000

void main(void)
{
    uart_init();
    color_click_init();
    color_led_init();
    color_led_on();

    for (;;) {
        uint16_t c = color_read_Clear();
        printf("%u\r\n", (unsigned)c);
        __delay_ms(200);
    }
}

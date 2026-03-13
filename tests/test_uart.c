/*
 * test_uart.c
 * Basic UART TX test. Continuously sends "UART OK: NNNNN" (5-digit counter)
 * every 500 ms to verify UART transmit.
 */
#include <xc.h>
#include <stdint.h>
#include "uart.h"

#pragma config FEXTOSC = HS
#pragma config RSTOSC = EXTOSC_4PLL
#pragma config WDTE = OFF
#pragma config PPS1WAY = OFF

#define _XTAL_FREQ 64000000

#define BUF_SIZE 24
static char s_buf[BUF_SIZE];

void main(void)
{
    uint16_t counter = 0u;
    uart_init();

    for (;;) {
        uint8_t n = 0;
        s_buf[n++] = 'U';
        s_buf[n++] = 'A';
        s_buf[n++] = 'R';
        s_buf[n++] = 'T';
        s_buf[n++] = ' ';
        s_buf[n++] = 'O';
        s_buf[n++] = 'K';
        s_buf[n++] = ':';
        s_buf[n++] = ' ';
        s_buf[n++] = '0' + (counter / 10000u) % 10u;
        s_buf[n++] = '0' + (counter / 1000u) % 10u;
        s_buf[n++] = '0' + (counter / 100u) % 10u;
        s_buf[n++] = '0' + (counter / 10u) % 10u;
        s_buf[n++] = '0' + counter % 10u;
        s_buf[n++] = '\r';
        s_buf[n++] = '\n';
        s_buf[n] = '\0';
        uart_send_string(s_buf);
        counter++;
        __delay_ms(500);
    }
}

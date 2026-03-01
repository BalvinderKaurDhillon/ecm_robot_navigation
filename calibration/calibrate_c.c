/*
 * C threshold calibration: sample Clear channel for 9 colored cards at 3-4 cm,
 * compute per-card average, then threshold = max(averages) * 11/10. Output over
 * UART for manual copy or script to update color_calibration.h. Interrupt fires
 * when C drops below this threshold.
 */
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

#define NUM_CARDS        9u
#define SAMPLES_PER_CARD 24u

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

static void prompt_card(uint8_t n)
{
    uart_send_string("Place card ");
    s_buf[0] = (char)('0' + n);
    s_buf[1] = '\0';
    uart_send_string(s_buf);
    uart_send_string(" at 3-4cm, then press Enter\r\n");
}

static void wait_for_enter(void)
{
    for (;;) {
        char c = uart_read_char();
        if (c == '\r' || c == '\n')
            break;
    }
}

void main(void)
{
    uint16_t avgs[NUM_CARDS];
    uint8_t card;
    uint16_t max_avg;
    uint16_t threshold;
    uint8_t i;

    uart_init();
    color_click_init();
    color_led_init();
    color_led_on();

    uart_send_string("C threshold calibration: 9 cards at 3-4 cm.\r\n");

    for (card = 0u; card < NUM_CARDS; card++) {
        prompt_card(card + 1u);
        wait_for_enter();

        {
            uint32_t sum = 0u;
            uint8_t s;
            RGBC_t reading;
            for (s = 0u; s < SAMPLES_PER_CARD; s++) {
                color_read_RGBC(&reading);
                sum += (uint32_t)reading.c;
                __delay_ms(110);
            }
            avgs[card] = (uint16_t)(sum / (uint32_t)SAMPLES_PER_CARD);
        }

        uart_send_string("CARD_");
        s_buf[0] = (char)('0' + (card + 1u));
        s_buf[1] = '\0';
        uart_send_string(s_buf);
        uart_send_string("_AVG:");
        uart_dec16(avgs[card]);
        uart_send_string("\r\n");
    }

    max_avg = avgs[0u];
    for (i = 1u; i < NUM_CARDS; i++) {
        if (avgs[i] > max_avg)
            max_avg = avgs[i];
    }
    threshold = (uint16_t)((uint32_t)max_avg * 11u / 10u);

    uart_send_string("THRESHOLD:");
    uart_dec16(threshold);
    uart_send_string("\r\n");
    uart_send_string("DONE. Copy THRESHOLD value into color_calibration.h or run script.\r\n");

    for (;;) {
        __delay_ms(1000);
    }
}

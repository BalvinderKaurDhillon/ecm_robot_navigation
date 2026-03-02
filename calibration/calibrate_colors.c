/*
 * Color calibration: sample RGBC for 9 colored cards, compute:
 * - Per-color RGB ratios (for identify_colour)
 * - Per-color C range (c_low, c_high)
 * - Global C proximity threshold (max of all C averages * 110%)
 * Store all values to EEPROM.
 */
#pragma config FEXTOSC = HS
#pragma config RSTOSC = EXTOSC_4PLL
#pragma config WDTE = OFF
#pragma config PPS1WAY = OFF

#include <xc.h>
#include <stdint.h>
#include "calibration.h"
#include "eeprom.h"
#include "color.h"
#include "uart.h"
#include "color_led.h"

#define _XTAL_FREQ 64000000

#define NUM_CARDS        9u
#define SAMPLES_PER_CARD 24u
#define BUF_SIZE         8

static char s_buf[BUF_SIZE];

static const char * const s_color_names[NUM_CARDS] = {
    "RED", "GREEN", "BLUE", "YELLOW", "PINK",
    "ORANGE", "LIGHT_BLUE", "WHITE", "BLACK"
};

static void uart_dec16(uint16_t v)
{
    char *p = s_buf;
    uint16_t div = 10000u;
    uint8_t started = 0u;
    while (div > 0u) {
        uint8_t d = (uint8_t)(v / div);
        if (d != 0u || started || div == 1u) {
            *p++ = (char)('0' + d);
            started = 1u;
        }
        v %= div;
        div /= 10u;
    }
    *p = '\0';
    uart_send_string(s_buf);
}

static void prompt_card(uint8_t n)
{
    uart_send_string("Place ");
    uart_send_string((char *)s_color_names[n]);
    uart_send_string(" card at 3-4cm, press Enter\r\n");
}

static void wait_for_enter(void)
{
    for (;;) {
        char c = uart_read_char();
        if (c == '\r' || c == '\n') {
            break;
        }
    }
}

static void write_profile(uint8_t idx, const ColorProfile_t *p_prof)
{
    uint8_t base = COLOR_CALIB_ADDR_PROFILES + (idx * COLOR_PROFILE_SIZE);
    ee_write16(base + 0u, p_prof->r_ratio);
    ee_write16(base + 2u, p_prof->g_ratio);
    ee_write16(base + 4u, p_prof->b_ratio);
    ee_write16(base + 6u, p_prof->c_low);
    ee_write16(base + 8u, p_prof->c_high);
}

void main(void)
{
    uint16_t max_c_avg = 0u;
    uint8_t card;

    uart_init();
    color_click_init();
    color_led_init();
    color_led_on();

    uart_send_string("Color calibration: 9 cards at 3-4cm\r\n");
    uart_send_string("Order: RED,GREEN,BLUE,YELLOW,PINK,ORANGE,LIGHT_BLUE,WHITE,BLACK\r\n\r\n");

    for (card = 0u; card < NUM_CARDS; card++) {
        uint32_t sum_r = 0u;
        uint32_t sum_g = 0u;
        uint32_t sum_b = 0u;
        uint32_t sum_c = 0u;
        uint16_t min_c = 0xFFFFu;
        uint16_t max_c = 0u;
        uint8_t s;
        ColorProfile_t prof;

        prompt_card(card);
        wait_for_enter();

        for (s = 0u; s < SAMPLES_PER_CARD; s++) {
            RGBC_t reading;
            color_read_RGBC(&reading);
            sum_r += (uint32_t)reading.r;
            sum_g += (uint32_t)reading.g;
            sum_b += (uint32_t)reading.b;
            sum_c += (uint32_t)reading.c;
            if (reading.c < min_c) {
                min_c = reading.c;
            }
            if (reading.c > max_c) {
                max_c = reading.c;
            }
            __delay_ms(110);
        }

        {
            uint16_t avg_r = (uint16_t)(sum_r / SAMPLES_PER_CARD);
            uint16_t avg_g = (uint16_t)(sum_g / SAMPLES_PER_CARD);
            uint16_t avg_b = (uint16_t)(sum_b / SAMPLES_PER_CARD);
            uint16_t avg_c = (uint16_t)(sum_c / SAMPLES_PER_CARD);

            if (avg_c == 0u) {
                avg_c = 1u;
            }

            prof.r_ratio = (uint16_t)(((uint32_t)avg_r * 1000u) / avg_c);
            prof.g_ratio = (uint16_t)(((uint32_t)avg_g * 1000u) / avg_c);
            prof.b_ratio = (uint16_t)(((uint32_t)avg_b * 1000u) / avg_c);
            prof.c_low   = min_c;
            prof.c_high  = max_c;

            if (avg_c > max_c_avg) {
                max_c_avg = avg_c;
            }
        }

        write_profile(card, &prof);

        uart_send_string(s_color_names[card]);
        uart_send_string(": R=");
        uart_dec16(prof.r_ratio);
        uart_send_string(" G=");
        uart_dec16(prof.g_ratio);
        uart_send_string(" B=");
        uart_dec16(prof.b_ratio);
        uart_send_string(" C=[");
        uart_dec16(prof.c_low);
        uart_send_string("-");
        uart_dec16(prof.c_high);
        uart_send_string("]\r\n");
    }

    {
        uint16_t threshold = (uint16_t)(((uint32_t)max_c_avg * 11u) / 10u);
        ee_write16(COLOR_CALIB_ADDR_THRESHOLD, threshold);
        ee_write(COLOR_CALIB_ADDR_MAGIC, COLOR_CALIB_MAGIC);

        uart_send_string("\r\nC_THRESHOLD=");
        uart_dec16(threshold);
        uart_send_string("\r\n");
    }

    uart_send_string("Calibration saved to EEPROM.\r\n");

    for (;;) {
        __delay_ms(1000);
    }
}

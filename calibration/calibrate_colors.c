/*
 * Color calibration: sequential R/G/B LED illumination per card.
 * For each card, take Clear-channel averages under each single LED.
 * Normalize to 0-255 ratios and store 3 bytes per color in EEPROM.
 * White-light Clear average is used only for proximity threshold.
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
#define SAMPLES_PER_LED  8u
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

/* Average Clear-channel over n_samples with fresh integration cycles. */
static uint16_t sample_clear_avg(uint8_t n_samples)
{
    uint32_t sum = 0u;
    uint8_t i;
    for (i = 0u; i < n_samples; i++) {
        RGBC_t rd;
        color_read_RGBC(&rd);
        sum += (uint32_t)rd.c;
    }
    return (uint16_t)(sum / n_samples);
}

static void write_profile(uint8_t idx, const ColorProfile_t *p_prof)
{
    uint8_t base = COLOR_CALIB_ADDR_PROFILES + (idx * COLOR_PROFILE_SIZE);
    ee_write(base + 0u, p_prof->seq_r);
    ee_write(base + 1u, p_prof->seq_g);
    ee_write(base + 2u, p_prof->seq_b);
}

void main(void)
{
    uint16_t min_c_white = 0xFFFFu;
    uint8_t card;

    uart_init();
    color_click_init();
    color_led_init();

    uart_send_string("Color calibration: sequential RGB\r\n");
    uart_send_string("Order: RED,GREEN,BLUE,YELLOW,PINK,ORANGE,LIGHT_BLUE,WHITE,BLACK\r\n\r\n");

    for (card = 0u; card < NUM_CARDS; card++) {
        uint16_t cr;
        uint16_t cg;
        uint16_t cb;
        uint16_t c_white;
        uint32_t total;
        ColorProfile_t prof;

        prompt_card(card);
        wait_for_enter();

        /* Red LED only */
        color_led_red_only();
        __delay_ms(10);
        cr = sample_clear_avg(SAMPLES_PER_LED);

        /* Green LED only */
        color_led_green_only();
        __delay_ms(10);
        cg = sample_clear_avg(SAMPLES_PER_LED);

        /* Blue LED only */
        color_led_blue_only();
        __delay_ms(10);
        cb = sample_clear_avg(SAMPLES_PER_LED);

        /* White (all LEDs) for proximity threshold tracking */
        color_led_on();
        __delay_ms(10);
        c_white = sample_clear_avg(SAMPLES_PER_LED);

        color_led_off();

        total = (uint32_t)cr + (uint32_t)cg + (uint32_t)cb;
        if (total == 0u) {
            total = 1u;
        }

        prof.seq_r = (uint8_t)(((uint32_t)cr * 255u) / total);
        prof.seq_g = (uint8_t)(((uint32_t)cg * 255u) / total);
        prof.seq_b = (uint8_t)(((uint32_t)cb * 255u) / total);

        if (c_white < min_c_white) {
            min_c_white = c_white;
        }

        write_profile(card, &prof);

        uart_send_string(s_color_names[card]);
        uart_send_string(": R=");
        uart_dec16(prof.seq_r);
        uart_send_string(" G=");
        uart_dec16(prof.seq_g);
        uart_send_string(" B=");
        uart_dec16(prof.seq_b);
        uart_send_string(" (Cr=");
        uart_dec16(cr);
        uart_send_string(" Cg=");
        uart_dec16(cg);
        uart_send_string(" Cb=");
        uart_dec16(cb);
        uart_send_string(")\r\n");
    }

    {
        /* threshold = 80% of min white-light Clear average seen — fires when C exceeds this */
        uint16_t threshold = (uint16_t)(((uint32_t)min_c_white * 8u) / 10u);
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

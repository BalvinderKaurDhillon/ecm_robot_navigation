#pragma config FEXTOSC = HS
#pragma config RSTOSC = EXTOSC_4PLL
#pragma config WDTE = OFF
#pragma config PPS1WAY = OFF

#include <xc.h>
#include <stdint.h>
#include "color.h"
#include "color_led.h"
#include "color_int.h"
#include "dc_motor.h"
#include "uart.h"
#include "eeprom.h"
#include "calibration/calibration.h"

#define _XTAL_FREQ       64000000
#define MOTOR_FWD_POWER  80u
#define REVERSE_MS       500u
#define REVERSE_MS_LONG  750u
#define DEFAULT_THRESHOLD   25000u
#define DEFAULT_ARC_MS      300u



#define BUF_SIZE 8
static char s_buf[BUF_SIZE];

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

static void motor_init(DC_motor *mL, DC_motor *mR)
{
    mL->power           = 0;
    mL->direction       = 1;
    mL->brakemode       = 1;
    mL->PWMperiod       = 99;
    mL->posDutyHighByte = (unsigned char *)(&CCPR2H);
    mL->negDutyHighByte = (unsigned char *)(&CCPR1H);

    mR->power           = 0;
    mR->direction       = 1;
    mR->brakemode       = 1;
    mR->PWMperiod       = 99;
    mR->posDutyHighByte = (unsigned char *)(&CCPR4H);
    mR->negDutyHighByte = (unsigned char *)(&CCPR3H);
}

static void reverse_timed(DC_motor *mL, DC_motor *mR, uint16_t ms)
{
    mL->direction = 0;
    mR->direction = 0;
    for (unsigned char i = 0u; i <= 60u; i += 10u) {
        mL->power = i;
        mR->power = i;
        setMotorPWM(mL);
        setMotorPWM(mR);
        __delay_ms(5);
    }
    delay_ms_var(ms);
    stop(mL, mR);
    __delay_ms(100);
}

static uint16_t sample_clear_avg(uint8_t n)
{
    uint32_t sum = 0u;
    uint8_t i;
    for (i = 0u; i < n; i++) {
        RGBC_t rd;
        color_read_RGBC(&rd);
        sum += (uint32_t)rd.c;
    }
    return (uint16_t)(sum / n);
}

static void measure_profile(ColorProfile_t *p_out)
{
    uint16_t cr, cg, cb;
    uint32_t total;

    color_led_red_only();
    __delay_ms(10);
    cr = sample_clear_avg(8u);

    color_led_green_only();
    __delay_ms(10);
    cg = sample_clear_avg(8u);

    color_led_blue_only();
    __delay_ms(10);
    cb = sample_clear_avg(8u);

    color_led_off();

    total = (uint32_t)cr + (uint32_t)cg + (uint32_t)cb;
    if (total == 0u) total = 1u;

    p_out->seq_r = (uint8_t)(((uint32_t)cr * 255u) / total);
    p_out->seq_g = (uint8_t)(((uint32_t)cg * 255u) / total);
    p_out->seq_b = (uint8_t)(((uint32_t)cb * 255u) / total);

    uart_send_string("seq R:");
    uart_dec16(p_out->seq_r);
    uart_send_string(" G:");
    uart_dec16(p_out->seq_g);
    uart_send_string(" B:");
    uart_dec16(p_out->seq_b);
    uart_send_string("\r\n");
}

static Colour_t match_profile(const ColorProfile_t *p_meas)
{
    uint8_t best_idx = 0u;
    uint32_t best_dist = 0xFFFFFFFFu;
    uint8_t i;

    for (i = 0u; i < NUM_COLOR_PROFILES; i++) {
        uint8_t base = COLOR_CALIB_ADDR_PROFILES + (i * COLOR_PROFILE_SIZE);
        int16_t dr = (int16_t)p_meas->seq_r - (int16_t)ee_read(base + 0u);
        int16_t dg = (int16_t)p_meas->seq_g - (int16_t)ee_read(base + 1u);
        int16_t db = (int16_t)p_meas->seq_b - (int16_t)ee_read(base + 2u);
        if (dr < 0) dr = -dr;
        if (dg < 0) dg = -dg;
        if (db < 0) db = -db;
        uint32_t dist = (uint32_t)dr + (uint32_t)dg + (uint32_t)db;
        if (dist < best_dist) {
            best_dist = dist;
            best_idx = i;
        }
    }
    return (Colour_t)best_idx;
}

static void execute_instruction(Colour_t colour, DC_motor *mL, DC_motor *mR,
                                uint16_t arc_ms)
{
    switch (colour) {
        case COLOUR_RED:
            uart_send_string("Action: reverse + R90\r\n");
            reverse_timed(mL, mR, REVERSE_MS);
            turnRight90(mL, mR);
            break;
        case COLOUR_GREEN:
            uart_send_string("Action: reverse + L90\r\n");
            reverse_timed(mL, mR, REVERSE_MS);
            turnLeft90(mL, mR);
            break;
        case COLOUR_BLUE:
            uart_send_string("Action: reverse + 180\r\n");
            reverse_timed(mL, mR, REVERSE_MS);
            turn180(mL, mR);
            break;
        case COLOUR_YELLOW:
            uart_send_string("Action: long reverse + R90\r\n");
            reverse_timed(mL, mR, REVERSE_MS_LONG);
            turnRight90(mL, mR);
            break;
        case COLOUR_PINK:
            uart_send_string("Action: long reverse + L90\r\n");
            reverse_timed(mL, mR, REVERSE_MS_LONG);
            turnLeft90(mL, mR);
            break;
        case COLOUR_ORANGE:
            uart_send_string("Action: reverse + R135\r\n");
            reverse_timed(mL, mR, REVERSE_MS);
            turnRight135(mL, mR);
            break;
        case COLOUR_LIGHT_BLUE:
            uart_send_string("Action: reverse + L135\r\n");
            reverse_timed(mL, mR, REVERSE_MS);
            turnLeft135(mL, mR);
            break;
        case COLOUR_WHITE:
            uart_send_string("Action: WHITE - finish\r\n");
            break;
        case COLOUR_BLACK:
            uart_send_string("Action: BLACK - wall\r\n");
            break;
        default:
            uart_send_string("Action: UNKNOWN\r\n");
            break;
    }
}

void main(void)
{
    uart_init();
    color_click_init();
    color_led_init();
    initDCmotorsPWM(99);

    DC_motor motorL, motorR;
    motor_init(&motorL, &motorR);

    /* load threshold from EEPROM */
    uint16_t threshold;
    if (ee_read(COLOR_CALIB_ADDR_MAGIC) == COLOR_CALIB_MAGIC) {
        threshold = ee_read16(COLOR_CALIB_ADDR_THRESHOLD);
        uart_send_string("Color calib loaded\r\n");
    } else {
        threshold = DEFAULT_THRESHOLD;
        uart_send_string("No color calib - default threshold\r\n");
    }

    /* load arc timing from EEPROM */
    uint16_t arc_ms;
    if (ee_read(CALIB_ADDR_MAGIC) == CALIB_MAGIC) {
        arc_ms = ee_read16(CALIB_ADDR_ARC_MS);
        uart_send_string("Motor calib loaded\r\n");
    } else {
        arc_ms = DEFAULT_ARC_MS;
        uart_send_string("No motor calib - default timing\r\n");
    }

    color_int_init(threshold);

    __delay_ms(2000);
    uart_send_string("Starting...\r\n");

    for (;;) {
        /* drive forward */
        color_led_on();
        motorL.power = MOTOR_FWD_POWER;
        motorR.power = MOTOR_FWD_POWER;
        motorL.direction = 1;
        motorR.direction = 1;
        setMotorPWM(&motorL);
        setMotorPWM(&motorR);

        /* wait for card */
        while (!color_int_triggered()) {}

        stop(&motorL, &motorR);
        color_int_clear();
        uart_send_string("STOPPED\r\n");
        __delay_ms(200);

        /* measure and identify colour */
        ColorProfile_t measured;
        measure_profile(&measured);
        Colour_t result = match_profile(&measured);

        uart_send_string("Colour: ");
        switch (result) {
            case COLOUR_RED:        uart_send_string("RED");        break;
            case COLOUR_GREEN:      uart_send_string("GREEN");      break;
            case COLOUR_BLUE:       uart_send_string("BLUE");       break;
            case COLOUR_YELLOW:     uart_send_string("YELLOW");     break;
            case COLOUR_PINK:       uart_send_string("PINK");       break;
            case COLOUR_ORANGE:     uart_send_string("ORANGE");     break;
            case COLOUR_LIGHT_BLUE: uart_send_string("LIGHT BLUE"); break;
            case COLOUR_WHITE:      uart_send_string("WHITE");      break;
            case COLOUR_BLACK:      uart_send_string("BLACK");      break;
            default:                uart_send_string("UNKNOWN");    break;
        }
        uart_send_string("\r\n");

        if (result == COLOUR_WHITE) {
            uart_send_string("Maze complete.\r\n");
            for (;;) {}
        }

        execute_instruction(result, &motorL, &motorR, arc_ms);

        color_int_init(threshold);
        __delay_ms(200);
    }
}
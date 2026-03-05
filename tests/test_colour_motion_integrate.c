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
#include "path_stack.h"
#include "uart.h"
#include "eeprom.h"
#include "calibration/calibration.h"

#define _XTAL_FREQ       64000000
#define MOTOR_FWD_POWER  80u
#define FWD_ACCUM_MAX    0x3FFFu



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
    drive_timed(mL, mR, 1u, ms, PATH_DRIVE_POWER);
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
                                uint16_t one_square_ms, uint8_t do_record)
{
    uint16_t rev_ms;
    switch (colour) {
        case COLOUR_RED:
            uart_send_string("Action: reverse + R90\r\n");
            rev_ms = one_square_ms;
            reverse_timed(mL, mR, rev_ms);
            turnRight90(mL, mR);
            if (do_record) {
                if (!path_push_move(1u, rev_ms)) { color_led_on(); __delay_ms(200); color_led_off(); }
                if (!path_push_turn(0u, PATH_ANGLE_90)) { color_led_on(); __delay_ms(200); color_led_off(); }
            }
            break;
        case COLOUR_GREEN:
            uart_send_string("Action: reverse + L90\r\n");
            rev_ms = one_square_ms;
            reverse_timed(mL, mR, rev_ms);
            turnLeft90(mL, mR);
            if (do_record) {
                if (!path_push_move(1u, rev_ms)) { color_led_on(); __delay_ms(200); color_led_off(); }
                path_push_turn(1u, PATH_ANGLE_90);
            }
            break;
        case COLOUR_BLUE:
            uart_send_string("Action: reverse + 180\r\n");
            rev_ms = one_square_ms;
            reverse_timed(mL, mR, rev_ms);
            turn180(mL, mR);
            if (do_record) {
                if (!path_push_move(1u, rev_ms)) { color_led_on(); __delay_ms(200); color_led_off(); }
                if (!path_push_turn(0u, PATH_ANGLE_180)) { color_led_on(); __delay_ms(200); color_led_off(); }
            }
            break;
        case COLOUR_YELLOW:
            uart_send_string("Action: long reverse + R90\r\n");
            rev_ms = (uint16_t)(2u * (uint32_t)one_square_ms);
            reverse_timed(mL, mR, rev_ms);
            turnRight90(mL, mR);
            if (do_record) {
                if (!path_push_move(1u, rev_ms)) { color_led_on(); __delay_ms(200); color_led_off(); }
                path_push_turn(0u, PATH_ANGLE_90);
            }
            break;
        case COLOUR_PINK:
            uart_send_string("Action: long reverse + L90\r\n");
            rev_ms = (uint16_t)(2u * (uint32_t)one_square_ms);
            reverse_timed(mL, mR, rev_ms);
            turnLeft90(mL, mR);
            if (do_record) {
                if (!path_push_move(1u, rev_ms)) { color_led_on(); __delay_ms(200); color_led_off(); }
                if (!path_push_turn(1u, PATH_ANGLE_90)) { color_led_on(); __delay_ms(200); color_led_off(); }
            }
            break;
        case COLOUR_ORANGE:
            uart_send_string("Action: reverse + R135\r\n");
            rev_ms = one_square_ms;
            reverse_timed(mL, mR, rev_ms);
            turnRight135(mL, mR);
            if (do_record) {
                if (!path_push_move(1u, rev_ms)) { color_led_on(); __delay_ms(200); color_led_off(); }
                if (!path_push_turn(0u, PATH_ANGLE_135)) { color_led_on(); __delay_ms(200); color_led_off(); }
            }
            break;
        case COLOUR_LIGHT_BLUE:
            uart_send_string("Action: reverse + L135\r\n");
            rev_ms = one_square_ms;
            reverse_timed(mL, mR, rev_ms);
            turnLeft135(mL, mR);
            if (do_record) {
                if (!path_push_move(1u, rev_ms)) { color_led_on(); __delay_ms(200); color_led_off(); }
                if (!path_push_turn(1u, PATH_ANGLE_135)) { color_led_on(); __delay_ms(200); color_led_off(); }
            }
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

    /* load motor calibration from EEPROM */
    uint16_t arc_ms;
    uint16_t fwd_ms;
    if (ee_read(CALIB_ADDR_MAGIC) == CALIB_MAGIC) {
        arc_ms = ee_read16(CALIB_ADDR_ARC_MS);
        fwd_ms = ee_read16(CALIB_ADDR_FWD_MS);
        uart_send_string("Motor calib loaded\r\n");
    } else {
        arc_ms = ARC_DEFAULT_MS;
        fwd_ms = FWD_DEFAULT_MS;
        uart_send_string("No motor calib - default timing\r\n");
    }
    dc_motor_set_turn_ms(arc_ms / 4u);

    color_led_on();
    __delay_ms(200);
    uint16_t ambient = color_sample_ambient(8u);
    color_int_init(ambient);

    path_init();
    __delay_ms(2000);
    uart_send_string("Starting...\r\n");

    uint16_t fwd_accum_ms = 0u;
    uint8_t black_count = 0u;

    for (;;) {
        color_led_on();
        motorL.power = MOTOR_FWD_POWER;
        motorR.power = MOTOR_FWD_POWER;
        motorL.direction = 1;
        motorR.direction = 1;
        setMotorPWM(&motorL);
        setMotorPWM(&motorR);

        while (!color_int_triggered()) {
            __delay_ms(1);
            if (fwd_accum_ms < FWD_ACCUM_MAX) fwd_accum_ms++;
        }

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
            if (fwd_accum_ms > 0u && !path_push_move(0u, fwd_accum_ms)) {
                color_led_on(); __delay_ms(200); color_led_off();
            }
            path_retrace(&motorL, &motorR);
            for (uint8_t i = 0u; i < 10u; i++) {
                color_led_on();
                __delay_ms(300);
                color_led_off();
                __delay_ms(300);
            }
            for (;;) {}
        }

        if (result == COLOUR_BLACK) {
            black_count++;
            if (black_count >= 3u) {
                if (fwd_accum_ms > 0u && !path_push_move(0u, fwd_accum_ms)) {
                    color_led_on(); __delay_ms(200); color_led_off();
                }
                path_retrace(&motorL, &motorR);
                for (uint8_t i = 0u; i < 10u; i++) {
                    color_led_on();
                    __delay_ms(300);
                    color_led_off();
                    __delay_ms(300);
                }
                for (;;) {}
            }
            if (path_is_empty()) {
                drive_timed(&motorL, &motorR, 1u, fwd_accum_ms, PATH_DRIVE_POWER);
                fwd_accum_ms = 0u;
                for (;;) {}
            }
            path_recover(&motorL, &motorR, fwd_accum_ms);
            fwd_accum_ms = 0u;
            color_int_init(ambient);
            __delay_ms(200);
            measure_profile(&measured);
            result = match_profile(&measured);
            if (result == COLOUR_WHITE) {
                uart_send_string("WHITE after recovery\r\n");
                path_retrace(&motorL, &motorR);
                for (uint8_t i = 0u; i < 10u; i++) {
                    color_led_on();
                    __delay_ms(300);
                    color_led_off();
                    __delay_ms(300);
                }
                for (;;) {}
            }
            if (result != COLOUR_BLACK) black_count = 0u;
            execute_instruction(result, &motorL, &motorR, fwd_ms, 1u);
            color_int_init(ambient);
            __delay_ms(200);
            continue;
        }

        if (fwd_accum_ms > 0u && !path_push_move(0u, fwd_accum_ms)) {
            color_led_on();
            __delay_ms(200);
            color_led_off();
        }
        fwd_accum_ms = 0u;
        black_count = 0u;
        execute_instruction(result, &motorL, &motorR, fwd_ms, 1u);

        color_int_init(ambient);
        __delay_ms(200);
    }
}
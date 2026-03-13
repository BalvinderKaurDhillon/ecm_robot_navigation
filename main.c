/* -----
File name:   main.c
Description: Main application for the buggy. It drives
             forward until the color sensor detects a colored card (via a
             clear-channel interrupt), stops, identifies the color, and
             executes the corresponding turn instruction from the lookup table.
             Every move and turn is pushed onto the path stack. When a white
             card is detected, the robot retraces the entire recorded path back
             to the start. Black cards indicate dead ends and trigger a partial
             recovery before resuming exploration.
Inputs:      Color sensor interrupt, EEPROM calibration values
Outputs:     Motor PWM drive signals, LED blink patterns, UART debug messages
Assumptions: Motor and color calibration have been saved to EEPROM using the
             respective calibration programs. The color sensor interrupt fires
             when the clear channel exceeds the stored ambient threshold.
             FWD_ACCUM_MAX limits the stored forward time to 14 bits (~16 s).
-----*/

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
#define FWD_ACCUM_MAX    0x3FFFu  // Maximum forward accumulator value (14 bits, same as path stack limit)

#define BUF_SIZE 8
static char s_buf[BUF_SIZE];

// Convert a uint16_t to decimal ASCII and send it over UART
static void uart_dec16(uint16_t v)
{
    char *p = s_buf;
    uint16_t div = 10000u;
    uint8_t started = 0u;
    while (div > 0u) {
        uint8_t d = (uint8_t)(v / div);
        if (d != 0u || started || div == 1u) {  // Suppress leading zeros but always print units digit
            *p++ = (char)('0' + d);
            started = 1u;
        }
        v %= div;
        div /= 10u;
    }
    *p = '\0';
    uart_send_string(s_buf);
}

// Populate the DC_motor structs for left and right motors
static void motor_init(DC_motor *mL, DC_motor *mR)
{
    mL->power           = 0;
    mL->direction       = 1;       // Start in forward direction
    mL->brakemode       = 1;       // Use brake (short decay) when stopping
    mL->PWMperiod       = 99;
    mL->posDutyHighByte = (unsigned char *)(&CCPR1H);  // CCP1 drives left motor forward
    mL->negDutyHighByte = (unsigned char *)(&CCPR2H);  // CCP2 drives left motor reverse

    mR->power           = 0;
    mR->direction       = 1;
    mR->brakemode       = 1;
    mR->PWMperiod       = 99;
    mR->posDutyHighByte = (unsigned char *)(&CCPR3H);  // CCP3 drives right motor forward
    mR->negDutyHighByte = (unsigned char *)(&CCPR4H);  // CCP4 drives right motor reverse
}

// Signal maze completion by blinking the LED 10 times
static void blink_done(void)
{
    uint8_t i;
    for (i = 0u; i < 10u; i++) {
        color_led_on();  __delay_ms(300);
        color_led_off(); __delay_ms(300);
    }
}

// Handle a black card detection
// Increments the black counter; if it has reached 3, triggers a full retrace
// Otherwise, attempts path_recover() to back out to the last junction
// Returns: 2 = unrecoverable (caller should halt), 1 = recovery done (re-init sensor and continue)
static uint8_t handle_black(DC_motor *mL, DC_motor *mR, uint16_t *p_fwd,
                            uint8_t *p_bcount, uint16_t ambient, uint16_t fwd_ms)
{
    (*p_bcount)++;
    if (*p_bcount >= 3u) {
        // Three consecutive black cards, retrace to start
        if (*p_fwd > 0u) path_push_move(0u, *p_fwd);  // Save any remaining forward distance first
        path_retrace(mL, mR);
        return 2u;
    }
    if (path_is_empty()) {
        // No prior path to recover, just reverse the accumulated distance and stop
        drive_timed(mL, mR, 1u, *p_fwd, REVERSE_STRAIGHT_POWER);
        *p_fwd = 0u;
        return 2u;
    }
    // Recover, reverse past the black card and undo the last turn+move
    path_recover(mL, mR, *p_fwd);
    *p_fwd = 0u;
    return 1u;
}

// Take n readings from the color sensor's clear channel and return their average.
// Used to sample ambient light before enabling the interrupt threshold.
static uint16_t sample_clear_avg(uint8_t n)
{
    uint32_t sum = 0u;
    uint8_t i;
    for (i = 0u; i < n; i++) {
        RGBC_t rd;
        color_read_RGBC(&rd);
        sum += (uint32_t)rd.c;  // Accumulate the clear (brightness) channel only
    }
    return (uint16_t)(sum / n);
}

// Illuminate the red, green, and blue LEDs in sequence, read the clear channel
// under each, and compute a normalized color ratio profile (each component 0-255,
// summing to 255). Prints the result over UART.
static void measure_profile(ColorProfile_t *p_out)
{
    uint16_t cr, cg, cb;
    uint32_t total;

    color_led_red_only();    // Illuminate with red LED only
    __delay_ms(10);          // Short settling time for sensor integration
    cr = sample_clear_avg(8u);

    color_led_green_only();  // Switch to green LED
    __delay_ms(10);
    cg = sample_clear_avg(8u);

    color_led_blue_only();   // Switch to blue LED
    __delay_ms(10);
    cb = sample_clear_avg(8u);

    color_led_off();

    total = (uint32_t)cr + (uint32_t)cg + (uint32_t)cb;
    if (total == 0u) total = 1u;  // Avoid divide-by-zero if sensor reads all zeros

    // Normalize each channel to a 0-255 scale relative to total response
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

// Compare the measured color profile against all stored EEPROM profiles using
// Manhattan distance (|dr| + |dg| + |db|) and return the Colour_t of the closest match.
static Colour_t match_profile(const ColorProfile_t *p_meas)
{
    uint8_t best_idx = 0u;
    uint32_t best_dist = 0xFFFFFFFFu;  // Start with maximum possible distance
    uint8_t i;

    for (i = 0u; i < NUM_COLOR_PROFILES; i++) {
        uint8_t base = COLOR_CALIB_ADDR_PROFILES + (i * COLOR_PROFILE_SIZE); // EEPROM start of profile i
        int16_t dr = (int16_t)p_meas->seq_r - (int16_t)ee_read(base + 0u);
        int16_t dg = (int16_t)p_meas->seq_g - (int16_t)ee_read(base + 1u);
        int16_t db = (int16_t)p_meas->seq_b - (int16_t)ee_read(base + 2u);
        if (dr < 0) dr = -dr;  // Absolute value (Manhattan distance component)
        if (dg < 0) dg = -dg;
        if (db < 0) db = -db;
        uint32_t dist = (uint32_t)dr + (uint32_t)dg + (uint32_t)db;
        if (dist < best_dist) {
            best_dist = dist;
            best_idx  = i;  // This profile is the new closest match
        }
    }
    return (Colour_t)best_idx;
}

void main(void)
{
    // Peripheral initialisation
    uart_init();
    color_click_init();
    color_led_init();
    initDCmotorsPWM(99);

    DC_motor motorL, motorR;
    motor_init(&motorL, &motorR);

    // Load motor calibration from EEPROM
    uint16_t arc_ms;
    uint16_t fwd_ms;
    if (ee_read(CALIB_ADDR_MAGIC) == CALIB_MAGIC) {
        arc_ms = ee_read16(CALIB_ADDR_ARC_MS);
        fwd_ms = ee_read16(CALIB_ADDR_FWD_MS);
        uart_send_string("Motor calib loaded\r\n");
    } else {
        arc_ms = ARC_DEFAULT_MS;  // Fall back to compile-time defaults if not calibrated
        fwd_ms = FWD_DEFAULT_MS;
        uart_send_string("No motor calib - default timing\r\n");
    }
    dc_motor_set_turn_ms(arc_ms / 4u);  // Derive the 45-degree base unit from the 180-degree arc time

    // Sample ambient light to set the interrupt threshold
    color_led_on();
    __delay_ms(200);
    uint16_t ambient = color_sample_ambient(8u);  // Average 8 readings with LED on for a stable baseline
    color_int_init(ambient);  // Set interrupt to fire when clear channel exceeds the ambient level

    path_init();
    __delay_ms(2000);  // Pause before starting to allow positioning the robot
    uart_send_string("Starting...\r\n");

    uint16_t fwd_accum_ms = 0u;  // Accumulated forward drive time since the last card
    uint8_t black_count   = 0u;  // Consecutive black card counter for dead-end detection

    for (;;) {
        // Drive forward until the color sensor interrupt fires
        color_led_on();
        motorL.power     = FWD_POWER;
        motorR.power     = FWD_POWER + FWD_RIGHT_BIAS;  // Small bias corrects drift
        motorL.direction = 1;
        motorR.direction = 1;
        setMotorPWM(&motorL);
        setMotorPWM(&motorR);

        while (!color_int_triggered()) {
            __delay_ms(1);
            if (fwd_accum_ms < FWD_ACCUM_MAX) fwd_accum_ms++;  // Track time driven since last card
        }

        stop(&motorL, &motorR);
        color_int_clear();
        uart_send_string("STOPPED\r\n");
        __delay_ms(200);  // Allow the buggy to fully settle before reading color

        // Identify the card color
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

        // White card: maze end found, retrace and stop
        if (result == COLOUR_WHITE) {
            uart_send_string("Maze complete.\r\n");
            if (fwd_accum_ms > 0u) path_push_move(0u, fwd_accum_ms);  // Record final forward segment
            uart_send_string("Path entries before retrace: ");
            uart_dec16(path_used());
            uart_send_string("\r\n");
            path_retrace(&motorL, &motorR);
            blink_done();
            for (;;) {}  // Halt permanently after retrace
        }

        // Black card: dead end, attempt recovery
        if (result == COLOUR_BLACK) {
            uint8_t rc = handle_black(&motorL, &motorR, &fwd_accum_ms,
                                      &black_count, ambient, fwd_ms);
            if (rc == 2u) { blink_done(); for (;;) {} }  // Unrecoverable: halt after blinking
            color_int_init(ambient);
            __delay_ms(200);
            // Re-read color after recovery to check if we are now on a valid card
            measure_profile(&measured);
            result = match_profile(&measured);
            if (result == COLOUR_WHITE) {
                uart_send_string("WHITE after recovery\r\n");
                path_retrace(&motorL, &motorR);
                blink_done();
                for (;;) {}
            }
            if (result != COLOUR_BLACK) black_count = 0u;  // Reset counter if we found a valid card
        } else {
            // Normal colored card: record the forward segment and reset counters
            if (fwd_accum_ms > 0u) path_push_move(0u, fwd_accum_ms);
            fwd_accum_ms = 0u;
            black_count  = 0u;
        }

        // Execute the turn instruction for the card color
        execute_instruction(result, &motorL, &motorR, fwd_ms, 1u);

        color_int_clear();

        // Drive one full grid square forward past the card
        color_led_on();
        fullSpeedAhead(&motorL, &motorR);
        delay_ms_var(fwd_ms);
        stop(&motorL, &motorR);

        fwd_accum_ms = fwd_ms;  // Pre-load the accumulator with the just-driven square

        // Re-initialise the color interrupt for the next card detection
        color_int_init(ambient);
        __delay_ms(200);
    }
}

/* -----
File name:   calibrate_motors.c
Description: Stand-alone calibration program for motor timing. When flashed,
             it allows interactive tuning of:
               1) Forward drive duration for exactly one grid square.
               2) 180-degree in-place turn duration.
             Commands +, -, t (test), or s (save) are sent over UART. Confirmed
             values are written to EEPROM so main.c can load them on startup.
Inputs:      Single-character commands from UART terminal (+, -, t, s)
Outputs:     UART status messages; calibrated values stored to EEPROM
Assumptions: UART is connected at 19200 baud. Motors are connected to CCP1-4
             PWM channels. An LED is connected to the color-click module output.
             This file provides its own main(), so it must be compiled as the
             sole application (not alongside main.c).
-----*/

#pragma config FEXTOSC = HS
#pragma config RSTOSC = EXTOSC_4PLL
#pragma config WDTE = OFF
#pragma config PPS1WAY = OFF

#include <xc.h>
#include <stdint.h>
#include "calibration.h"
#include "eeprom.h"
#include "dc_motor.h"
#include "color_led.h"
#include "uart.h"

#define _XTAL_FREQ 64000000

// Blink the color LED a fixed number of times as a visual status indicator
static void flash_led(uint8_t count, uint16_t on_ms, uint16_t off_ms)
{
    for (uint8_t i = 0; i < count; i++) {
        color_led_on();
        delay_ms_var(on_ms);
        color_led_off();
        delay_ms_var(off_ms);
    }
}

// Print a uint16_t value as decimal ASCII over UART
static void uart_dec16(uint16_t val)
{
    char buf[6];
    int8_t i = 0;
    if (val == 0) {
        uart_send_char('0');
        return;
    }
    // Build digits in reverse order with least significant first
    while (val > 0) {
        buf[i++] = '0' + (val % 10);
        val /= 10;
    }
    // Print in correct order with most significant first
    while (--i >= 0) {
        uart_send_char(buf[i]);
    }
}

// Print the calibration prompt showing the current value and accepted key commands
static void print_prompt(const char *label, uint16_t ms)
{
    uart_send_string((char *)label);
    uart_dec16(ms);
    uart_send_string("ms (+/-/t/s)>");
}

// Run a single turn test: ramp motor power up, hold for hold_ms, then ramp back down.
// right=1 turns right, right=0 turns left.
static void turn_test(DC_motor *p_mL, DC_motor *p_mR, uint16_t hold_ms, uint8_t right)
{
    const unsigned char turn_power = right ? TURN_POWER_RIGHT : TURN_POWER_LEFT;
    p_mL->direction = right ? 1 : 0;  // Left motor forward for right turn, reverse for left turn
    p_mR->direction = right ? 0 : 1;  // Right motor opposite to left motor

    // Ramp power up gradually to avoid wheel slip at startup
    for (unsigned char i = 0u; i <= turn_power; i += TURN_RAMP_STEP) {
        p_mL->power = i;
        p_mR->power = i;
        setMotorPWM(p_mL);
        setMotorPWM(p_mR);
        __delay_ms(5);
    }
    delay_ms_var(hold_ms);  // Hold at full turn power for the calibrated duration

    // Ramp power back down to stop smoothly
    for (unsigned char i = turn_power; i > 0u; i -= TURN_RAMP_STEP) {
        p_mL->power = i;
        p_mR->power = i;
        setMotorPWM(p_mL);
        setMotorPWM(p_mR);
        __delay_ms(5);
    }
    // Ensure motors are fully stopped
    p_mL->power = 0u;
    p_mR->power = 0u;
    setMotorPWM(p_mL);
    setMotorPWM(p_mR);
    __delay_ms(100);  // Brief pause so the robot settles before any further movement
}

// Drive straight in reverse for hold_ms, with a gradual ramp-up to avoid wheel slip
static void reverse_test(DC_motor *p_mL, DC_motor *p_mR, uint16_t hold_ms)
{
    p_mL->direction = 0;  // Reverse direction for both motors
    p_mR->direction = 0;
    for (unsigned char i = 0u; i <= REVERSE_STRAIGHT_POWER; i += TURN_RAMP_STEP) {
        unsigned char right = (unsigned char)(i + REVERSE_RIGHT_BIAS); // Apply right-side bias if needed
        p_mL->power = i;
        p_mR->power = right;
        setMotorPWM(p_mL);
        setMotorPWM(p_mR);
        __delay_ms(10);
    }
    delay_ms_var(hold_ms);
    stop(p_mL, p_mR);
}

// Interactive forward-distance calibration loop.
// one_square_ms is adjusted until the robot moves exactly one grid square,
// then the result is saved to EEPROM with 's'.
static void calib_fwd(CalibData_t *p_data, DC_motor *p_mL, DC_motor *p_mR)
{
    p_data->one_square_ms = FWD_DEFAULT_MS;  // Start from the compile-time default
    uart_send_string("P1:FWD +/-=adjust t=test s=save\r\n");

    for (;;) {
        print_prompt("FWD:", p_data->one_square_ms);
        char c = uart_read_char();  // Block for next UART command
        uart_send_char(c);
        uart_send_string("\r\n");

        switch (c) {
            case '+':
                p_data->one_square_ms += FWD_STEP_MS;  // Increase drive time
                break;
            case '-':
                if (p_data->one_square_ms > FWD_MIN_MS)
                    p_data->one_square_ms -= FWD_STEP_MS;  // Decrease drive time (clamped at minimum)
                break;
            case 't':
                // Drive forward for the current duration, pause, then reverse the same distance
                uart_send_string("FWD...\r\n");
                fullSpeedAhead(p_mL, p_mR);
                delay_ms_var(p_data->one_square_ms);
                stop(p_mL, p_mR);
                uart_send_string("Wait 5s...\r\n");
                delay_ms_var(5000);  // 5s pause to observe the stop position
                uart_send_string("REV...\r\n");
                reverse_test(p_mL, p_mR, p_data->one_square_ms);
                uart_send_string("Done\r\n");
                break;
            case 's':
                ee_write(CALIB_ADDR_MAGIC, CALIB_MAGIC);          // Write magic byte to validate data
                ee_write16(CALIB_ADDR_FWD_MS, p_data->one_square_ms);
                uart_send_string("FWD saved\r\n");
                return;  // Advance to turn calibration
            default:
                break;
        }
    }
}

// Interactive 180-degree turn calibration loop.
// arc_duration_ms is adjusted until the robot rotates exactly 180 degrees,
// then the result is saved to EEPROM with 's'.
static void calib_turn(CalibData_t *p_data, DC_motor *p_mL, DC_motor *p_mR)
{
    p_data->arc_duration_ms = ARC_DEFAULT_MS;  // Start from the compile-time default
    uart_send_string("P2:TURN 180 +/-=adjust t=test s=save\r\n");
    flash_led(3, 100, 100);  // Three quick blinks to signal start of phase 2

    for (;;) {
        print_prompt("TURN_180:", p_data->arc_duration_ms);
        char c = uart_read_char();
        uart_send_char(c);
        uart_send_string("\r\n");

        switch (c) {
            case '+':
                p_data->arc_duration_ms += ARC_STEP_MS;  // Increase turn duration
                break;
            case '-':
                if (p_data->arc_duration_ms > ARC_MIN_MS)
                    p_data->arc_duration_ms -= ARC_STEP_MS;  // Decrease turn duration (clamped)
                break;
            case 't':
                // Test right then left 180 so the robot ends back at its starting position
                uart_send_string("RIGHT 180 TEST...\r\n");
                turn_test(p_mL, p_mR, p_data->arc_duration_ms, 1);
                uart_send_string("Wait 5s...\r\n");
                delay_ms_var(5000);
                uart_send_string("LEFT 180 TEST...\r\n");
                turn_test(p_mL, p_mR, p_data->arc_duration_ms, 0);
                uart_send_string("Done\r\n");
                break;
            case 's':
                ee_write16(CALIB_ADDR_ARC_MS, p_data->arc_duration_ms);
                uart_send_string("TURN_180 saved\r\n");
                return;  // Calibration complete
            default:
                break;
        }
    }
}

// Run both calibration phases in sequence (forward then turn)
void calib_run(CalibData_t *p_data, DC_motor *p_mL, DC_motor *p_mR)
{
    flash_led(5, 200, 200);  // Five blinks to signal the calibration tool is ready
    calib_fwd(p_data, p_mL, p_mR);
    calib_turn(p_data, p_mL, p_mR);
    uart_send_string("Calibration (180-based) complete\r\n");
}

// Entry point for the calibration firmware
void main(void)
{
    uart_init();
    color_led_init();
    initDCmotorsPWM(99);

    // Configure left motor (CCP1/CCP2 channels)
    DC_motor motorL, motorR;
    motorL.power = 0; motorL.direction = 1; motorL.brakemode = 1;
    motorL.PWMperiod = 99;
    motorL.posDutyHighByte = (unsigned char *)(&CCPR1H);
    motorL.negDutyHighByte = (unsigned char *)(&CCPR2H);

    // Configure right motor (CCP3/CCP4 channels)
    motorR.power = 0; motorR.direction = 1; motorR.brakemode = 1;
    motorR.PWMperiod = 99;
    motorR.posDutyHighByte = (unsigned char *)(&CCPR3H);
    motorR.negDutyHighByte = (unsigned char *)(&CCPR4H);

    ee_write(CALIB_ADDR_MAGIC, 0xFF);  // Invalidate any existing motor calibration before starting

    CalibData_t calib;
    uart_send_string("Motor calibration (180-based)\r\n");
    calib_run(&calib, &motorL, &motorR);

    uart_send_string("Done. Values saved to EEPROM.\r\n");
    for (;;);  // Halt; cycle power or reflash to run the main application
}

/*
 * File:   test_colour_motion.c
 * Description: Test program that links colour detection to motor actions.
 *              Calibrates the 45-degree turn time, then loops: drive forward,
 *              detect a card, reverse-arc, and execute the colour-mapped turn.
 *              Useful for tuning turn timing and verifying the full pipeline.
 * Input: Colour sensor via I2C; motors via PWM.
 * Output: Motor actions corresponding to detected colours; UART debug log.
 * Assumptions: Calibration profiles in EEPROM; motors initialised.
 */

#pragma config FEXTOSC = HS
#pragma config RSTOSC = EXTOSC_4PLL
#pragma config WDTE = OFF
#pragma config PPS1WAY = OFF

#include <xc.h>
#include <stdint.h>
#include "calibration/calibration.h"
#include "eeprom.h"
#include "dc_motor.h"
#include "color_led.h"
#include "uart.h"

#define _XTAL_FREQ 64000000

static void flash_led(uint8_t count, uint16_t on_ms, uint16_t off_ms)
{
    for (uint8_t i = 0; i < count; i++) {
        color_led_on();
        delay_ms_var(on_ms);
        color_led_off();
        delay_ms_var(off_ms);
    }
}

static void uart_dec16(uint16_t val)
{
    char buf[6];
    int8_t i = 0;
    if (val == 0) {
        uart_send_char('0');
        return;
    }
    while (val > 0) {
        buf[i++] = '0' + (val % 10);
        val /= 10;
    }
    while (--i >= 0) {
        uart_send_char(buf[i]);
    }
}

static void print_prompt(const char *label, uint16_t ms)
{
    uart_send_string((char *)label);
    uart_dec16(ms);
    uart_send_string("ms (+/-/t/s)>");
}

static void turn_test(DC_motor *p_mL, DC_motor *p_mR, uint16_t hold_ms, uint8_t right)
{
    const unsigned char turn_power = right ? TURN_POWER_RIGHT : TURN_POWER_LEFT;
    p_mL->direction = right ? 1 : 0;
    p_mR->direction = right ? 0 : 1;
    /* ramp up */
    for (unsigned char i = 0u; i <= turn_power; i += TURN_RAMP_STEP) {
        p_mL->power = i;
        p_mR->power = i;
        setMotorPWM(p_mL);
        setMotorPWM(p_mR);
        __delay_ms(5);
    }
    /* ensure motors reach the exact target power even if not divisible by step */
    p_mL->power = turn_power;
    p_mR->power = turn_power;
    setMotorPWM(p_mL);
    setMotorPWM(p_mR);
    /* Hold at given power for one test turn (target: 180 degrees). */
    delay_ms_var(hold_ms);
    /* ramp down (safe against unsigned underflow for any power/step combination) */
    for (unsigned char i = turn_power; i >= TURN_RAMP_STEP; i -= TURN_RAMP_STEP) {
        p_mL->power = i;
        p_mR->power = i;
        setMotorPWM(p_mL);
        setMotorPWM(p_mR);
        __delay_ms(5);
    }
    p_mL->power = 0u;
    p_mR->power = 0u;
    setMotorPWM(p_mL);
    setMotorPWM(p_mR);
    __delay_ms(100);
}

static void reverse_test(DC_motor *p_mL, DC_motor *p_mR, uint16_t hold_ms)
{
    p_mL->direction = 0;
    p_mR->direction = 0;
    for (unsigned char i = 0u; i <= FWD_POWER; i += TURN_RAMP_STEP) {
        p_mL->power = i;
        p_mR->power = i;
        setMotorPWM(p_mL);
        setMotorPWM(p_mR);
        __delay_ms(10);
    }
    delay_ms_var(hold_ms);
    stop(p_mL, p_mR);
}

static void calib_fwd(CalibData_t *p_data, DC_motor *p_mL, DC_motor *p_mR)
{
    p_data->one_square_ms = FWD_DEFAULT_MS;
    uart_send_string("P1:FWD +/-=adjust t=test s=save\r\n");

    for (;;) {
        print_prompt("FWD:", p_data->one_square_ms);
        char c = uart_read_char();
        uart_send_char(c);
        uart_send_string("\r\n");

        switch (c) {
            case '+':
                p_data->one_square_ms += FWD_STEP_MS;
                break;
            case '-':
                if (p_data->one_square_ms > FWD_MIN_MS)
                    p_data->one_square_ms -= FWD_STEP_MS;
                break;
            case 't':
                uart_send_string("FWD...\r\n");
                fullSpeedAhead(p_mL, p_mR);
                delay_ms_var(p_data->one_square_ms);
                stop(p_mL, p_mR);
                uart_send_string("Wait 5s...\r\n");
                delay_ms_var(5000);
                uart_send_string("REV...\r\n");
                reverse_test(p_mL, p_mR, p_data->one_square_ms);
                uart_send_string("Done\r\n");
                break;
            case 's':
                ee_write(CALIB_ADDR_MAGIC, CALIB_MAGIC);
                ee_write16(CALIB_ADDR_FWD_MS, p_data->one_square_ms);
                uart_send_string("FWD saved\r\n");
                return;
            default:
                break;
        }
    }
}

/* Phase 2: calibrate a full 180-degree turn time (T_180). */
static void calib_turn_180(CalibData_t *p_data, DC_motor *p_mL, DC_motor *p_mR)
{
    p_data->arc_duration_ms = ARC_DEFAULT_MS;
    uart_send_string("P2:TURN 180 +/-=adjust t=test s=save\r\n");
    flash_led(3, 100, 100);

    for (;;) {
        print_prompt("TURN_180:", p_data->arc_duration_ms);
        char c = uart_read_char();
        uart_send_char(c);
        uart_send_string("\r\n");

        switch (c) {
            case '+':
                p_data->arc_duration_ms += ARC_STEP_MS;
                break;
            case '-':
                if (p_data->arc_duration_ms > ARC_MIN_MS)
                    p_data->arc_duration_ms -= ARC_STEP_MS;
                break;
            case 't':
                uart_send_string("RIGHT 180 TEST...\r\n");
                turn_test(p_mL, p_mR, p_data->arc_duration_ms, 1);
                uart_send_string("Wait 5s...\r\n");
                delay_ms_var(5000);
                uart_send_string("LEFT 180 TEST...\r\n");
                turn_test(p_mL, p_mR, p_data->arc_duration_ms, 0);
                uart_send_string("Done\r\n");
                break;
            case 's':
                /* Save calibrated T_180 into arc_duration_ms location. */
                ee_write16(CALIB_ADDR_ARC_MS, p_data->arc_duration_ms);
                uart_send_string("TURN_180 saved\r\n");
                return;
            default:
                break;
        }
    }
}

void calib_run(CalibData_t *p_data, DC_motor *p_mL, DC_motor *p_mR)
{
    flash_led(5, 200, 200);
    calib_fwd(p_data, p_mL, p_mR);
    calib_turn_180(p_data, p_mL, p_mR);
    uart_send_string("Calibration (180-based) complete\r\n");
}

void main(void)
{
    uart_init();
    color_led_init();
    initDCmotorsPWM(99);

    DC_motor motorL, motorR;
    motorL.power = 0; motorL.direction = 1; motorL.brakemode = 1;
    motorL.PWMperiod = 99;
    motorL.posDutyHighByte = (unsigned char *)(&CCPR1H);
    motorL.negDutyHighByte = (unsigned char *)(&CCPR2H);

    motorR.power = 0; motorR.direction = 1; motorR.brakemode = 1;
    motorR.PWMperiod = 99;
    motorR.posDutyHighByte = (unsigned char *)(&CCPR3H);
    motorR.negDutyHighByte = (unsigned char *)(&CCPR4H);

    /* Invalidate previous magic so FWD phase writes fresh values. */
    ee_write(CALIB_ADDR_MAGIC, 0xFF);

    CalibData_t calib;
    uart_send_string("Motor calibration (180-based)\r\n");
    calib_run(&calib, &motorL, &motorR);

    uart_send_string("Done. Values saved to EEPROM.\r\n");
    for (;;);
}

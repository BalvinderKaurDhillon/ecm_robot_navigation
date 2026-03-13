/*
 * File:   test_drive_detect.c
 * Description: Integration test for driving and card detection. The buggy
 *              drives forward until the colour sensor interrupt fires,
 *              then reads the colour and executes the matching motor action.
 *              This tests the interrupt-based detection during actual motion.
 * Input: Colour sensor interrupt on INT0; I2C colour data.
 * Output: Motor actions; UART debug log of detected colours.
 * Assumptions: Calibration in EEPROM; colour interrupt armed before driving.
 */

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

#define _XTAL_FREQ 64000000

void main(void)
{
    /* --- init all peripherals --- */
    uart_init();
    color_click_init();
    color_load_calibration();
    color_led_init();
    color_led_on();
    initDCmotorsPWM(99);

    /* --- motor structs - pins from partner's tested motor code --- */
    DC_motor motorL, motorR;

    motorL.power              = 0;
    motorL.direction          = 1;
    motorL.brakemode          = 1;
    motorL.PWMperiod          = 99;
    motorL.posDutyHighByte    = (unsigned char *)(&CCPR1H);
    motorL.negDutyHighByte    = (unsigned char *)(&CCPR2H);

    motorR.power              = 0;
    motorR.direction          = 1;
    motorR.brakemode          = 1;
    motorR.PWMperiod          = 99;
    motorR.posDutyHighByte    = (unsigned char *)(&CCPR3H);
    motorR.negDutyHighByte    = (unsigned char *)(&CCPR4H);

    /* --- calibration: must be pre-loaded; run calibration.c standalone first --- */
    CalibData_t calib;
    if (!calib_load(&calib)) {
        uart_send_string("ERR: No calib. Run calibration first.\r\n");
        for (;;);
    }
    dc_motor_set_turn_ms(calib.arc_duration_ms / 4u);

    /* --- sample ambient baseline, then arm interrupt --- */
    __delay_ms(200);
    uint16_t ambient = color_sample_ambient(8u);
    color_int_init(ambient);

    /* --- 2 second delay to position buggy --- */
    __delay_ms(2000);
    uart_send_string("Driving...\r\n");

    /* --- drive forward --- */
    motorL.power = FWD_POWER;
    motorR.power = FWD_POWER + FWD_RIGHT_BIAS;
    setMotorPWM(&motorL);
    setMotorPWM(&motorR);

    /* --- wait for interrupt --- */
    while (!color_int_triggered()) {}

    /* --- card detected - stop --- */
    stop(&motorL, &motorR);
    color_int_clear();
    uart_send_string("STOPPED\r\n");

    /* --- settle before reading --- */
    __delay_ms(200);

    /* --- identify colour --- */
    Colour_t result = read_colour_with_retry();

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
        case COLOUR_UNKNOWN:    uart_send_string("UNKNOWN");    break;
        default:                uart_send_string("???");        break;
    }
    uart_send_string("\r\n");

    uart_send_string("Reset to run again.\r\n");
    for (;;) {}
}

/*
 * test_compound_turns.c
 * Tests compound turn maneuvers (8x45, 90, 135, 180 degrees) and verifies
 * that opposite turns cancel and return to the original heading. Includes
 * a full card sequence simulation (R90 L90 180 R135 L135). Requires calibration.
 */
#pragma config FEXTOSC = HS
#pragma config RSTOSC = EXTOSC_4PLL
#pragma config WDTE = OFF
#pragma config PPS1WAY = OFF

#include <xc.h>
#include <stdint.h>
#include "dc_motor.h"
#include "uart.h"
#include "eeprom.h"
#include "calibration/calibration.h"

#define _XTAL_FREQ 64000000

static void motor_init(DC_motor *mL, DC_motor *mR)
{
    mL->power           = 0;
    mL->direction       = 1;
    mL->brakemode       = 1;
    mL->PWMperiod       = 99;
    mL->posDutyHighByte = (unsigned char *)(&CCPR1H);
    mL->negDutyHighByte = (unsigned char *)(&CCPR2H);

    mR->power           = 0;
    mR->direction       = 1;
    mR->brakemode       = 1;
    mR->PWMperiod       = 99;
    mR->posDutyHighByte = (unsigned char *)(&CCPR3H);
    mR->negDutyHighByte = (unsigned char *)(&CCPR4H);
}

void main(void)
{
    uart_init();
    initDCmotorsPWM(99);

    DC_motor motorL, motorR;
    motor_init(&motorL, &motorR);

    CalibData_t calib;
    if (!calib_load(&calib)) {
        uart_send_string("ERR: No calib. Run calibration first.\r\n");
        for (;;);
    }
    /* Interpret arc_duration_ms as T_180 and derive 45-degree slice. */
    uint16_t turn180_ms = calib.arc_duration_ms;
    uint16_t turn45_ms  = (uint16_t)(turn180_ms / 4u);
    dc_motor_set_turn_ms(turn45_ms);

    uart_send_string("Motor calib (compound turns). OneSquare=");
    uart_dec16(calib.one_square_ms);
    uart_send_string("ms, Turn180=");
    uart_dec16(turn180_ms);
    uart_send_string("ms, Turn45=");
    uart_dec16(turn45_ms);
    uart_send_string("ms\r\n");

    __delay_ms(2000);

    /* --- Test 1: 8 x 45� right --- */
    /* Must return to original heading 3/3 before proceeding */
    uart_send_string("T1: 8x45 right - check returns to start\r\n");
    for (uint8_t i = 0u; i < 8u; i++) {
        turnRight45(&motorL, &motorR);
    }
    uart_send_string("Done\r\n");
    __delay_ms(3000);

    /* --- Test 2: 8 x 45� left --- */
    uart_send_string("T2: 8x45 left - check returns to start\r\n");
    for (uint8_t i = 0u; i < 8u; i++) {
        turnLeft45(&motorL, &motorR);
    }
    uart_send_string("Done\r\n");
    __delay_ms(3000);

    /* --- Test 3: 90� right then left to cancel --- */
    uart_send_string("T3: 90R then 90L - check returns to start\r\n");
    turnRight90(&motorL, &motorR);
    __delay_ms(1000);
    turnLeft90(&motorL, &motorR);
    uart_send_string("Done\r\n");
    __delay_ms(3000);

    /* --- Test 4: 135� right then left to cancel --- */
    uart_send_string("T4: 135R then 135L - check returns to start\r\n");
    turnRight135(&motorL, &motorR);
    __delay_ms(1000);
    turnLeft135(&motorL, &motorR);
    uart_send_string("Done\r\n");
    __delay_ms(3000);

    /* --- Test 5: 180� right then again to return --- */
    uart_send_string("T5: 180 then 180 - check returns to start\r\n");
    turn180(&motorL, &motorR);
    __delay_ms(1000);
    turn180(&motorL, &motorR);
    uart_send_string("Done\r\n");
    __delay_ms(3000);

    /* --- Test 6: full card sequence simulation --- */
    /* Red=R90, Green=L90, Blue=180, Orange=R135, LightBlue=L135 */
    uart_send_string("T6: R90 L90 180 R135 L135 - check returns to start\r\n");
    turnRight90(&motorL, &motorR);
    __delay_ms(500);
    turnLeft90(&motorL, &motorR);
    __delay_ms(500);
    turn180(&motorL, &motorR);
    __delay_ms(500);
    turnRight135(&motorL, &motorR);
    __delay_ms(500);
    turnLeft135(&motorL, &motorR);
    uart_send_string("Done\r\n");

    uart_send_string("All tests complete.\r\n");
    for (;;) {}
}

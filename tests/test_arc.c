/*
 * test_arc.c
 * Tests reverse arc maneuvers and combined arc+turn sequences. Verifies that
 * the buggy clears a card when reversing (arc right/left) and performs the
 * full red (arc right + R90) and green (arc left + L90) card sequences.
 * Requires calibration; place buggy 3-4 cm from wall or card.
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

    uart_send_string("Motor calib (arc test). OneSquare=");
    uart_dec16(calib.one_square_ms);
    uart_send_string("ms, Turn180=");
    uart_dec16(turn180_ms);
    uart_send_string("ms, Turn45=");
    uart_dec16(turn45_ms);
    uart_send_string("ms\r\n");

    /* place buggy 3-4cm from a wall or card stand */
    __delay_ms(2000);

    /* --- Test 1: reverse arc right --- */
    /* watch that the front right corner clears the card */
    uart_send_string("T1: arc right - check front right clears card\r\n");
    reverseArcRight(&motorL, &motorR);
    uart_send_string("Done\r\n");
    __delay_ms(3000);

    /* --- Test 2: reverse arc left --- */
    /* reposition buggy 3-4cm from card first */
    uart_send_string("T2: arc left - check front left clears card\r\n");
    reverseArcLeft(&motorL, &motorR);
    uart_send_string("Done\r\n");
    __delay_ms(3000);

    /* --- Test 3: arc right then turn right 90 --- */
    /* full sequence for a red card */
    /* reposition buggy 3-4cm from card first */
    uart_send_string("T3: arc right + R90 - full red card sequence\r\n");
    reverseArcRight(&motorL, &motorR);
    turnRight90(&motorL, &motorR);
    uart_send_string("Done\r\n");
    __delay_ms(3000);

    /* --- Test 4: arc left then turn left 90 --- */
    /* full sequence for a green card */
    uart_send_string("T4: arc left + L90 - full green card sequence\r\n");
    reverseArcLeft(&motorL, &motorR);
    turnLeft90(&motorL, &motorR);
    uart_send_string("Done\r\n");

    uart_send_string("All arc tests complete.\r\n");
    for (;;) {}
}

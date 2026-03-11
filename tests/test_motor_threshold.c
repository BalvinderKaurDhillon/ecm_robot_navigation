/*
 * test_motor_threshold.c
 * Drive forward, stop via TCS3471 interrupt when C > threshold (card reflects light).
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
#include "calibration/calibration.h"

#define _XTAL_FREQ 64000000


void main(void)
{
    uart_init();
    color_click_init();
    color_led_init();
    color_led_on();
    initDCmotorsPWM(99);

    DC_motor motorL, motorR;

    motorL.power = 0;
    motorL.direction = 1;
    motorL.brakemode = 1;
    motorL.posDutyHighByte = (unsigned char *)(&CCPR1H);
    motorL.negDutyHighByte = (unsigned char *)(&CCPR2H);
    motorL.PWMperiod = 99;

    motorR.power = 0;
    motorR.direction = 1;
    motorR.brakemode = 1;
    motorR.posDutyHighByte = (unsigned char *)(&CCPR3H);
    motorR.negDutyHighByte = (unsigned char *)(&CCPR4H);
    motorR.PWMperiod = 99;

    __delay_ms(200);
    uint16_t ambient = color_sample_ambient(8u);
    color_int_init(ambient);

    __delay_ms(2000);

    motorL.power = FWD_POWER;
    motorR.power = FWD_POWER + FWD_RIGHT_BIAS;
    setMotorPWM(&motorL);
    setMotorPWM(&motorR);

    while (!color_int_triggered()) {
    }

    stop(&motorL, &motorR);
    color_int_clear();
    uart_send_string("STOPPED\r\n");

    for (;;) {
    }
}

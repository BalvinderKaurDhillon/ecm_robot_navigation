#pragma config FEXTOSC = HS
#pragma config RSTOSC = EXTOSC_4PLL
#pragma config WDTE = OFF
#pragma config PPS1WAY = OFF

#include <xc.h>
#include <stdint.h>
#include "color.h"
#include "color_led.h"
#include "dc_motor.h"
#include "uart.h"

#define _XTAL_FREQ 64000000
#define MOTOR_FWD_POWER 60u
#define BUF_SIZE 32

static char s_buf[BUF_SIZE];

static void uart_dec16(uint16_t v)
{
    char *p = s_buf;
    uint16_t div = 10000u;
    uint8_t started = 0;
    while (div > 0u) {
        uint8_t d = (uint8_t)(v / div);
        if (d != 0u || started || div == 1u) {
            *p++ = (char)('0' + d);
            started = 1;
        }
        v %= div;
        div /= 10u;
    }
    *p = '\0';
    uart_send_string(s_buf);
}

void main(void)
{
    /* --- init --- */
    uart_init();
    color_click_init();
    color_led_init();
    color_led_on();
    initDCmotorsPWM(99);

    /* --- motor structs --- */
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

    /* --- 2 second delay to place buggy --- */
    __delay_ms(2000);

    uart_send_string("Driving forward...\r\n");

    for (;;) {

        /* --- Phase 1: drive forward until C threshold --- */
        motorL.power = MOTOR_FWD_POWER;
        motorR.power = MOTOR_FWD_POWER;
        motorL.direction = 1;
        motorR.direction = 1;
        setMotorPWM(&motorL);
        setMotorPWM(&motorR);

        /* poll C channel until card detected */
        while (color_read_Clear() < CARD_DETECT_THRESHOLD) {
            /* keep driving */
        }

        /* --- stop --- */
        stop(&motorL, &motorR);
        uart_send_string("STOPPED - reading colour...\r\n");

        /* brief settle before reading */
        __delay_ms(200);

        /* --- Phase 2: read colour --- */
        Colour_t result = read_colour_with_retry();

        uart_send_string("Colour: ");
        switch(result) {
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

        /* --- wait for manual reset before next run --- */
        uart_send_string("Move buggy back to start, then reset.\r\n");
        for(;;) { /* halt until manual reset */ }
    }
}

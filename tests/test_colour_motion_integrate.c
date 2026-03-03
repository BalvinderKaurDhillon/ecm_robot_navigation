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

#define _XTAL_FREQ 64000000
#define MOTOR_FWD_POWER  80u
#define REVERSE_MS       800u   /* uncalibrated straight reverse for yellow/pink */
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

static void reverse_straight(DC_motor *mL, DC_motor *mR)
{
    mL->direction = 0;
    mR->direction = 0;
    mL->power = REVERSE_STRAIGHT_POWER;
    mR->power = REVERSE_STRAIGHT_POWER;
    setMotorPWM(mL);
    setMotorPWM(mR);
    __delay_ms(REVERSE_MS);
    mL->power = 0u;
    mR->power = 0u;
    setMotorPWM(mL);
    setMotorPWM(mR);
    __delay_ms(100);
}

static void execute_instruction(Colour_t colour, DC_motor *mL, DC_motor *mR)
{
    switch (colour) {
        case COLOUR_RED:
            uart_send_string("Action: arc right + turn R90\r\n");
            reverseArcRight(mL, mR);
            turnRight90(mL, mR);
            break;

        case COLOUR_GREEN:
            uart_send_string("Action: arc left + turn L90\r\n");
            reverseArcLeft(mL, mR);
            turnLeft90(mL, mR);
            break;

        case COLOUR_BLUE:
            uart_send_string("Action: arc right + turn 180\r\n");
            reverseArcRight(mL, mR);
            turn180(mL, mR);
            break;

        case COLOUR_YELLOW:
            uart_send_string("Action: reverse 1 square + turn R90\r\n");
            reverse_straight(mL, mR);
            turnRight90(mL, mR);
            break;

        case COLOUR_PINK:
            uart_send_string("Action: reverse 1 square + turn L90\r\n");
            reverse_straight(mL, mR);
            turnLeft90(mL, mR);
            break;

        case COLOUR_ORANGE:
            uart_send_string("Action: arc right + turn R135\r\n");
            reverseArcRight(mL, mR);
            turnRight135(mL, mR);
            break;

        case COLOUR_LIGHT_BLUE:
            uart_send_string("Action: arc left + turn L135\r\n");
            reverseArcLeft(mL, mR);
            turnLeft135(mL, mR);
            break;

        case COLOUR_WHITE:
            uart_send_string("Action: WHITE - finish line reached\r\n");
            break;

        case COLOUR_BLACK:
            uart_send_string("Action: BLACK - maze wall, no action\r\n");
            break;

        case COLOUR_UNKNOWN:
            uart_send_string("Action: UNKNOWN - no action\r\n");
            break;

        default:
            uart_send_string("Action: ??? - no action\r\n");
            break;
    }
}

void main(void)
{
    uart_init();
    color_click_init();
    color_led_init();
    color_led_on();
    initDCmotorsPWM(99);

    DC_motor motorL, motorR;
    motor_init(&motorL, &motorR);

    __delay_ms(200);
    uint16_t ambient = color_sample_ambient(8u);
    color_int_init(ambient);

    __delay_ms(2000);
    uart_send_string("Driving...\r\n");

    /* drive forward */
    motorL.power = MOTOR_FWD_POWER;
    motorR.power = MOTOR_FWD_POWER;
    motorL.direction = 1;
    motorR.direction = 1;
    setMotorPWM(&motorL);
    setMotorPWM(&motorR);

    /* wait for card */
    while (!color_int_triggered()) {}

    /* stop */
    stop(&motorL, &motorR);
    color_int_clear();
    uart_send_string("STOPPED\r\n");

    /* settle */
    __delay_ms(200);

    /* read colour and print raw values */
    RGBC_t reading = color_read_trimmed();
    Colour_t result = identify_colour(&reading);

    uart_send_string("R:");
    uart_dec16(reading.r);
    uart_send_string(" G:");
    uart_dec16(reading.g);
    uart_send_string(" B:");
    uart_dec16(reading.b);
    uart_send_string(" C:");
    uart_dec16(reading.c);
    uart_send_string("\r\n");

    /* print colour */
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

    /* execute instruction */
    execute_instruction(result, &motorL, &motorR);
}

#include <xc.h>
#include <stdint.h>
#include "uart.h"

#define _XTAL_FREQ 64000000

/* EUSART4 @ 19200 bps: SPBRG = FOSC/(4*baud) - 1 = 832 */
#define UART_SPBRG_VAL  (uint16_t)((_XTAL_FREQ / (4u * UART_BAUD)) - 1u)

void uart_init(void)
{
    /* PPS unlock: disable GIE during config */
    uint8_t gie_save = INTCONbits.GIE;
    INTCONbits.GIE = 0;
    PPSLOCK = 0x55;
    PPSLOCK = 0xAA;
    PPSLOCKbits.PPSLOCKED = 0;

    RC0PPS = 0x12;   /* EUSART4 TX output -> RC0 */
    RX4PPS = 0x11;   /* RC1 -> EUSART4 RX input */

    PPSLOCK = 0x55;
    PPSLOCK = 0xAA;
    PPSLOCKbits.PPSLOCKED = 1;
    INTCONbits.GIE = gie_save;

    TRISCbits.TRISC0 = 0;  /* TX output */
    TRISCbits.TRISC1 = 1;  /* RX input */

    SP4BRGL = (uint8_t)(UART_SPBRG_VAL & 0xFFu);
    SP4BRGH = (uint8_t)(UART_SPBRG_VAL >> 8);

    RC4STAbits.SPEN = 1;
    TX4STAbits.TXEN = 1;
    RC4STAbits.CREN = 1;
    BAUD4CONbits.BRG16 = 1;
    TX4STAbits.BRGH = 1;
}

void putch(char c)
{
    while (!TX4STAbits.TRMT)
        ;
    TX4REG = (uint8_t)c;
}

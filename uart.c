/* -----
File name:   uart.c
Description: Implements EUSART4 serial communication for debug output and
             interactive calibration. TX is mapped to RC0, RX to RC1 using
             PPS. The baud rate is 19200 bps using the 16-bit BRG in
             high-speed mode (BRGH=1, BRG16=1).
Inputs:      Characters and strings to transmit
Outputs:     Characters received from the serial terminal
Assumptions: CPU at 64 MHz. The XC8 compiler's putch() hook is used so that
             printf() works automatically if needed. Receive overrun is handled
             by toggling CREN.
-----*/

#include <xc.h>
#include <stdint.h>
#include "uart.h"

#define _XTAL_FREQ 64000000

// SPBRG value: FOSC / (4 * baud) - 1 = 64000000 / (4 * 19200) - 1 = 832
#define UART_SPBRG_VAL  (uint16_t)((_XTAL_FREQ / (4UL * UART_BAUD)) - 1UL)

// Set up EUSART4, map TX/RX pins via PPS, configure baud rate, and enable the peripheral
void uart_init(void)
{
    // Unlock PPS to remap EUSART4 TX/RX to RC0/RC1
    uint8_t gie_save = INTCONbits.GIE;
    INTCONbits.GIE = 0;      // Disable interrupts during PPS unlock sequence
    PPSLOCK = 0x55;
    PPSLOCK = 0xAA;
    PPSLOCKbits.PPSLOCKED = 0;
    RC0PPS = 0x12;   // EUSART4 TX output -> RC0
    RX4PPS = 0x11;   // RC1 -> EUSART4 RX input
    PPSLOCK = 0x55;
    PPSLOCK = 0xAA;
    PPSLOCKbits.PPSLOCKED = 1;
    INTCONbits.GIE = gie_save;

    TRISCbits.TRISC0 = 0;  // RC0 as output (TX)
    TRISCbits.TRISC1 = 1;  // RC1 as input  (RX)
    
    // Configure baud rate: 16-bit BRG, high-speed mode gives finer resolution
    BAUD4CONbits.BRG16 = 1;                              // Use 16-bit baud rate generator
    TX4STAbits.BRGH    = 1;                              // High-speed baud rate mode
    SP4BRGL = (uint8_t)(UART_SPBRG_VAL & 0xFFu);        // Low byte of divisor
    SP4BRGH = (uint8_t)(UART_SPBRG_VAL >> 8);           // High byte of divisor
    
    RC4STAbits.SPEN = 1;   // Enable serial port (drives RC0/RC1)
    TX4STAbits.TXEN = 1;   // Enable transmitter
    RC4STAbits.CREN = 1;   // Enable continuous receive
}

// Send a single character over UART
void uart_send_char(char c) 
{
    while (!PIR4bits.TX4IF)
        ;
    TX4REG = (uint8_t)c;
}

// Send a string by transmitting each character in sequence
void uart_send_string(char *string) 
{
    while(*string != '\0') {
        uart_send_char(*string++);
    }
}

// putch() is called by the XC8 printf() library to output a character
void putch(char c)
{
    while (!TX4STAbits.TRMT)  // Wait until the transmit shift register is completely empty
        ;
    TX4REG = (uint8_t)c;
}

// Block until one byte is received on RX
// An overrun (OERR) occurs when the receive FIFO fills up, it is cleared by toggling CREN
char uart_read_char(void)
{
    for (;;) {
        if (RC4STAbits.OERR) {
            RC4STAbits.CREN = 0;  // Clear the overrun by disabling the receiver
            RC4STAbits.CREN = 1;  // Re-enable receiver
        }
        if (PIR4bits.RC4IF) {    // RC4IF is set when at least one byte is in the receive FIFO
            return (char)RC4REG; // Reading RC4REG clears the interrupt flag
        }
    }
}

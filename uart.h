/* -----
File name:   uart.h
Description: Functions for the EUSART4 serial debug interface. Declares
             initialization, character/string transmit, and blocking receive
             functions used throughout the project for diagnostic output and
             calibration interaction.
Inputs:      N/A (header only)
Outputs:     N/A (header only)
Assumptions: PIC18 running at 64 MHz. TX is mapped to RC0, RX to RC1.
             Baud rate is 19200 bps using 16-bit BRG in high-speed mode.
-----*/

#ifndef _UART_H
#define _UART_H

#include <xc.h>

#define UART_BAUD  19200u  // Serial baud rate used by all UART communication

// Configure EUSART4 pins via PPS, set baud rate registers, and enable TX/RX
void uart_init(void);

// Redirect for the XC8 printf library – writes one character and waits for the shift register to empty
void putch(char c);

// Send a single character; blocks until the TX hardware buffer is free
void uart_send_char(char c);

// Send a null-terminated string one character at a time
void uart_send_string(char *string);

// Block until one byte arrives on RX; recovers automatically from overrun errors (OERR)
char uart_read_char(void);

#endif

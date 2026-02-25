#ifndef _UART_H
#define _UART_H

#include <xc.h>

#define UART_BAUD  19200u

void uart_init(void);
void putch(char c);

void uart_send_char(char c);
void uart_send_string(char *string);

/** Block until one byte is received; returns it. Recovers from OERR by clearing CREN. */
char uart_read_char(void);

#endif
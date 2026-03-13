/*
 * test_i2c.c
 * I2C diagnostic loop for the TCS3471 color sensor. Tests address ACK,
 * bus collision flag (BCL2IF), device ID read, and clear-channel value.
 * Prints results over UART every 2 seconds.
 */
#include <xc.h>
#include <stdint.h>
#include "i2c.h"
#include "color.h"
#include "uart.h"

#pragma config FEXTOSC = HS
#pragma config RSTOSC = EXTOSC_4PLL
#pragma config WDTE = OFF
#pragma config PPS1WAY = OFF

#define _XTAL_FREQ 64000000

#define TCS3471_ADDR_WR  0x52
#define TCS3471_ADDR_RD  0x53
#define TCS3471_ID_REG   0x12

static void uart_hex8(uint8_t v)
{
    static const char hex[] = "0123456789ABCDEF";
    uart_send_char('0');
    uart_send_char('x');
    uart_send_char(hex[(v >> 4) & 0x0Fu]);
    uart_send_char(hex[v & 0x0Fu]);
}

static void uart_dec16(uint16_t v)
{
    char buf[6];
    uint8_t n = 0;
    uint16_t div = 10000u;
    uint8_t started = 0;
    while (div > 0u) {
        uint8_t d = (uint8_t)(v / div);
        if (d != 0u || started || div == 1u) {
            buf[n++] = (char)('0' + d);
            started = 1;
        }
        v %= div;
        div /= 10u;
    }
    buf[n] = '\0';
    uart_send_string(buf);
}

void main(void)
{
    uart_init();
    I2C_2_Master_Init();

    for (;;) {
        uint8_t ack_stat;
        uint8_t dev_id = 0xFFu;
        uint16_t clr_val = 0u;

        uart_send_string("--- I2C DIAG ---\r\n");

        /* Test A: Address ACK */
        I2C_2_Master_Start();
        I2C_2_Master_Write(TCS3471_ADDR_WR);
        I2C_2_Master_Idle();
        ack_stat = SSP2CON2bits.ACKSTAT;
        I2C_2_Master_Stop();

        uart_send_string("ADDR ACK: ");
        uart_send_string(ack_stat == 0u ? "OK\r\n" : "NACK\r\n");

        /* Test B: Bus collision */
        uart_send_string("BCL2IF:   ");
        uart_dec16(PIR3bits.BCL2IF ? 1u : 0u);
        uart_send_string("\r\n");

        /* Test C: Device ID read */
        I2C_2_Master_Start();
        I2C_2_Master_Write(TCS3471_ADDR_WR);
        I2C_2_Master_Write(0x80u | TCS3471_ID_REG);
        I2C_2_Master_RepStart();
        I2C_2_Master_Write(TCS3471_ADDR_RD);
        dev_id = I2C_2_Master_Read(0);
        I2C_2_Master_Stop();

        uart_send_string("DEV ID:   ");
        uart_hex8(dev_id);
        uart_send_string("\r\n");

        /* Test D: Clear channel read (only if ID looks valid) */
        if (dev_id == 0x14u || dev_id == 0x1Du) {
            color_click_init();
            clr_val = color_read_Clear();
            uart_send_string("CLR VAL:  ");
            uart_dec16(clr_val);
            uart_send_string("\r\n");
        } else {
            uart_send_string("CLR VAL:  SKIP (ID fail)\r\n");
        }

        uart_send_string("\r\n");
        __delay_ms(2000);
    }
}

/* -----
File name:   i2c.h
Description: Functions for the I2C master driver using MSSP2 on PIC18.
             Declares all bus-control primitives (start, stop, read, write)
             and defines the crystal and I2C clock frequencies used to
             calculate the baud-rate divisor.
Inputs:      N/A (header only)
Outputs:     N/A (header only)
Assumptions: PIC18 running at 64 MHz (EXTOSC with 4x PLL). I2C operates in
             standard mode at 100 kHz. Pins RD5 (SDA) and RD6 (SCL) are used.
-----*/

#ifndef _i2c_H
#define _i2c_H

#include <xc.h>

#define _XTAL_FREQ 64000000  // CPU clock frequency in Hz (64 MHz with PLL)
#define _I2C_CLOCK 100000    // I2C bus clock frequency (100 kHz standard mode)

// Initialise MSSP2 as I2C master
void I2C_2_Master_Init(void);

// Block until the I2C bus is idle
void I2C_2_Master_Idle(void);

// Issue an I2C START condition on the bus
void I2C_2_Master_Start(void);

// Issue a REPEATED START condition
void I2C_2_Master_RepStart(void);

// Issue an I2C STOP condition
void I2C_2_Master_Stop(void);

// Transmit one byte on the I2C bus
void I2C_2_Master_Write(unsigned char data_byte);

// Receive one byte from the I2C bus; pass ack=1 to ACK, ack=0 to NACK
unsigned char I2C_2_Master_Read(unsigned char ack);

#endif

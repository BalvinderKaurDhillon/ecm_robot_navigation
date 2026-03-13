/* -----
File name:   i2c.c
Description: I2C master driver for MSSP2 on PIC18. Configures RD5 (SDA) and
             RD6 (SCL) as open-drain I2C pins through the Peripheral Pin Select
             (PPS) system and provides low-level bus-control functions used by
             higher-level peripheral drivers (e.g., color sensor).
Inputs:      Data bytes to transmit; ACK/NACK flag for reads
Outputs:     Received data bytes
Assumptions: CPU is running at 64 MHz (_XTAL_FREQ). The PPS registers are
             unlocked with the standard 0x55/0xAA sequence. No interrupt-driven
             I2C is used; all operations are polled.
-----*/

#include <xc.h>
#include <stdint.h>
#include "i2c.h"

// Configure MSSP2 as I2C master at 100 kHz using RD5 (SDA) and RD6 (SCL)
void I2C_2_Master_Init(void)
{
    // Set RD5 and RD6 as inputs initially
    TRISDbits.TRISD5 = 1;
    TRISDbits.TRISD6 = 1;
    ANSELDbits.ANSELD5 = 0;  // Disable analog on RD5
    ANSELDbits.ANSELD6 = 0;  // Disable analog on RD6
    
    ODCONDbits.ODCD5 = 1;    // Enable open-drain on SDA
    ODCONDbits.ODCD6 = 1;    // Enable open-drain on SCL

    // Unlock the PPS system to remap peripheral pins, then re-lock it
    uint8_t gie_save = INTCONbits.GIE; // Save interrupt state
    INTCONbits.GIE = 0;                // Disable interrupts during unlock sequence
    PPSLOCK = 0x55;                    // PPS unlock step 1
    PPSLOCK = 0xAA;                    // PPS unlock step 2
    PPSLOCKbits.PPSLOCKED = 0;         // PPS is now unlocked
    SSP2DATPPS = 0x1D;  // Route RD5 -> MSSP2 SDA input
    SSP2CLKPPS = 0x1E;  // Route RD6 -> MSSP2 SCL input
    RD5PPS     = 0x1C;  // Route MSSP2 SDA output -> RD5
    RD6PPS     = 0x1B;  // Route MSSP2 SCL output -> RD6
    PPSLOCK = 0x55;                    // Re-lock PPS step 1
    PPSLOCK = 0xAA;                    // Re-lock PPS step 2
    PPSLOCKbits.PPSLOCKED = 1;         // PPS is locked again
    INTCONbits.GIE = gie_save;         // Restore interrupt state

    SSP2CON1bits.SSPM = 0b1000;                           // I2C master mode
    SSP2ADD = (_XTAL_FREQ / (4u * _I2C_CLOCK)) - 1u;     // Set baud rate divisor for 100 kHz
    SSP2STATbits.SMP = 1;   // Disable slew-rate control
    SSP2CON1bits.SSPEN = 1; // Enable the MSSP2 peripheral
}

// Wait until the I2C bus is idle
void I2C_2_Master_Idle(void)
{
    while ((SSP2STAT & 0x04) || (SSP2CON2 & 0x1F));
}

// Send an I2C START condition
void I2C_2_Master_Start(void)
{
    I2C_2_Master_Idle();
    SSP2CON2bits.SEN = 1;  // Hardware generates start condition and clears SEN when done
}

// Send a REPEATED START condition
void I2C_2_Master_RepStart(void)
{
    I2C_2_Master_Idle();
    SSP2CON2bits.RSEN = 1;  // Hardware generates repeated start and clears RSEN when done
}

// Send an I2C STOP condition
void I2C_2_Master_Stop(void)
{
    I2C_2_Master_Idle();
    SSP2CON2bits.PEN = 1;  // Hardware generates stop condition and clears PEN when done
}

// Transmit one byte on the I2C bus
void I2C_2_Master_Write(unsigned char data_byte)
{
    I2C_2_Master_Idle();
    SSP2BUF = data_byte;  // Writing to SSP2BUF starts the transmission automatically
}

// Receive one byte from the I2C bus.
// Pass ack=1 to send ACK after the byte, ack=0 to send NACK
unsigned char I2C_2_Master_Read(unsigned char ack)
{
    unsigned char tmp;
    I2C_2_Master_Idle();
    SSP2CON1bits.SSPOV = 0;  // Clear any overflow flag
    SSP2CON2bits.RCEN  = 1;  // Enable receive mode
    I2C_2_Master_Idle();
    tmp = SSP2BUF;            // Read the received byte
    I2C_2_Master_Idle();
    SSP2CON2bits.ACKDT = !ack;  // ACKDT=0 means ACK, ACKDT=1 means NACK
    SSP2CON2bits.ACKEN = 1;     // Transmit the ACK/NACK bit
    I2C_2_Master_Idle();
    return tmp;
}

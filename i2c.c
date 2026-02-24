#include <xc.h>
#include <stdint.h>
#include "i2c.h"

void I2C_2_Master_Init(void)
{
    TRISDbits.TRISD5 = 1;
    TRISDbits.TRISD6 = 1;
    ANSELDbits.ANSELD5 = 0;
    ANSELDbits.ANSELD6 = 0;
    
    ODCONDbits.ODCD5 = 1;
    ODCONDbits.ODCD6 = 1;

    uint8_t gie_save = INTCONbits.GIE;
    INTCONbits.GIE = 0;
    PPSLOCK = 0x55;
    PPSLOCK = 0xAA;
    PPSLOCKbits.PPSLOCKED = 0;
    SSP2DATPPS = 0x1D;
    SSP2CLKPPS = 0x1E;
    RD5PPS = 0x1C;
    RD6PPS = 0x1B;
    PPSLOCK = 0x55;
    PPSLOCK = 0xAA;
    PPSLOCKbits.PPSLOCKED = 1;
    INTCONbits.GIE = gie_save;

    SSP2CON1bits.SSPM = 0b1000;
    SSP2ADD = (_XTAL_FREQ / (4u * _I2C_CLOCK)) - 1u;
    SSP2STATbits.SMP = 1;   /* Standard Speed 100 kHz: disable slew limit */
    SSP2CON1bits.SSPEN = 1;
}

void I2C_2_Master_Idle(void)
{
  while ((SSP2STAT & 0x04) || (SSP2CON2 & 0x1F)); // wait until bus is idle
}

void I2C_2_Master_Start(void)
{
  I2C_2_Master_Idle();    
  SSP2CON2bits.SEN = 1;             //Initiate start condition
}

void I2C_2_Master_RepStart(void)
{
  I2C_2_Master_Idle();
  SSP2CON2bits.RSEN = 1;           //Initiate repeated start condition
}

void I2C_2_Master_Stop()
{
  I2C_2_Master_Idle();
  SSP2CON2bits.PEN = 1;           //Initiate stop condition
}

void I2C_2_Master_Write(unsigned char data_byte)
{
  I2C_2_Master_Idle();
  SSP2BUF = data_byte;         //Write data to SSPBUF
}

unsigned char I2C_2_Master_Read(unsigned char ack)
{
  unsigned char tmp;
  I2C_2_Master_Idle();
  SSP2CON2bits.RCEN = 1;        // put the module into receive mode
  I2C_2_Master_Idle();
  tmp = SSP2BUF;                //Read data from SS2PBUF
  I2C_2_Master_Idle();
  SSP2CON2bits.ACKDT = !ack;     // 0 turns on acknowledge data bit
  SSP2CON2bits.ACKEN = 1;        //start acknowledge sequence
  return tmp;
}

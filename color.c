#include <xc.h>
#include <stdint.h>
#include "color.h"
#include "i2c.h"

void color_click_init(void)
{   
    //setup colour sensor via i2c interface
    I2C_2_Master_Init();      //Initialise i2c Master

     //set device PON
	 color_writetoaddr(0x00, 0x01);
    __delay_ms(3); //need to wait 3ms for everthing to start up

    //turn on device ADC
	color_writetoaddr(0x00, 0x03);

    //set integration time
	color_writetoaddr(0x01, 0xD5);
}

void color_writetoaddr(char address, char value){
    I2C_2_Master_Start();         //Start condition
    I2C_2_Master_Write(0x52 | 0x00);     //7 bit device address + Write mode
    I2C_2_Master_Write(0x80 | address);    //command + register address
    I2C_2_Master_Write(value);    
    I2C_2_Master_Stop();          //Stop condition
}

unsigned int color_read_Red(void)
{
	unsigned int tmp;
	I2C_2_Master_Start();         //Start condition
	I2C_2_Master_Write(0x52 | 0x00);     //7 bit address + Write mode
	I2C_2_Master_Write(0xA0 | 0x16);    //command (auto-increment protocol transaction) + start at RED low register
	I2C_2_Master_RepStart();			// start a repeated transmission
	I2C_2_Master_Write(0x52 | 0x01);     //7 bit address + Read (1) mode
	tmp=I2C_2_Master_Read(1);			//read the Red LSB
	tmp=tmp | (I2C_2_Master_Read(0)<<8); //read the Red MSB (don't acknowledge as this is the last read)
	I2C_2_Master_Stop();          //Stop condition
	return tmp;
}

uint16_t color_read_Clear(void)
{
	uint16_t tmp;
	I2C_2_Master_Start();
	I2C_2_Master_Write(0x52 | 0x00);
	I2C_2_Master_Write(0xA0 | 0x14);    /* auto-increment + CDATAL */
	I2C_2_Master_RepStart();
	I2C_2_Master_Write(0x52 | 0x01);
	tmp = I2C_2_Master_Read(1);         /* LSB */
	tmp |= (uint16_t)I2C_2_Master_Read(0) << 8;  /* MSB, no ack */
	I2C_2_Master_Stop();
	return tmp;
}

void color_interrupt_init(uint16_t threshold)
{
    color_writetoaddr(0x04, (uint8_t)(threshold & 0xFF));
    color_writetoaddr(0x05, (uint8_t)(threshold >> 8));
    
    color_writetoaddr(0x06, 0xFF);
    color_writetoaddr(0x07, 0xFF);
    
    color_writetoaddr(0x0C, 0x01);
    
    color_writetoaddr(0x00, 0x13);
}

void color_interrupt_clear(void)
{
    I2C_2_Master_Start();
    I2C_2_Master_Write(0x52 | 0x00);
    I2C_2_Master_Write(0xE6);
    I2C_2_Master_Stop();
}

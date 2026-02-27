#include <xc.h>
#include <stdint.h>
#include "color.h"
#include "i2c.h"

RGBC_t color_read_trimmed(void);
Colour_t identify_colour(RGBC_t *v);
Colour_t read_colour_with_retry(void);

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
    
    // gain x16
    color_writetoaddr(0x0F, 0x02);
}

void color_writetoaddr(char address, char value){
    I2C_2_Master_Start();         //Start condition
    I2C_2_Master_Write(0x52 | 0x00);     //7 bit device address + Write mode
    I2C_2_Master_Write(0x80 | address);    //command + register address
    I2C_2_Master_Write(value);    
    I2C_2_Master_Stop();          //Stop condition
}

uint16_t color_read_Red(void)
{
	uint16_t tmp;
	I2C_2_Master_Start();         //Start condition
	I2C_2_Master_Write(0x52 | 0x00);     //7 bit address + Write mode
	I2C_2_Master_Write(0xA0 | 0x16);    //command (auto-increment protocol transaction) + start at RED low register
	I2C_2_Master_RepStart();			// start a repeated transmission
	I2C_2_Master_Write(0x52 | 0x01);     //7 bit address + Read (1) mode
	tmp=I2C_2_Master_Read(1);			//read the Red LSB
	tmp = tmp | ((uint16_t)I2C_2_Master_Read(0) << 8); //read the Red MSB (don't acknowledge as this is the last read)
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

uint16_t color_read_Green(void)
{
    uint16_t tmp;
    I2C_2_Master_Start();
    I2C_2_Master_Write(0x52 | 0x00);
    I2C_2_Master_Write(0xA0 | 0x18);    /* auto-increment + GDATAL */
    I2C_2_Master_RepStart();
    I2C_2_Master_Write(0x52 | 0x01);
    tmp = I2C_2_Master_Read(1);          /* LSB */
    tmp |= (uint16_t)I2C_2_Master_Read(0) << 8;  /* MSB, no ack */
    I2C_2_Master_Stop();
    return tmp;
}

uint16_t color_read_Blue(void)
{
    uint16_t tmp;
    I2C_2_Master_Start();
    I2C_2_Master_Write(0x52 | 0x00);
    I2C_2_Master_Write(0xA0 | 0x1A);    /* auto-increment + BDATAL */
    I2C_2_Master_RepStart();
    I2C_2_Master_Write(0x52 | 0x01);
    tmp = I2C_2_Master_Read(1);          /* LSB */
    tmp |= (uint16_t)I2C_2_Master_Read(0) << 8;  /* MSB, no ack */
    I2C_2_Master_Stop();
    return tmp;
}

Colour_t identify_colour(RGBC_t *v)
{
    uint16_t r_ratio;
    uint16_t g_ratio;
    uint16_t b_ratio;

    if (v->c == 0u) return COLOUR_UNKNOWN;

    r_ratio = (uint16_t)(((uint32_t)v->r * 1000u) / v->c);
    g_ratio = (uint16_t)(((uint32_t)v->g * 1000u) / v->c);
    b_ratio = (uint16_t)(((uint32_t)v->b * 1000u) / v->c);

    /* 1. White ? highest C */
    if (v->c > 32726u) {
        return COLOUR_WHITE;
    }

    /* 2. Black ? lowest C */
    if (v->c < 23398u) {
        return COLOUR_BLACK;
    }

    /* 3. High C group: Orange, Yellow, Pink, Light Blue */
    if (v->c > 26947u) {
        if (r_ratio > 512u) return COLOUR_ORANGE;
        if (r_ratio > 497u) return COLOUR_YELLOW;
        if (r_ratio > 480u) return COLOUR_PINK;
        return COLOUR_LIGHT_BLUE;
    }

    /* 4. Mid C group: Red, Green, Blue */
    if (r_ratio > 486u) return COLOUR_RED;
    if (b_ratio > 228u) return COLOUR_BLUE;
    return COLOUR_GREEN;
}

RGBC_t color_read_trimmed(void)
{
    RGBC_t samples[7];
    RGBC_t result;
    uint8_t i;
    uint8_t high_idx = 0u;
    uint8_t low_idx  = 0u;
    uint32_t sumR = 0u;
    uint32_t sumG = 0u;
    uint32_t sumB = 0u;
    uint32_t sumC = 0u;
    uint8_t count = 0u;

    /* collect 7 samples */
    for (i = 0u; i < 7u; i++) {
        samples[i].r = color_read_Red();
        samples[i].g = color_read_Green();
        samples[i].b = color_read_Blue();
        samples[i].c = color_read_Clear();
        __delay_ms(50);
    }

    /* find highest and lowest C index */
    for (i = 1u; i < 7u; i++) {
        if (samples[i].c > samples[high_idx].c) high_idx = i;
        if (samples[i].c < samples[low_idx].c)  low_idx  = i;
    }

    /* guard: all samples identical ? average all 7 */
    if (high_idx == low_idx) {
        for (i = 0u; i < 7u; i++) {
            sumR += samples[i].r;
            sumG += samples[i].g;
            sumB += samples[i].b;
            sumC += samples[i].c;
        }
        result.r = (uint16_t)(sumR / 7u);
        result.g = (uint16_t)(sumG / 7u);
        result.b = (uint16_t)(sumB / 7u);
        result.c = (uint16_t)(sumC / 7u);
        return result;
    }

    /* average remaining 5 */
    for (i = 0u; i < 7u; i++) {
        if (i == high_idx || i == low_idx) continue;
        sumR += samples[i].r;
        sumG += samples[i].g;
        sumB += samples[i].b;
        sumC += samples[i].c;
        count++;
    }

    result.r = (uint16_t)(sumR / count);
    result.g = (uint16_t)(sumG / count);
    result.b = (uint16_t)(sumB / count);
    result.c = (uint16_t)(sumC / count);

    return result;
}


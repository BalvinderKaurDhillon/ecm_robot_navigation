/*
 * File:   color.h
 * Description: Header for the TCS34725 colour sensor driver. Defines the
 *              RGBC data struct, the Colour_t enum for all nine card colours,
 *              and function prototypes for sensor init, reading, and matching.
 * Input: I2C reads from the TCS34725 sensor.
 * Output: Identified colour as a Colour_t enum value.
 * Assumptions: I2C bus is initialised. Calibration profiles are stored in
 *              EEPROM before calling identification functions.
 */

#ifndef _color_H
#define _color_H

#include <xc.h>
#include <stdint.h>

#define _XTAL_FREQ 64000000


typedef struct {
    uint16_t r;
    uint16_t g;
    uint16_t b;
    uint16_t c;
} RGBC_t;

typedef enum {
    COLOUR_RED        = 0,
    COLOUR_GREEN      = 1,
    COLOUR_BLUE       = 2,
    COLOUR_YELLOW     = 3,
    COLOUR_PINK       = 4,
    COLOUR_ORANGE     = 5,
    COLOUR_LIGHT_BLUE = 6,
    COLOUR_WHITE      = 7,
    COLOUR_BLACK      = 8,
    COLOUR_UNKNOWN    = 9
} Colour_t;

void color_click_init(void);
void color_load_calibration(void);
void color_writetoaddr(char address, char value);

uint16_t color_read_Red(void);
uint16_t color_read_Green(void);
uint16_t color_read_Blue(void);
uint16_t color_read_Clear(void);
void color_read_RGBC(RGBC_t *p_out);

uint16_t color_sample_ambient(uint8_t n_samples);
Colour_t read_colour_with_retry(void);

void color_interrupt_init(uint16_t threshold);
void color_interrupt_clear(void);


#endif

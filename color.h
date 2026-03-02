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

RGBC_t color_read_trimmed(void);
Colour_t identify_colour(RGBC_t *v);
Colour_t read_colour_with_retry(void);

void color_interrupt_init(uint16_t threshold);
void color_interrupt_clear(void);


#endif

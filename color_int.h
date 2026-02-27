#ifndef _COLOR_INT_H
#define _COLOR_INT_H

#include <stdint.h>

void color_int_init(uint16_t threshold);
uint8_t color_int_triggered(void);
void color_int_clear(void);

#endif

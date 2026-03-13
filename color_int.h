/*
 * File:   color_int.h
 * Description: Header for the colour sensor interrupt module. Provides
 *              functions to arm, check, and clear a card-detection interrupt
 *              based on the Clear-channel threshold of the TCS34725 sensor.
 * Input: Ambient light level used to calculate the detection threshold.
 * Output: A flag indicating whether a colour card has been detected.
 * Assumptions: color.c and the I2C bus are initialised before use.
 */

#ifndef _COLOR_INT_H
#define _COLOR_INT_H

#include <stdint.h>

void color_int_init(uint16_t ambient);
uint8_t color_int_triggered(void);
void color_int_clear(void);

#endif

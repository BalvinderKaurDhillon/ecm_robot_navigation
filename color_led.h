/*
 * File:   color_led.h
 * Description: Header for the RGB illumination LED driver used with the
 *              colour sensor. Allows turning individual R, G, B LEDs on
 *              or off for sequential colour measurement.
 * Input: None (GPIO control only).
 * Output: Drives three digital output pins for R, G, B LEDs.
 * Assumptions: Pins are directly connected to the LEDs on the colour click.
 */

#ifndef _COLOR_LED_H
#define _COLOR_LED_H

#include <xc.h>

void color_led_init(void);
void color_led_on(void);
void color_led_off(void);
void color_led_red_only(void);
void color_led_green_only(void);
void color_led_blue_only(void);

#endif

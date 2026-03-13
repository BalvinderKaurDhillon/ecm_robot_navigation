/*
 * File:   color_int.c
 * Description: Implements card detection using the TCS34725 interrupt output.
 *              Sets a Clear-channel threshold above ambient so that when a
 *              colour card reflects enough light, INT0 fires and sets a flag.
 * Input: Ambient Clear-channel reading to compute the threshold.
 * Output: Sets a volatile flag when a card is detected.
 * Assumptions: The colour sensor and I2C are already initialised.
 *              Only one ISR source (INT0) is used in the project.
 */

#include <xc.h>
#include "color_int.h"
#include "color.h"

/* Fraction above ambient that triggers detection: ambient + (ambient >> DETECT_SHIFT).
 * DETECT_SHIFT=1 means +50%. Decrease for more sensitivity, increase to crash harder. */
#define DETECT_SHIFT 2u

static volatile uint8_t s_card_detected = 0;

/* Configure INT0 on RB0 to trigger when Clear channel exceeds ambient + 25%. */
void color_int_init(uint16_t ambient)
{
    uint16_t threshold = ambient + (ambient >> DETECT_SHIFT);

    TRISBbits.TRISB0 = 1;
    ANSELBbits.ANSELB0 = 0;
    INTCONbits.INT0EDG = 0;

    color_interrupt_init(threshold);
    color_interrupt_clear();

    PIR0bits.INT0IF = 0;
    PIE0bits.INT0IE = 1;
    INTCONbits.PEIE = 1;
    INTCONbits.GIE = 1;
}

/* Returns 1 if the ISR has fired (card detected), 0 otherwise. */
uint8_t color_int_triggered(void)
{
    return s_card_detected;
}

/* Reset the detection flag and clear the sensor and PIC interrupt. */
void color_int_clear(void)
{
    s_card_detected = 0;
    color_interrupt_clear();
    PIR0bits.INT0IF = 0;
}

/* High-priority ISR: clears the flag and records that a card was seen. */
void __interrupt() INT0_ISR(void)
{
    PIR0bits.INT0IF = 0;
    s_card_detected = 1;
}

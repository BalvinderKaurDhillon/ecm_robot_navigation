#include <xc.h>
#include "color_int.h"
#include "color.h"

/* Fraction above ambient that triggers detection: ambient + (ambient >> DETECT_SHIFT).
 * DETECT_SHIFT=1 means +50%. Decrease for more sensitivity, increase to crash harder. */
#define DETECT_SHIFT 1u

static volatile uint8_t s_card_detected = 0;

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

uint8_t color_int_triggered(void)
{
    return s_card_detected;
}

void color_int_clear(void)
{
    s_card_detected = 0;
    color_interrupt_clear();
    PIR0bits.INT0IF = 0;
}

void __interrupt() INT0_ISR(void)
{
    PIR0bits.INT0IF = 0;
    s_card_detected = 1;
}

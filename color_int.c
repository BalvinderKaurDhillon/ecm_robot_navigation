#include <xc.h>
#include "color_int.h"
#include "color.h"
#include "eeprom.h"

static volatile uint8_t s_card_detected = 0;

void color_int_init(void)
{
    uint16_t threshold = c_threshold_load();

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

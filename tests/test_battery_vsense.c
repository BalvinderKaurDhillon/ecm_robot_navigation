#pragma config FEXTOSC = HS
#pragma config RSTOSC = EXTOSC_4PLL
#pragma config WDTE   = OFF
#pragma config PPS1WAY = OFF

#include <xc.h>
#include <stdint.h>
#include "uart.h"
#include "color_led.h"

#define _XTAL_FREQ 64000000u
#define VSENSE_ADPCH      0x00u     /* ANA0 as default; change if BAT-VSENSE is elsewhere */

/* Divider: Vsense = Vbat * (Rbottom / (Rtop + Rbottom)).
 * README says Vsense = Vbat / 3 ⇒ Vbat = Vsense * 3.
 */
#define VSENSE_DIV_NUM    1u
#define VSENSE_DIV_DEN    3u

/* ADC and voltage constants */
#define VDD_MV            5000u     /* assume 5.0 V PIC supply; adjust if using 3.3 V */
#define ADC_MAX_COUNTS    1023u     /* 10-bit ADC */

/* Battery status thresholds for 1S Li-ion/LiPo (3.7 V nominal).
 * These are only used for the header print; main loop just reports voltage. */
#define BAT_OK_MV         4000u     /* >= 4.0 V: good */
#define BAT_LOW_MV        3700u     /* 3.7–4.0 V: low but usable */
#define BAT_CRIT_MV       3400u     /* < 3.4 V: critical */

/* ===== UART decimal helper ===== */

#define BUF_SIZE 16
static char s_buf[BUF_SIZE];

static void uart_dec16(uint16_t v)
{
    char *p = s_buf;
    uint16_t div = 10000u;
    uint8_t started = 0u;
    while (div > 0u) {
        uint8_t d = (uint8_t)(v / div);
        if (d != 0u || started || div == 1u) {
            *p++ = (char)('0' + d);
            started = 1u;
        }
        v %= div;
        div /= 10u;
    }
    *p = '\0';
    uart_send_string(s_buf);
}

/* Print v in millivolts as X.YY V */
static void uart_print_mV_as_V(uint16_t mV)
{
    uint16_t whole = mV / 1000u;
    uint16_t frac  = mV % 1000u;      /* 0–999 */
    uint16_t frac2 = (frac + 5u) / 10u; /* round to 2 decimals */

    uart_dec16(whole);
    uart_send_char('.');
    /* ensure exactly 2 digits */
    if (frac2 < 10u) {
        uart_send_char('0');
        uart_dec16(frac2);
    } else {
        uart_dec16(frac2);
    }
    uart_send_char('V');
}

/* ===== ADC: Vsense channel ===== */

static void vsense_adc_init(void)
{
    /* Configure the chosen analog pin as input + analog.
     * Default here is AN0/RA0; change if your BAT-VSENSE is on a different pin.
     */
    TRISAbits.TRISA0 = 1;
    ANSELAbits.ANSELA0 = 1;

    /* ADREF: Vref+ = Vdd, Vref- = Vss */
    ADREF = 0x00u;

    /* ADCLK: ADC clock divider.
     * With Fosc = 64 MHz, ADCLK=31 gives Fadc ≈ Fosc/(2*(ADCLK+1)) ≈ 1 MHz ⇒ TAD ≈ 1 µs.
     */
    ADCLK = 31u;

    /* Select channel: BAT-VSENSE analog channel number. */
    ADPCH = VSENSE_ADPCH;
    ADCON0 = 0x81u;   /* 1000 0001b */

    __delay_ms(2);
}

static uint16_t vsense_read_once(void)
{
    /* Make sure the correct channel is selected each time (defensive). */
    ADPCH = VSENSE_ADPCH;

    /* Start conversion */
    ADCON0bits.GO = 1;
    while (ADCON0bits.GO)
        ;

    /* Read 10-bit result */
    uint16_t res = ((uint16_t)ADRESH << 8) | (uint16_t)ADRESL;
    return res & ADC_MAX_COUNTS;
}

static uint16_t vsense_read_avg(uint8_t n)
{
    uint32_t sum = 0u;
    uint8_t i;
    if (n == 0u) n = 1u;
    for (i = 0u; i < n; i++) {
        sum += (uint32_t)vsense_read_once();
    }
    return (uint16_t)(sum / (uint32_t)n);
}

/* ===== Conversion ===== */

static uint16_t vsense_counts_to_vbat_mV(uint16_t counts)
{
    /* Vsense_mV = counts * VDD / ADC_MAX */
    uint32_t vsense_mV = ((uint32_t)counts * (uint32_t)VDD_MV) / (uint32_t)ADC_MAX_COUNTS;

    /* Vbat_mV = Vsense_mV * (DEN / NUM) = Vsense_mV * 3 for 1:3 divider. */
    uint32_t vbat_mV = (vsense_mV * (uint32_t)VSENSE_DIV_DEN) / (uint32_t)VSENSE_DIV_NUM;
    if (vbat_mV > 65535u) vbat_mV = 65535u;
    return (uint16_t)vbat_mV;
}

void main(void)
{
    uart_init();
    color_led_init();
    vsense_adc_init();

    uart_send_string("Battery Vsense monitor (1S cell)\r\n");
    uart_send_string("Assumptions: VDD=");
    uart_dec16(VDD_MV);
    uart_send_string("mV, divider=1/");
    uart_dec16(VSENSE_DIV_DEN);
    uart_send_string("\r\n");
    uart_send_string("Thresholds: OK>=");
    uart_dec16(BAT_OK_MV);
    uart_send_string("mV, LOW>=");
    uart_dec16(BAT_LOW_MV);
    uart_send_string("mV, CRIT<");
    uart_dec16(BAT_CRIT_MV);
    uart_send_string("mV\r\n\r\n");

    for (;;) {
        uint16_t counts  = vsense_read_avg(16u);
        uint16_t vbat_mV = vsense_counts_to_vbat_mV(counts);

        uart_send_string("VSENSE: ADC=");
        uart_dec16(counts);
        uart_send_string("  Vbat=");
        uart_print_mV_as_V(vbat_mV);
        uart_send_string("\r\n");

        __delay_ms(1000);
    }
}


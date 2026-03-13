/*
 * File:   color.c
 * Description: Driver for the TCS34725 colour sensor over I2C. Uses a
 *              sequential single-LED illumination method: shines R, G, B
 *              LEDs one at a time, reads the Clear channel under each, then
 *              normalises the three readings into a ratio-based profile.
 *              Identifies the colour card by finding the nearest calibrated
 *              profile using squared Euclidean distance.
 * Input: I2C data from the TCS34725 (Clear, Red, Green, Blue channels).
 * Output: A Colour_t enum value representing the identified colour.
 * Assumptions: I2C and the colour click are initialised before use.
 *              Calibration profiles have been stored in EEPROM.
 */

#include <xc.h>
#include <stdint.h>
#include "color.h"
#include "i2c.h"
#include "eeprom.h"
#include "calibration/calibration.h"
#include "color_led.h"


#define TCS_ADDR_WR       0x52u
#define TCS_ADDR_RD       0x53u
#define TCS_CMD_AUTOINC   0xA0u
#define TCS_CMD_BYTE      0x80u
#define TCS_REG_ENABLE    0x00u
#define TCS_REG_ATIME     0x01u
#define TCS_REG_AILTL     0x04u
#define TCS_REG_AILTH     0x05u
#define TCS_REG_AIHTL     0x06u
#define TCS_REG_AIHTH     0x07u
#define TCS_REG_PERS      0x0Cu
#define TCS_REG_CONTROL   0x0Fu
#define TCS_REG_STATUS    0x13u
#define TCS_REG_CDATAL    0x14u
#define TCS_REG_RDATAL    0x16u
#define TCS_REG_GDATAL    0x18u
#define TCS_REG_BDATAL    0x1Au
#define TCS_STATUS_AVALID 0x01u
#define TCS_CMD_CLR_INT   0xE6u

#define TCS_ATIME_103MS   0xD5u
#define TCS_AGAIN_16X     0x02u

static ColorProfile_t s_profiles[NUM_COLOR_PROFILES];
static uint8_t s_color_calib_valid = 0u;

static ColorProfile_t color_read_sequential(void);
static Colour_t identify_colour(const ColorProfile_t *p_v);
Colour_t read_colour_with_retry(void);

/* Load the 9 calibrated colour profiles from EEPROM into RAM. */
void color_load_calibration(void)
{
    s_color_calib_valid = color_calib_load(s_profiles);
}

/* Initialise the TCS34725 sensor: power on, set integration time and gain. */
void color_click_init(void)
{   
    I2C_2_Master_Init();

    color_writetoaddr(TCS_REG_ENABLE, 0x01u);   /* PON only */
    __delay_ms(3);
    color_writetoaddr(TCS_REG_ATIME, TCS_ATIME_103MS);
    color_writetoaddr(TCS_REG_CONTROL, TCS_AGAIN_16X);
    color_writetoaddr(TCS_REG_ENABLE, 0x03u);   /* AEN | PON */
    __delay_ms(110);                            /* wait for first valid cycle */
}

/* Write a single byte to a TCS34725 register over I2C. */
void color_writetoaddr(char address, char value)
{
    I2C_2_Master_Start();
    I2C_2_Master_Write(TCS_ADDR_WR);
    I2C_2_Master_Write(TCS_CMD_BYTE | (uint8_t)address);
    I2C_2_Master_Write((uint8_t)value);
    I2C_2_Master_Stop();
}

/* Read the 16-bit Red channel register from the sensor. */
uint16_t color_read_Red(void)
{
    uint16_t tmp;
    I2C_2_Master_Start();
    I2C_2_Master_Write(TCS_ADDR_WR);
    I2C_2_Master_Write(TCS_CMD_AUTOINC | TCS_REG_RDATAL);
    I2C_2_Master_RepStart();
    I2C_2_Master_Write(TCS_ADDR_RD);
    tmp = I2C_2_Master_Read(1);
    tmp |= (uint16_t)I2C_2_Master_Read(0) << 8;
    I2C_2_Master_Stop();
    return tmp;
}

/* Read the 16-bit Clear channel register from the sensor. */
uint16_t color_read_Clear(void)
{
    uint16_t tmp;
    I2C_2_Master_Start();
    I2C_2_Master_Write(TCS_ADDR_WR);
    I2C_2_Master_Write(TCS_CMD_AUTOINC | TCS_REG_CDATAL);
    I2C_2_Master_RepStart();
    I2C_2_Master_Write(TCS_ADDR_RD);
    tmp = I2C_2_Master_Read(1);
    tmp |= (uint16_t)I2C_2_Master_Read(0) << 8;
    I2C_2_Master_Stop();
    return tmp;
}


/* Read the 16-bit Green channel register from the sensor. */
uint16_t color_read_Green(void)
{
    uint16_t tmp;
    I2C_2_Master_Start();
    I2C_2_Master_Write(TCS_ADDR_WR);
    I2C_2_Master_Write(TCS_CMD_AUTOINC | TCS_REG_GDATAL);
    I2C_2_Master_RepStart();
    I2C_2_Master_Write(TCS_ADDR_RD);
    tmp = I2C_2_Master_Read(1);
    tmp |= (uint16_t)I2C_2_Master_Read(0) << 8;
    I2C_2_Master_Stop();
    return tmp;
}

/* Read the 16-bit Blue channel register from the sensor. */
uint16_t color_read_Blue(void)
{
    uint16_t tmp;
    I2C_2_Master_Start();
    I2C_2_Master_Write(TCS_ADDR_WR);
    I2C_2_Master_Write(TCS_CMD_AUTOINC | TCS_REG_BDATAL);
    I2C_2_Master_RepStart();
    I2C_2_Master_Write(TCS_ADDR_RD);
    tmp = I2C_2_Master_Read(1);
    tmp |= (uint16_t)I2C_2_Master_Read(0) << 8;
    I2C_2_Master_Stop();
    return tmp;
}

/* Poll the status register until RGBC data is valid or timeout. */
static uint8_t color_wait_avalid(void)
{
    uint16_t retries = 500u;
    while (retries-- > 0u) {
        uint8_t st;
        I2C_2_Master_Start();
        I2C_2_Master_Write(TCS_ADDR_WR);
        I2C_2_Master_Write(TCS_CMD_BYTE | TCS_REG_STATUS);
        I2C_2_Master_RepStart();
        I2C_2_Master_Write(TCS_ADDR_RD);
        st = I2C_2_Master_Read(0);
        I2C_2_Master_Stop();
        if (st & TCS_STATUS_AVALID) {
            return 1u;
        }
        __delay_ms(1);
    }
    return 0u;
}

/* Burst-read all four RGBC channels from the sensor into p_out. */
void color_read_RGBC(RGBC_t *p_out)
{
    uint8_t cl, ch, rl, rh, gl, gh, bl, bh;

    color_writetoaddr(TCS_REG_ENABLE, 0x01u);   /* PON only, clear AEN */
    color_writetoaddr(TCS_REG_ENABLE, 0x03u);   /* AEN | PON, restart cycle */
    color_wait_avalid();
    I2C_2_Master_Start();
    I2C_2_Master_Write(TCS_ADDR_WR);
    I2C_2_Master_Write(TCS_CMD_AUTOINC | TCS_REG_CDATAL);
    I2C_2_Master_RepStart();
    I2C_2_Master_Write(TCS_ADDR_RD);
    cl = I2C_2_Master_Read(1);
    ch = I2C_2_Master_Read(1);
    rl = I2C_2_Master_Read(1);
    rh = I2C_2_Master_Read(1);
    gl = I2C_2_Master_Read(1);
    gh = I2C_2_Master_Read(1);
    bl = I2C_2_Master_Read(1);
    bh = I2C_2_Master_Read(0);
    I2C_2_Master_Stop();

    p_out->c = (uint16_t)cl | ((uint16_t)ch << 8);
    p_out->r = (uint16_t)rl | ((uint16_t)rh << 8);
    p_out->g = (uint16_t)gl | ((uint16_t)gh << 8);
    p_out->b = (uint16_t)bl | ((uint16_t)bh << 8);
}

/* Find the closest calibrated profile using squared Euclidean distance. */
static Colour_t identify_colour(const ColorProfile_t *p_v)
{
    uint32_t best_dist = 0xFFFFFFFFuL;
    Colour_t best_color = COLOUR_UNKNOWN;
    uint8_t i;

    if (s_color_calib_valid == 0u) {
        return COLOUR_UNKNOWN;
    }

    for (i = 0u; i < NUM_COLOR_PROFILES; i++) {
        const ColorProfile_t *p = &s_profiles[i];
        int16_t dr = (int16_t)p_v->seq_r - (int16_t)p->seq_r;
        int16_t dg = (int16_t)p_v->seq_g - (int16_t)p->seq_g;
        int16_t db = (int16_t)p_v->seq_b - (int16_t)p->seq_b;
        uint32_t dist = (uint32_t)(dr * dr) + (uint32_t)(dg * dg) + (uint32_t)(db * db);

        if (dist < best_dist) {
            best_dist = dist;
            best_color = (Colour_t)i;
        }
    }

    return best_color;
}

/* Read Clear channel under a single illumination LED, averaged over N cycles. */
static uint16_t read_clear_avg(uint8_t n_samples)
{
    uint32_t sum = 0u;
    uint8_t i;
    for (i = 0u; i < n_samples; i++) {
        color_writetoaddr(TCS_REG_ENABLE, 0x01u);
        color_writetoaddr(TCS_REG_ENABLE, 0x03u);
        color_wait_avalid();
        sum += color_read_Clear();
    }
    return (uint16_t)(sum / n_samples);
}

/* Take sequential R/G/B single-LED reads and return normalized profile (0-255 per channel). */
static ColorProfile_t color_read_sequential(void)
{
    uint16_t cr;
    uint16_t cg;
    uint16_t cb;
    uint32_t total;
    ColorProfile_t result;

    color_led_red_only();
    __delay_ms(5);
    cr = read_clear_avg(4u);

    color_led_green_only();
    __delay_ms(5);
    cg = read_clear_avg(4u);

    color_led_blue_only();
    __delay_ms(5);
    cb = read_clear_avg(4u);

    color_led_off();

    total = (uint32_t)cr + (uint32_t)cg + (uint32_t)cb;
    if (total == 0u) {
        total = 1u;
    }

    result.seq_r = (uint8_t)(((uint32_t)cr * 255u) / total);
    result.seq_g = (uint8_t)(((uint32_t)cg * 255u) / total);
    result.seq_b = (uint8_t)(((uint32_t)cb * 255u) / total);

    return result;
}

/* Average the Clear channel over n_samples to get an ambient baseline. */
uint16_t color_sample_ambient(uint8_t n_samples)
{
    uint32_t sum = 0u;
    uint8_t i;
    for (i = 0u; i < n_samples; i++) {
        color_wait_avalid();
        sum += (uint32_t)color_read_Clear();
    }
    return (uint16_t)(sum / n_samples);
}

/* Set the Clear-channel high threshold for the sensor interrupt. */
void color_interrupt_init(uint16_t threshold)
{
    color_writetoaddr(TCS_REG_AILTL, 0x00u);
    color_writetoaddr(TCS_REG_AILTH, 0x00u);
    color_writetoaddr(TCS_REG_AIHTL, (uint8_t)(threshold & 0xFFu));
    color_writetoaddr(TCS_REG_AIHTH, (uint8_t)(threshold >> 8));
    color_writetoaddr(TCS_REG_PERS, 0x02u);
    color_writetoaddr(TCS_REG_ENABLE, 0x13u);   /* AIEN | AEN | PON */
}

/* Send the special command to clear the sensor's pending interrupt. */
void color_interrupt_clear(void)
{
    I2C_2_Master_Start();
    I2C_2_Master_Write(TCS_ADDR_WR);
    I2C_2_Master_Write(TCS_CMD_CLR_INT);
    I2C_2_Master_Stop();
}

/* Read a colour card up to 3 times; returns COLOUR_UNKNOWN if all fail. */
Colour_t read_colour_with_retry(void)
{
    uint8_t attempts = 0u;
    Colour_t result;

    while (attempts < 3u) {
        ColorProfile_t reading = color_read_sequential();
        result = identify_colour(&reading);

        if (result != COLOUR_UNKNOWN) {
            color_led_on();
            return result;
        }

        attempts++;
        __delay_ms(100);
    }

    color_led_on();
    return COLOUR_UNKNOWN;
}
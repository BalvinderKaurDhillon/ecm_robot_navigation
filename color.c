#include <xc.h>
#include <stdint.h>
#include "color.h"
#include "i2c.h"
#include "eeprom.h"
#include "calibration/calibration.h"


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

RGBC_t color_read_trimmed(void);
Colour_t identify_colour(RGBC_t *v);
Colour_t read_colour_with_retry(void);

void color_load_calibration(void)
{
    s_color_calib_valid = color_calib_load(s_profiles);
}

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

void color_writetoaddr(char address, char value)
{
    I2C_2_Master_Start();
    I2C_2_Master_Write(TCS_ADDR_WR);
    I2C_2_Master_Write(TCS_CMD_BYTE | (uint8_t)address);
    I2C_2_Master_Write((uint8_t)value);
    I2C_2_Master_Stop();
}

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

void color_read_RGBC(RGBC_t *p_out)
{
    uint8_t cl, ch, rl, rh, gl, gh, bl, bh;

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

Colour_t identify_colour(RGBC_t *v)
{
    uint16_t r_ratio;
    uint16_t g_ratio;
    uint16_t b_ratio;
    uint32_t best_dist = 0xFFFFFFFFuL;
    Colour_t best_color = COLOUR_UNKNOWN;
    uint8_t i;

    if (s_color_calib_valid == 0u) {
        return COLOUR_UNKNOWN;
    }

    if (v->c == 0u) {
        return COLOUR_UNKNOWN;
    }

    r_ratio = (uint16_t)(((uint32_t)v->r * 1000u) / v->c);
    g_ratio = (uint16_t)(((uint32_t)v->g * 1000u) / v->c);
    b_ratio = (uint16_t)(((uint32_t)v->b * 1000u) / v->c);

    for (i = 0u; i < NUM_COLOR_PROFILES; i++) {
        ColorProfile_t *p = &s_profiles[i];
        int32_t dr;
        int32_t dg;
        int32_t db;
        uint32_t dist;

        if (v->c < p->c_low || v->c > p->c_high) {
            continue;
        }

        dr = (int32_t)r_ratio - (int32_t)p->r_ratio;
        dg = (int32_t)g_ratio - (int32_t)p->g_ratio;
        db = (int32_t)b_ratio - (int32_t)p->b_ratio;
        dist = (uint32_t)(dr * dr) + (uint32_t)(dg * dg) + (uint32_t)(db * db);

        if (dist < best_dist) {
            best_dist = dist;
            best_color = (Colour_t)i;
        }
    }

    return best_color;
}

RGBC_t color_read_trimmed(void)
{
    RGBC_t samples[7];
    RGBC_t result;
    uint8_t i;
    uint8_t high_idx = 0u;
    uint8_t low_idx  = 0u;
    uint32_t sumR = 0u;
    uint32_t sumG = 0u;
    uint32_t sumB = 0u;
    uint32_t sumC = 0u;
    uint8_t count = 0u;

    /* collect 7 samples (atomic reads, 110ms between for fresh cycles) */
    for (i = 0u; i < 7u; i++) {
        color_read_RGBC(&samples[i]);
        __delay_ms(110);
    }

    /* find highest and lowest C index */
    for (i = 1u; i < 7u; i++) {
        if (samples[i].c > samples[high_idx].c) high_idx = i;
        if (samples[i].c < samples[low_idx].c)  low_idx  = i;
    }

    /* guard: all samples identical ? average all 7 */
    if (high_idx == low_idx) {
        for (i = 0u; i < 7u; i++) {
            sumR += samples[i].r;
            sumG += samples[i].g;
            sumB += samples[i].b;
            sumC += samples[i].c;
        }
        result.r = (uint16_t)(sumR / 7u);
        result.g = (uint16_t)(sumG / 7u);
        result.b = (uint16_t)(sumB / 7u);
        result.c = (uint16_t)(sumC / 7u);
        return result;
    }

    /* average remaining 5 */
    for (i = 0u; i < 7u; i++) {
        if (i == high_idx || i == low_idx) continue;
        sumR += samples[i].r;
        sumG += samples[i].g;
        sumB += samples[i].b;
        sumC += samples[i].c;
        count++;
    }

    result.r = (uint16_t)(sumR / count);
    result.g = (uint16_t)(sumG / count);
    result.b = (uint16_t)(sumB / count);
    result.c = (uint16_t)(sumC / count);

    return result;
}

void color_interrupt_init(uint16_t threshold)
{
    color_writetoaddr(TCS_REG_AILTL, (uint8_t)(threshold & 0xFFu));
    color_writetoaddr(TCS_REG_AILTH, (uint8_t)(threshold >> 8));
    color_writetoaddr(TCS_REG_AIHTL, 0xFFu);
    color_writetoaddr(TCS_REG_AIHTH, 0xFFu);
    color_writetoaddr(TCS_REG_PERS, 0x01u);
    color_writetoaddr(TCS_REG_ENABLE, 0x13u);   /* AIEN | AEN | PON */
}

void color_interrupt_clear(void)
{
    I2C_2_Master_Start();
    I2C_2_Master_Write(TCS_ADDR_WR);
    I2C_2_Master_Write(TCS_CMD_CLR_INT);
    I2C_2_Master_Stop();
}

Colour_t read_colour_with_retry(void)
{
    uint8_t attempts = 0u;
    Colour_t result;

    while (attempts < 3u) {
        RGBC_t reading = color_read_trimmed();
        result = identify_colour(&reading);

        if (result != COLOUR_UNKNOWN) {
            return result;
        }

        attempts++;
        __delay_ms(200);
    }

    return COLOUR_UNKNOWN;
}
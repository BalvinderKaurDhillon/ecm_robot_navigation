#include <xc.h>
#include <stdint.h>
#include "eeprom.h"
#include "calibration/calibration.h"

uint8_t ee_read(uint8_t addr)
{
    NVMADRH = 0x00;
    NVMADRL = addr;
    NVMCON1bits.NVMREG = 0b00;
    NVMCON1bits.RD = 1;
    return NVMDAT;
}

void ee_write(uint8_t addr, uint8_t val)
{
    NVMADRH = 0x00;
    NVMADRL = addr;
    NVMDAT = val;
    NVMCON1bits.NVMREG = 0b00;
    NVMCON1bits.WREN = 1;

    uint8_t gie_save = INTCONbits.GIE;
    INTCONbits.GIE = 0;
    NVMCON2 = 0x55;
    NVMCON2 = 0xAA;
    NVMCON1bits.WR = 1;
    INTCONbits.GIE = gie_save;

    while (NVMCON1bits.WR);
    NVMCON1bits.WREN = 0;
}

uint16_t ee_read16(uint8_t addr)
{
    uint16_t lo = ee_read(addr);
    uint16_t hi = ee_read(addr + 1);
    return (hi << 8) | lo;
}

void ee_write16(uint8_t addr, uint16_t val)
{
    ee_write(addr, (uint8_t)(val & 0xFFu));
    ee_write(addr + 1, (uint8_t)(val >> 8));
}

uint8_t calib_load(CalibData_t *p_data)
{
    if (ee_read(CALIB_ADDR_MAGIC) != CALIB_MAGIC) {
        return 0;
    }
    p_data->one_square_ms   = ee_read16(CALIB_ADDR_FWD_MS);
    p_data->arc_duration_ms = ee_read16(CALIB_ADDR_ARC_MS);
    return 1;
}

uint8_t color_calib_load(ColorProfile_t *p_profiles)
{
    uint8_t i;
    if (ee_read(COLOR_CALIB_ADDR_MAGIC) != COLOR_CALIB_MAGIC) {
        return 0u;
    }
    for (i = 0u; i < NUM_COLOR_PROFILES; i++) {
        uint8_t base = COLOR_CALIB_ADDR_PROFILES + (i * COLOR_PROFILE_SIZE);
        p_profiles[i].r_ratio = ee_read16(base + 0u);
        p_profiles[i].g_ratio = ee_read16(base + 2u);
        p_profiles[i].b_ratio = ee_read16(base + 4u);
        p_profiles[i].c_low   = ee_read16(base + 6u);
        p_profiles[i].c_high  = ee_read16(base + 8u);
    }
    return 1u;
}

uint16_t c_threshold_load(void)
{
    if (ee_read(COLOR_CALIB_ADDR_MAGIC) != COLOR_CALIB_MAGIC) {
        return 0u;
    }
    return ee_read16(COLOR_CALIB_ADDR_THRESHOLD);
}

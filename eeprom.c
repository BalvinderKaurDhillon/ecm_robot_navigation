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

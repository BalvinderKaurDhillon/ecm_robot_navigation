/* -----
File name:   eeprom.c
Description: Implements PIC18 EEPROM access using non-volatile memory registers. Also
             provides higher-level helpers that load motor calibration and
             color calibration data from fixed EEPROM addresses.
Inputs:      EEPROM byte addresses (uint8_t), data values to write
Outputs:     Data read from EEPROM, success/failure flags for calibration loads
Assumptions: Running on PIC18 with XC8. EEPROM cells at the magic-byte
             addresses are 0xFF on a blank device.
             Interrupts may be globally enabled before any call is made.
-----*/

#include <xc.h>
#include <stdint.h>
#include "eeprom.h"
#include "calibration/calibration.h"

// Read one byte from data EEPROM at the given address
uint8_t ee_read(uint8_t addr)
{
    NVMADRH = 0x00;              // High address byte is always 0 for data EEPROM
    NVMADRL = addr;              // Set the target EEPROM address
    NVMCON1bits.NVMREG = 0b00;  // Select data EEPROM
    NVMCON1bits.RD = 1;          // Trigger the read
    return NVMDAT;
}

// Write one byte to data EEPROM at the given address.
// GIE is saved, cleared, and restored to not interrupt the 0x55/0xAA unlock sequence.
void ee_write(uint8_t addr, uint8_t val)
{
    NVMADRH = 0x00;
    NVMADRL = addr;
    NVMDAT  = val;
    NVMCON1bits.NVMREG = 0b00;  // Data EEPROM region
    NVMCON1bits.WREN   = 1;      // Enable writes

    uint8_t gie_save = INTCONbits.GIE; // Save global interrupt enable state
    INTCONbits.GIE = 0;                // Disable interrupts for the unlock sequence
    NVMCON2 = 0x55;                    // First unlock byte (required by hardware)
    NVMCON2 = 0xAA;                    // Second unlock byte
    NVMCON1bits.WR = 1;                // Start the write cycle
    INTCONbits.GIE = gie_save;         // Restore interrupt state

    while (NVMCON1bits.WR);    // Wait for hardware to clear WR when write is done
    NVMCON1bits.WREN = 0;      // Disable further writes as a safety measure
}

// Read a 16-bit value stored in little-endian order (low byte at addr, high byte at addr+1)
uint16_t ee_read16(uint8_t addr)
{
    uint16_t lo = ee_read(addr);
    uint16_t hi = ee_read(addr + 1);
    return (hi << 8) | lo;
}

// Write a 16-bit value (low byte to addr, high byte to addr+1)
void ee_write16(uint8_t addr, uint16_t val)
{
    ee_write(addr,     (uint8_t)(val & 0xFFu));  // Low byte
    ee_write(addr + 1, (uint8_t)(val >> 8));      // High byte
}

// Load motor calibration data from EEPROM into *p_data.
// Returns 1 if the magic byte is present (data was previously saved), 0 otherwise.
uint8_t calib_load(CalibData_t *p_data)
{
    if (ee_read(CALIB_ADDR_MAGIC) != CALIB_MAGIC) {
        return 0;  // Magic byte mismatch: EEPROM has never been written by calib_run
    }
    p_data->one_square_ms   = ee_read16(CALIB_ADDR_FWD_MS); // Forward drive duration for one grid square
    p_data->arc_duration_ms = ee_read16(CALIB_ADDR_ARC_MS); // Duration for a full 180-degree turn
    return 1;
}

// Load all color profiles from EEPROM into the p_profiles array.
// Returns 1 if color calibration magic byte is present, 0 otherwise.
uint8_t color_calib_load(ColorProfile_t *p_profiles)
{
    uint8_t i;
    if (ee_read(COLOR_CALIB_ADDR_MAGIC) != COLOR_CALIB_MAGIC) {
        return 0u;  // Color profiles have not been saved yet
    }
    for (i = 0u; i < NUM_COLOR_PROFILES; i++) {
        uint8_t base = COLOR_CALIB_ADDR_PROFILES + (i * COLOR_PROFILE_SIZE); // Start address of profile i
        p_profiles[i].seq_r = ee_read(base + 0u); // Normalized red response
        p_profiles[i].seq_g = ee_read(base + 1u); // Normalized green response
        p_profiles[i].seq_b = ee_read(base + 2u); // Normalized blue response
    }
    return 1u;
}

// Load the clear-channel threshold used for color interrupt detection.
// Returns 0 if color calibration has not been saved.
uint16_t c_threshold_load(void)
{
    if (ee_read(COLOR_CALIB_ADDR_MAGIC) != COLOR_CALIB_MAGIC) {
        return 0u;
    }
    return ee_read16(COLOR_CALIB_ADDR_THRESHOLD);
}

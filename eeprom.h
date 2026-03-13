/* -----
File name:   eeprom.h
Description: Public API for PIC18 internal data EEPROM access and calibration
             data loading. Declares byte- and word-level read/write helpers as
             well as higher-level routines that deserialize motor and color
             calibration structures from EEPROM.
Inputs:      N/A (header only – callers supply addresses and data values)
Outputs:     N/A (header only)
Assumptions: Compiled for a PIC18 device with XC8; calibration.h is in the
             calibration/ subdirectory relative to this file.
-----*/

#ifndef _EEPROM_H
#define _EEPROM_H

#include <stdint.h>
#include "calibration/calibration.h"

uint8_t  ee_read(uint8_t addr);                    // Read one byte from data EEPROM at addr
void     ee_write(uint8_t addr, uint8_t val);      // Write one byte to data EEPROM at addr
uint16_t ee_read16(uint8_t addr);                  // Read a 16-bit little-endian word (addr, addr+1)
void     ee_write16(uint8_t addr, uint16_t val);   // Write a 16-bit little-endian word to (addr, addr+1)

// Load motor calibration from EEPROM into *p_data; returns 1 on success, 0 if not saved yet
uint8_t calib_load(CalibData_t *p_data);

// Load all color profiles from EEPROM into p_profiles[]; returns 1 on success, 0 if not saved yet
uint8_t  color_calib_load(ColorProfile_t *p_profiles);

// Load the color-detection clear-channel threshold from EEPROM; returns 0 if not saved yet
uint16_t c_threshold_load(void);

#endif

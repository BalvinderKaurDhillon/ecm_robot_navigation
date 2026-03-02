#ifndef _EEPROM_H
#define _EEPROM_H

#include <stdint.h>
#include "calibration/calibration.h"

uint8_t  ee_read(uint8_t addr);
void     ee_write(uint8_t addr, uint8_t val);
uint16_t ee_read16(uint8_t addr);
void     ee_write16(uint8_t addr, uint16_t val);

uint8_t calib_load(CalibData_t *p_data);

#endif

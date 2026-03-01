#ifndef _CALIBRATION_H
#define _CALIBRATION_H

#include <stdint.h>
#include "dc_motor.h"

#define CALIB_MAGIC         0xCAu
#define CALIB_ADDR_MAGIC    0u
#define CALIB_ADDR_FWD_MS   1u
#define CALIB_ADDR_ARC_MS   3u

#define ARC_POWER_OUTER     60u
#define ARC_POWER_INNER     30u

#define FWD_DEFAULT_MS      500u
#define ARC_DEFAULT_MS      300u

#define FWD_STEP_MS         50u
#define ARC_STEP_MS         20u

#define FWD_MIN_MS          100u
#define ARC_MIN_MS          50u

typedef struct {
    uint16_t one_square_ms;
    uint16_t arc_duration_ms;
} CalibData_t;

/* Returns 1 if valid calibration found in EEPROM, 0 otherwise */
uint8_t calib_load(CalibData_t *p_data);

/* Interactive 2-phase calibration: forward then arc */
void calib_run(CalibData_t *p_data, DC_motor *p_mL, DC_motor *p_mR);

#endif

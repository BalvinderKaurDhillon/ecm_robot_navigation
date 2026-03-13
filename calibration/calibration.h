/*
 * File:   calibration.h
 * Description: Shared calibration constants and types. Defines EEPROM
 *              addresses for motor timing and colour profiles, motor power
 *              tuning parameters, and the CalibData / ColorProfile structs.
 * Input: None (header only).
 * Output: None (header only).
 * Assumptions: EEPROM regions do not overlap between motor and colour data.
 */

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

/* Motor power and right-bias: tune in one place; used by dc_motor and path_stack */
#define FWD_POWER               30u
#define REVERSE_STRAIGHT_POWER  30u
#define FWD_RIGHT_BIAS          2u
#define REVERSE_RIGHT_BIAS      2u
#define TURN_RIGHT_BIAS         0u
#define TURN_POWER_LEFT         50u
#define TURN_POWER_RIGHT        55u
#define TURN_RAMP_STEP          5u

#define FWD_DEFAULT_MS      1500u
#define ARC_DEFAULT_MS      660u

#define FWD_STEP_MS         50u
#define ARC_STEP_MS         20u

#define FWD_MIN_MS          100u
#define ARC_MIN_MS          50u

typedef struct {
    uint16_t one_square_ms;
    uint16_t arc_duration_ms;
} CalibData_t;

/* Interactive 2-phase calibration: forward then arc */
void calib_run(CalibData_t *p_data, DC_motor *p_mL, DC_motor *p_mR);

/* ========== Color Calibration (EEPROM region 16-46) ========== */

#define COLOR_CALIB_MAGIC           0xCBu
#define COLOR_CALIB_ADDR_MAGIC      16u
#define COLOR_CALIB_ADDR_THRESHOLD  17u
#define COLOR_CALIB_ADDR_PROFILES   19u
#define COLOR_PROFILE_SIZE          3u
#define NUM_COLOR_PROFILES          9u

/* Normalized Clear-channel response under each single-LED illumination (0-255). */
typedef struct {
    uint8_t seq_r;
    uint8_t seq_g;
    uint8_t seq_b;
} ColorProfile_t;

#endif

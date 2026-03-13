/* -----
File name:   calibration.h
Description: Central configuration header for the maze-solving buggy. Defines
             EEPROM address layout, motor power constants, timing defaults and
             tuning steps, color calibration storage layout, and shared data
             types used by both the main application and the calibration tool.
Inputs:      N/A (header only – contains only #defines, typedefs, and one prototype)
Outputs:     N/A (header only)
Assumptions: All timing values are in milliseconds. Motor power values are
             percentages (0-100). EEPROM region 0-5 is for motor calibration;
             region 16-46 is for color calibration.
-----*/

#ifndef _CALIBRATION_H
#define _CALIBRATION_H

#include <stdint.h>
#include "dc_motor.h"

/* --- Motor calibration EEPROM layout (addresses 0-5) --- */
#define CALIB_MAGIC         0xCAu  // Value that confirms motor calibration has been saved
#define CALIB_ADDR_MAGIC    0u     // EEPROM address of the motor calibration magic byte
#define CALIB_ADDR_FWD_MS   1u     // EEPROM address of one-square forward duration 
#define CALIB_ADDR_ARC_MS   3u     // EEPROM address of 180-degree turn duration

/* --- Arc/turn motor power levels --- */
#define ARC_POWER_OUTER     60u    // Power applied to the outer wheel during a turn
#define ARC_POWER_INNER     30u    // Power applied to the inner wheel during a turn

/* --- Motor power and straight-line bias constants --- */
// These are shared between dc_motor.c, path_stack.c, and main.c so they stay in sync
#define FWD_POWER               30u  // Drive power for forward motion (out of 100)
#define REVERSE_STRAIGHT_POWER  30u  // Drive power for straight reverse motion
#define FWD_RIGHT_BIAS          2u   // Extra power added to right motor to correct left drift going forward
#define REVERSE_RIGHT_BIAS      3u   // Extra power for right motor during reverse (currently no bias needed)
#define TURN_RIGHT_BIAS         0u   // Extra power for right motor during turns
#define TURN_POWER_LEFT         50u  // Power level for left-turn maneuver
#define TURN_POWER_RIGHT        55u  // Power level for right-turn maneuver
#define TURN_RAMP_STEP          5u   // Power increment per step when ramping turns up or down

/* --- Default timing values (used when EEPROM has not been calibrated) --- */
#define FWD_DEFAULT_MS      1500u  // Default forward drive time for one grid square (ms)
#define ARC_DEFAULT_MS      660u   // Default 180-degree turn duration (ms)

/* --- Calibration adjustment step sizes --- */
#define FWD_STEP_MS         50u    // Amount to increase/decrease forward time per +/- key press
#define ARC_STEP_MS         20u    // Amount to increase/decrease turn time per +/- key press

/* --- Calibration minimum clamp values --- */
#define FWD_MIN_MS          100u   // Minimum allowed forward time (prevents zero/negative drive)
#define ARC_MIN_MS          50u    // Minimum allowed arc turn time

// Holds the two motor timing values produced during calibration
typedef struct {
    uint16_t one_square_ms;   // Time (ms) to drive forward exactly one grid square
    uint16_t arc_duration_ms; // Time (ms) for a full 180-degree in-place turn
} CalibData_t;

// Run the interactive two-phase calibration (forward then turn); saves results to EEPROM
void calib_run(CalibData_t *p_data, DC_motor *p_mL, DC_motor *p_mR);

/* --- Color calibration EEPROM layout (addresses 16-46) --- */
#define COLOR_CALIB_MAGIC           0xCBu  // Value that confirms color calibration has been saved
#define COLOR_CALIB_ADDR_MAGIC      16u    // EEPROM address of the color calibration magic byte
#define COLOR_CALIB_ADDR_THRESHOLD  17u    // EEPROM address of clear-channel interrupt threshold
#define COLOR_CALIB_ADDR_PROFILES   19u    // EEPROM start address for the color profile array
#define COLOR_PROFILE_SIZE          3u     // Bytes per profile: one each for seq_r, seq_g, seq_b
#define NUM_COLOR_PROFILES          9u     // Total number of distinct colors that can be stored

// Normalized color response: fraction of total light returned under each single-LED illumination.
// Each component is scaled to 0-255 so that seq_r + seq_g + seq_b ≈ 255.
typedef struct {
    uint8_t seq_r;  // Normalized sensor response under red LED illumination
    uint8_t seq_g;  // Normalized sensor response under green LED illumination
    uint8_t seq_b;  // Normalized sensor response under blue LED illumination
} ColorProfile_t;

#endif

/* -----
File name:   path_stack.h
Description: Functions for the path-recording stack used during maze solving.
             As the buggy moves, every straight segment and every turn is pushed
             onto the stack. When the maze is complete (white card) or a dead end
             is reached (black card), the stack is replayed in reverse to retrace
             the route back to the start.
Inputs:      N/A (header only)
Outputs:     N/A (header only)
Assumptions: Stack capacity is PATH_MAX_ENTRIES. Each entry is 2 bytes. Time
             values are clamped to 14 bits (max ~16 s). Angle codes map to the
             four discrete turn angles the robot can execute (45/90/135/180 deg).
-----*/

#ifndef _PATH_STACK_H
#define _PATH_STACK_H

#include <stdint.h>
#include "dc_motor.h"
#include "color.h"

/* Angle codes passed to path_push_turn and used in ColorAction_t */
#define PATH_ANGLE_45     0u  // 45-degree turn
#define PATH_ANGLE_90     1u  // 90-degree turn
#define PATH_ANGLE_135    2u  // 135-degree turn
#define PATH_ANGLE_180    3u  // 180-degree turn

#define PATH_MAX_ENTRIES  60u  // Maximum number of moves/turns the stack can hold

/*
 * Compact 2-byte path entry:
 *   tag_dir bit7  : 1 = turn entry, 0 = move entry
 *   tag_dir bit6  : direction for moves: 1=reverse, 0=forward;
 *                               for turns: 1=left, 0=right
 *   tag_dir [5:4] : (turns only) angle code (PATH_ANGLE_xx)
 *   tag_dir [5:0] : (moves only) high 6 bits of the time value
 *   data          : (moves only) low 8 bits of the time value; 0 for turns
 */
typedef struct {
    uint8_t tag_dir;  // Encodes entry type, direction, and upper time bits
    uint8_t data;     // Lower 8 bits of drive duration for move entries, unused for turns
} PathEntry_t;

void     path_init(void);                                         // Reset the stack to empty
uint8_t  path_push_move(uint8_t is_reverse, uint16_t time_ms);   // Push a straight drive segment; returns 0 if full
uint8_t  path_push_turn(uint8_t is_left, uint8_t angle_code);    // Push a turn; returns 0 if full
uint8_t  path_pop(uint8_t *p_is_turn, uint8_t *p_dir, uint16_t *p_param); // Pop and decode top entry; returns 0 if empty
uint8_t  path_is_empty(void);  // Returns 1 if no entries remain, 0 otherwise
uint8_t  path_used(void);      // Returns the current number of entries on the stack

// Replay the entire stack in reverse, executing the inverse of each recorded action
void     path_retrace(DC_motor *p_mL, DC_motor *p_mR);

// Undo the last move+turn pair to back out of a dead-end corridor
void     path_recover(DC_motor *p_mL, DC_motor *p_mR, uint16_t fwd_accum_ms);

/*
 * Lookup table entry mapping a detected card color to the robot action:
 *   rev_mult   : how many quarter-squares to reverse before turning (1 = one quarter, 2 = two quarters)
 *   is_left    : 1 = turn left, 0 = turn right
 *   angle_code : one of PATH_ANGLE_xx
 */
typedef struct {
    uint8_t rev_mult;    // Reverse distance multiplier (in quarter-squares)
    uint8_t is_left;     // Turn direction: 1=left, 0=right
    uint8_t angle_code;  // Turn angle (PATH_ANGLE_xx)
} ColorAction_t;

// Execute the action for the given colour (reverse + turn) and optionally record it
void execute_instruction(Colour_t colour, DC_motor *mL, DC_motor *mR,
                         uint16_t one_sq_ms, uint8_t do_record);

#endif

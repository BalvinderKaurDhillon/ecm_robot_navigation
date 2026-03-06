#ifndef _PATH_STACK_H
#define _PATH_STACK_H

#include <stdint.h>
#include "dc_motor.h"
#include "color.h"

/* Same power for forward/reverse during navigation and retrace (plan: 80). */
#define PATH_DRIVE_POWER  80u

/* Angle codes for path_push_turn: 45, 90, 135, 180 deg */
#define PATH_ANGLE_45     0u
#define PATH_ANGLE_90     1u
#define PATH_ANGLE_135    2u
#define PATH_ANGLE_180    3u

#define PATH_MAX_ENTRIES  60u

/* bit7=is_turn, bit6=dir, [5:4]=angle(turn) or [5:0]=time_hi(move); .data=time_lo or 0 */
typedef struct {
    uint8_t tag_dir;
    uint8_t data;
} PathEntry_t;

void     path_init(void);
uint8_t  path_push_move(uint8_t is_reverse, uint16_t time_ms);
uint8_t  path_push_turn(uint8_t is_left, uint8_t angle_code);
uint8_t  path_pop(uint8_t *p_is_turn, uint8_t *p_dir, uint16_t *p_param);
uint8_t  path_is_empty(void);
uint8_t  path_used(void);

void     path_retrace(DC_motor *p_mL, DC_motor *p_mR);
void     path_recover(DC_motor *p_mL, DC_motor *p_mR, uint16_t fwd_accum_ms);

typedef struct {
    uint8_t rev_mult;
    uint8_t is_left;
    uint8_t angle_code;
} ColorAction_t;

void execute_instruction(Colour_t colour, DC_motor *mL, DC_motor *mR,
                         uint16_t one_sq_ms, uint8_t do_record);

#endif

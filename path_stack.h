#ifndef _PATH_STACK_H
#define _PATH_STACK_H

#include <stdint.h>

/* Same power for forward/reverse during navigation and retrace (plan: 80). */
#define PATH_DRIVE_POWER  80u

/* Angle codes for path_push_turn: 45, 90, 135, 180 deg */
#define PATH_ANGLE_45     0u
#define PATH_ANGLE_90     1u
#define PATH_ANGLE_135    2u
#define PATH_ANGLE_180    3u

/* Forward declaration for motor struct (path_stack.c needs full type). */
struct DC_motor;
typedef struct DC_motor DC_motor;

void     path_init(void);
uint8_t  path_push_move(uint8_t is_reverse, uint16_t time_ms);
uint8_t  path_push_turn(uint8_t is_left, uint8_t angle_code);
uint8_t  path_pop(uint8_t *p_is_turn, uint8_t *p_dir, uint16_t *p_param);
uint8_t  path_is_empty(void);
uint16_t path_used(void);

void     path_retrace(DC_motor *p_mL, DC_motor *p_mR);
void     path_recover(DC_motor *p_mL, DC_motor *p_mR, uint16_t fwd_accum_ms);

#endif

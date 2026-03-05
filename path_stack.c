#include <xc.h>
#include <stdint.h>
#include "path_stack.h"
#include "dc_motor.h"

#define PATH_STACK_SIZE  512u
#define TIME_MS_MAX      0x3FFFu
#define TURN_FLAG        0x80u
#define DIR_BIT          0x40u

static uint8_t s_buf[PATH_STACK_SIZE];
static uint16_t s_top;

static void exec_turn(DC_motor *p_mL, DC_motor *p_mR, uint8_t is_left, uint8_t angle_code)
{
    switch (angle_code) {
        case PATH_ANGLE_45:
            if (is_left) turnLeft45(p_mL, p_mR);
            else turnRight45(p_mL, p_mR);
            break;
        case PATH_ANGLE_90:
            if (is_left) turnLeft90(p_mL, p_mR);
            else turnRight90(p_mL, p_mR);
            break;
        case PATH_ANGLE_135:
            if (is_left) turnLeft135(p_mL, p_mR);
            else turnRight135(p_mL, p_mR);
            break;
        case PATH_ANGLE_180:
            turn180(p_mL, p_mR);
            break;
        default:
            break;
    }
}

void path_init(void)
{
    s_top = 0u;
}

uint8_t path_push_move(uint8_t is_reverse, uint16_t time_ms)
{
    uint16_t t = time_ms;
    if (t > TIME_MS_MAX) t = TIME_MS_MAX;
    if (s_top + 2u > PATH_STACK_SIZE) return 0u;
    s_buf[s_top++] = (uint8_t)(t & 0xFFu);
    s_buf[s_top++] = (uint8_t)((is_reverse ? DIR_BIT : 0u) | ((t >> 8u) & 0x3Fu));
    return 1u;
}

uint8_t path_push_turn(uint8_t is_left, uint8_t angle_code)
{
    if (s_top + 1u > PATH_STACK_SIZE) return 0u;
    s_buf[s_top++] = (uint8_t)(TURN_FLAG | (is_left ? DIR_BIT : 0u) | ((angle_code & 3u) << 4u));
    return 1u;
}

uint8_t path_pop(uint8_t *p_is_turn, uint8_t *p_dir, uint16_t *p_param)
{
    if (s_top == 0u) return 0u;
    uint8_t h = s_buf[--s_top];
    if (h & TURN_FLAG) {
        *p_is_turn = 1u;
        *p_dir = (h & DIR_BIT) ? 1u : 0u;
        *p_param = (uint16_t)((h >> 4u) & 3u);
        return 1u;
    }
    if (s_top == 0u) {
        s_top++;
        return 0u;
    }
    uint8_t lo = s_buf[--s_top];
    *p_is_turn = 0u;
    *p_dir = (h & DIR_BIT) ? 1u : 0u;
    *p_param = (uint16_t)(((uint16_t)(h & 0x3Fu) << 8u) | (uint16_t)lo);
    return 1u;
}

uint8_t path_is_empty(void)
{
    return (s_top == 0u) ? 1u : 0u;
}

uint16_t path_used(void)
{
    return s_top;
}

void path_retrace(DC_motor *p_mL, DC_motor *p_mR)
{
    turn180(p_mL, p_mR);
    while (!path_is_empty()) {
        uint8_t is_turn, dir;
        uint16_t param;
        if (!path_pop(&is_turn, &dir, &param)) break;
        if (is_turn) {
            dir ^= 1u;
            exec_turn(p_mL, p_mR, dir, (uint8_t)param);
        } else {
            drive_timed(p_mL, p_mR, dir, param, PATH_DRIVE_POWER);
        }
    }
}

void path_recover(DC_motor *p_mL, DC_motor *p_mR, uint16_t fwd_accum_ms)
{
    drive_timed(p_mL, p_mR, 1u, fwd_accum_ms, PATH_DRIVE_POWER);
    if (path_is_empty()) return;
    uint8_t is_turn, dir;
    uint16_t param;
    if (!path_pop(&is_turn, &dir, &param)) return;
    if (!is_turn) return;
    dir ^= 1u;
    exec_turn(p_mL, p_mR, dir, (uint8_t)param);
    if (!path_pop(&is_turn, &dir, &param)) return;
    if (is_turn) return;
    dir ^= 1u;
    drive_timed(p_mL, p_mR, dir, param, PATH_DRIVE_POWER);
}

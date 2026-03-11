#include <xc.h>
#include <stdint.h>
#include "path_stack.h"
#include "dc_motor.h"
#include "color.h"
#include "calibration/calibration.h"
#include "uart.h"

#define TIME_MS_MAX      0x3FFFu
#define TURN_FLAG        0x80u
#define DIR_BIT          0x40u

#define DEBUG_BUF_SIZE   8u
static char s_dbg_buf[DEBUG_BUF_SIZE];

static void dbg_print_u16(uint16_t v)
{
    char *p = s_dbg_buf;
    uint16_t div = 10000u;
    uint8_t started = 0u;
    while (div > 0u) {
        uint8_t d = (uint8_t)(v / div);
        if (d != 0u || started || div == 1u) {
            *p++ = (char)('0' + d);
            started = 1u;
        }
        v %= div;
        div /= 10u;
    }
    *p = '\0';
    uart_send_string(s_dbg_buf);
}

static PathEntry_t s_stack[PATH_MAX_ENTRIES];
static uint8_t s_top;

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
            if (is_left) turnLeft180(p_mL, p_mR);
            else turn180(p_mL, p_mR);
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
    if (s_top >= PATH_MAX_ENTRIES) return 0u;
    s_stack[s_top].data = (uint8_t)(t & 0xFFu);
    s_stack[s_top].tag_dir = (uint8_t)((is_reverse ? DIR_BIT : 0u) | ((t >> 8u) & 0x3Fu));
    s_top++;
    return 1u;
}

uint8_t path_push_turn(uint8_t is_left, uint8_t angle_code)
{
    if (s_top >= PATH_MAX_ENTRIES) return 0u;
    s_stack[s_top].data = 0u;
    s_stack[s_top].tag_dir = (uint8_t)(TURN_FLAG | (is_left ? DIR_BIT : 0u) | ((angle_code & 3u) << 4u));
    s_top++;
    return 1u;
}

uint8_t path_pop(uint8_t *p_is_turn, uint8_t *p_dir, uint16_t *p_param)
{
    if (s_top == 0u) return 0u;
    s_top--;
    uint8_t h = s_stack[s_top].tag_dir;
    uint8_t d = s_stack[s_top].data;
    if (h & TURN_FLAG) {
        *p_is_turn = 1u;
        *p_dir = (h & DIR_BIT) ? 1u : 0u;
        *p_param = (uint16_t)((h >> 4u) & 3u);
        return 1u;
    }
    *p_is_turn = 0u;
    *p_dir = (h & DIR_BIT) ? 1u : 0u;
    *p_param = (uint16_t)(((uint16_t)(h & 0x3Fu) << 8u) | (uint16_t)d);
    return 1u;
}

uint8_t path_is_empty(void)
{
    return (s_top == 0u) ? 1u : 0u;
}

uint8_t path_used(void)
{
    return s_top;
}

void path_retrace(DC_motor *p_mL, DC_motor *p_mR)
{
    uart_send_string("Retrace: ");
    dbg_print_u16((uint16_t)path_used());
    uart_send_string(" entries\r\n");

    while (!path_is_empty()) {
        uint8_t is_turn, dir;
        uint16_t param;
        if (!path_pop(&is_turn, &dir, &param)) break;
        if (is_turn) {
            dir ^= 1u;
            uart_send_string("Pop: TURN ");
            uart_send_string(dir ? "left " : "right ");
            if (param == 0u) uart_send_string("45");
            else if (param == 1u) uart_send_string("90");
            else if (param == 2u) uart_send_string("135");
            else uart_send_string("180");
            uart_send_string("\r\n");
            exec_turn(p_mL, p_mR, dir, (uint8_t)param);
        } else {
            dir ^= 1u;
            uart_send_string("Pop: MOVE ");
            uart_send_string(dir ? "rev " : "fwd ");
            dbg_print_u16(param);
            uart_send_string("ms\r\n");
            uint8_t pwr = dir ? REVERSE_STRAIGHT_POWER : FWD_POWER;
            drive_timed(p_mL, p_mR, dir, param, pwr);
        }
    }
    uart_send_string("Retrace done\r\n");
}

void path_recover(DC_motor *p_mL, DC_motor *p_mR, uint16_t fwd_accum_ms)
{
    drive_timed(p_mL, p_mR, 1u, fwd_accum_ms, REVERSE_STRAIGHT_POWER);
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
    uint8_t pwr = dir ? REVERSE_STRAIGHT_POWER : FWD_POWER;
    drive_timed(p_mL, p_mR, dir, param, pwr);
}

static const ColorAction_t ACTION_TABLE[7] = {
    {1, 0, PATH_ANGLE_90},   /* RED */
    {1, 1, PATH_ANGLE_90},   /* GREEN */
    {1, 0, PATH_ANGLE_180},  /* BLUE */
    {2, 0, PATH_ANGLE_90},   /* YELLOW */
    {2, 1, PATH_ANGLE_90},   /* PINK */
    {1, 0, PATH_ANGLE_135},  /* ORANGE */
    {1, 1, PATH_ANGLE_135},  /* LIGHT_BLUE */
};

void execute_instruction(Colour_t colour, DC_motor *mL, DC_motor *mR,
                         uint16_t one_sq_ms, uint8_t do_record)
{
    if (colour >= 7u) return;
    const ColorAction_t *a = &ACTION_TABLE[colour];
    uint16_t rev_ms = (one_sq_ms * a->rev_mult) >> 2;

    drive_timed(mL, mR, 1u, rev_ms, REVERSE_STRAIGHT_POWER);
    exec_turn(mL, mR, a->is_left, a->angle_code);

    if (do_record) {
        path_push_move(1u, rev_ms);
        path_push_turn(a->is_left, a->angle_code);
    }
}

/* -----
File name:   path_stack.c
Description: Implements a LIFO stack that records every straight drive segment
             and turn made during maze exploration. Each entry is packed into
             2 bytes to minimise memory usage on the PIC18. When the maze end
             (white card) is found, path_retrace() replays all recorded actions
             in reverse to navigate back to the start. path_recover() handles
             partial reversal when a dead end (black card) is detected.
Inputs:      Motor pointers, direction flags, angle codes, drive durations (ms)
Outputs:     Motor commands that physically retrace or recover the robot's path;
             UART debug strings showing each popped entry
Assumptions: Stack size is PATH_MAX_ENTRIES (60 entries). Time values are
             clamped to 14 bits (~16.3 s max). execute_instruction() relies on
             the ACTION_TABLE having exactly 7 entries matching the Colour_t enum.
-----*/

#include <xc.h>
#include <stdint.h>
#include "path_stack.h"
#include "dc_motor.h"
#include "color.h"
#include "calibration/calibration.h"
#include "uart.h"

#define TIME_MS_MAX      0x3FFFu  // Maximum storable time value (14 bits = 16383 ms)
#define TURN_FLAG        0x80u    // Bit set in tag_dir to mark a turn entry
#define DIR_BIT          0x40u    // Bit set in tag_dir to encode direction (reverse or left)

#define DEBUG_BUF_SIZE   8u
static char s_dbg_buf[DEBUG_BUF_SIZE];

// Print a uint16_t value as decimal ASCII over UART without leading zeros
static void dbg_print_u16(uint16_t v)
{
    char *p = s_dbg_buf;
    uint16_t div = 10000u;
    uint8_t started = 0u;
    while (div > 0u) {
        uint8_t d = (uint8_t)(v / div);
        if (d != 0u || started || div == 1u) {  // Skip leading zeros, but always print the units digit
            *p++ = (char)('0' + d);
            started = 1u;
        }
        v %= div;
        div /= 10u;
    }
    *p = '\0';
    uart_send_string(s_dbg_buf);
}

static PathEntry_t s_stack[PATH_MAX_ENTRIES];  // The path stack array
static uint8_t s_top;                          // Index of the next free slot (0 = empty)

// Dispatch a physical turn based on direction and angle code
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

// Reset the stack to empty
void path_init(void)
{
    s_top = 0u;
}

// Push a straight drive segment onto the stack 
// is_reverse=1 means the robot was driving backwards when this segment was recorded
// time_ms is clamped to TIME_MS_MAX and split across tag_dir[5:0] and data
// Returns 1 if successful, 0 if the stack is full
uint8_t path_push_move(uint8_t is_reverse, uint16_t time_ms)
{
    uint16_t t = time_ms;
    if (t > TIME_MS_MAX) t = TIME_MS_MAX;          // Clamp to 14-bit maximum
    if (s_top >= PATH_MAX_ENTRIES) return 0u;       // Stack overflow guard
    s_stack[s_top].data    = (uint8_t)(t & 0xFFu); // Low 8 bits of time
    // tag_dir: TURN_FLAG=0 (move), DIR_BIT set if reverse, high 6 bits of time in [5:0]
    s_stack[s_top].tag_dir = (uint8_t)((is_reverse ? DIR_BIT : 0u) | ((t >> 8u) & 0x3Fu));
    s_top++;
    return 1u;
}

// Push a turn onto the stack
// is_left=1 for a left turn. angle_code is one of PATH_ANGLE_xx
// Encoded as: TURN_FLAG=1, DIR_BIT set if left, angle in bits [5:4]; data=0
// Returns 1 if successful, 0 if the stack is full
uint8_t path_push_turn(uint8_t is_left, uint8_t angle_code)
{
    if (s_top >= PATH_MAX_ENTRIES) return 0u;
    s_stack[s_top].data    = 0u;
    // Pack: TURN_FLAG | direction bit | angle code shifted into bits [5:4]
    s_stack[s_top].tag_dir = (uint8_t)(TURN_FLAG | (is_left ? DIR_BIT : 0u) | ((angle_code & 3u) << 4u));
    s_top++;
    return 1u;
}

// Pop and decode the top entry from the stack  
// Outputs: *p_is_turn (1=turn, 0=move), *p_dir (direction), *p_param (angle code or time ms)
// Returns 1 if an entry was popped, 0 if the stack was already empty
uint8_t path_pop(uint8_t *p_is_turn, uint8_t *p_dir, uint16_t *p_param)
{
    if (s_top == 0u) return 0u;
    s_top--;
    uint8_t h = s_stack[s_top].tag_dir;
    uint8_t d = s_stack[s_top].data;
    if (h & TURN_FLAG) {
        *p_is_turn = 1u;
        *p_dir     = (h & DIR_BIT) ? 1u : 0u;          // 1=left, 0=right
        *p_param   = (uint16_t)((h >> 4u) & 3u);        // Angle code from bits [5:4]
        return 1u;
    }
    *p_is_turn = 0u;
    *p_dir     = (h & DIR_BIT) ? 1u : 0u;               // 1=was reverse, 0=was forward
    // Reconstruct the 14-bit time: high 6 bits from tag_dir[5:0], low 8 bits from data
    *p_param   = (uint16_t)(((uint16_t)(h & 0x3Fu) << 8u) | (uint16_t)d);
    return 1u;
}

// Returns 1 if the stack has no entries, 0 otherwise
uint8_t path_is_empty(void)
{
    return (s_top == 0u) ? 1u : 0u;
}

// Returns the number of entries currently on the stack
uint8_t path_used(void)
{
    return s_top;
}

// Replay the entire path stack in reverse, executing the inverse of each recorded action
// Turns are mirrored (left<->right) and straight moves are driven in the opposite direction.
// Prints each action over UART for debugging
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
            dir ^= 1u;  // Invert direction
            uart_send_string("Pop: TURN ");
            uart_send_string(dir ? "left " : "right ");
            if      (param == 0u) uart_send_string("45");
            else if (param == 1u) uart_send_string("90");
            else if (param == 2u) uart_send_string("135");
            else                  uart_send_string("180");
            uart_send_string("\r\n");
            exec_turn(p_mL, p_mR, dir, (uint8_t)param);
        } else {
            dir ^= 1u;  // Invert direction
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

// Back out of a dead-end, reverse the accumulated forward distance, then undo the
// most recent turn and the straight segment that preceded it so the buggy re-enters
// the junction it came from
void path_recover(DC_motor *p_mL, DC_motor *p_mR, uint16_t fwd_accum_ms)
{
    // Reverse back past the dead-end card to the last junction
    drive_timed(p_mL, p_mR, 1u, fwd_accum_ms, REVERSE_STRAIGHT_POWER);
    if (path_is_empty()) return;

    // Undo the turn that brought the buggy into this corridor
    uint8_t is_turn, dir;
    uint16_t param;
    if (!path_pop(&is_turn, &dir, &param)) return;
    if (!is_turn) return;  // Unexpected, top of stack should be a turn, abort if not
    dir ^= 1u;             // Reverse the turn direction to face back the way we came
    exec_turn(p_mL, p_mR, dir, (uint8_t)param);

    // Drive back along the straight segment before that turn
    if (!path_pop(&is_turn, &dir, &param)) return;
    if (is_turn) return;   // Unexpected, should be a move entry, abort if not
    dir ^= 1u;             // Reverse the original drive direction
    uint8_t pwr = dir ? REVERSE_STRAIGHT_POWER : FWD_POWER;
    drive_timed(p_mL, p_mR, dir, param, pwr);
}

// Color-to-action table: indexed by Colour_t (0=RED ... 6=LIGHT_BLUE).
// Each entry defines how many quarter-squares to reverse, which way to turn, and the angle
static const ColorAction_t ACTION_TABLE[7] = {
    {1, 0, PATH_ANGLE_90},   // RED:        reverse 1/4 square, turn right 90
    {1, 1, PATH_ANGLE_90},   // GREEN:      reverse 1/4 square, turn left 90
    {1, 0, PATH_ANGLE_180},  // BLUE:       reverse 1/4 square, turn right 180
    {2, 0, PATH_ANGLE_90},   // YELLOW:     reverse 2/4 square, turn right 90
    {2, 1, PATH_ANGLE_90},   // PINK:       reverse 2/4 square, turn left 90
    {1, 0, PATH_ANGLE_135},  // ORANGE:     reverse 1/4 square, turn right 135
    {1, 1, PATH_ANGLE_135},  // LIGHT_BLUE: reverse 1/4 square, turn left 135
};

// Look up the action for the detected colour, execute the reverse+turn maneuver,
// and optionally push the two steps onto the path stack for later retracing.
// one_sq_ms is the calibrated duration for one full grid square.
void execute_instruction(Colour_t colour, DC_motor *mL, DC_motor *mR,
                         uint16_t one_sq_ms, uint8_t do_record)
{
    if (colour >= 7u) return;  // Ignore white, black, and unknown
    const ColorAction_t *a = &ACTION_TABLE[colour];

    // Convert rev_mult into milliseconds
    uint16_t rev_ms = (one_sq_ms * a->rev_mult) >> 2;

    drive_timed(mL, mR, 1u, rev_ms, REVERSE_STRAIGHT_POWER); // Reverse to re-centre at the card
    exec_turn(mL, mR, a->is_left, a->angle_code);             // Execute the prescribed turn

    if (do_record) {
        path_push_move(1u, rev_ms);                  // Record the reverse segment (is_reverse=1)
        path_push_turn(a->is_left, a->angle_code);   // Record the turn
    }
}

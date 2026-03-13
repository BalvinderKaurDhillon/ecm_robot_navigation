/*
 * File:   dc_motor.h
 * Description: Header for the DC motor driver. Defines the DC_motor struct,
 *              timing constants, and prototypes for motor init, PWM control,
 *              point turns at multiples of 45 degrees, and reverse arcs.
 * Input: PWM period value; pointers to left/right motor structs.
 * Output: PWM signals on four CCP channels driving two H-bridge motors.
 * Assumptions: Timer 2 and CCP1-CCP4 are available on the PIC18F67K40.
 */

#ifndef _DC_MOTOR_H
#define _DC_MOTOR_H

#include <xc.h>
#include <stdint.h>

#define _XTAL_FREQ 64000000

// TO CHANGE ONCE IDENTIFIED
#define TURN_45_MS  300u
#define ARC_REVERSE_MS  500u   /* tune until chassis clears card cleanly */

typedef struct DC_motor { //definition of DC_motor structure
    char power;         //motor power, out of 100
    char direction;     //motor direction, forward(1), reverse(0)
    char brakemode;		// short or fast decay (brake or coast)
    unsigned int PWMperiod; //base period of PWM cycle
    unsigned char *posDutyHighByte; //PWM duty address for motor +ve side
    unsigned char *negDutyHighByte; //PWM duty address for motor -ve side
} DC_motor;

//function prototypes
void initDCmotorsPWM(unsigned int PWMperiod);
void setMotorPWM(DC_motor *m);
void stop(DC_motor *mL, DC_motor *mR);
void turnLeft(DC_motor *mL, DC_motor *mR);
void turnRight(DC_motor *mL, DC_motor *mR);
void fullSpeedAhead(DC_motor *mL, DC_motor *mR);
void reverseArc(DC_motor *mL, DC_motor *mR, unsigned char power_outer, unsigned char power_inner);
void delay_ms_var(uint16_t ms);
void dc_motor_set_turn_ms(uint16_t turn_45_ms);

// turning functions
void turnRight45(DC_motor *mL, DC_motor *mR);
void turnLeft45(DC_motor *mL, DC_motor *mR);
void turnRight90(DC_motor *mL, DC_motor *mR);
void turnLeft90(DC_motor *mL, DC_motor *mR);
void turnRight135(DC_motor *mL, DC_motor *mR);
void turnLeft135(DC_motor *mL, DC_motor *mR);
void turn180(DC_motor *mL, DC_motor *mR);
void turnLeft180(DC_motor *mL, DC_motor *mR);

// arc functions
void reverseArcRight(DC_motor *mL, DC_motor *mR);
void reverseArcLeft(DC_motor *mL, DC_motor *mR);

/* Timed straight drive at given power (for path retrace/recovery). */
void drive_timed(DC_motor *mL, DC_motor *mR, uint8_t is_reverse, uint16_t ms, uint8_t power);

#endif

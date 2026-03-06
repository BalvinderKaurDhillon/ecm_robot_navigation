#ifndef _DC_MOTOR_H
#define _DC_MOTOR_H

#include <xc.h>
#include <stdint.h>

#define _XTAL_FREQ 64000000

// TO CHANGE ONCE IDENTIFIED
#define TURN_45_MS  300u
#define ARC_REVERSE_MS  500u   /* tune until chassis clears card cleanly */
#define ARC_POWER_HIGH  60u    /* outer wheel power during arc */
#define ARC_POWER_LOW   30u    /* inner wheel power during arc */

/* Parametric power: tune in one place; per-direction turn reduces slip (e.g. right). */
#define TURN_POWER              60u
#define TURN_POWER_LEFT         58u
#define TURN_POWER_RIGHT        60u
#define FWD_LEFT_BIAS           3u
#define FWD_RIGHT_BIAS          0u
#define TURN_RAMP_STEP          10u
#define FWD_POWER               100u
#define REVERSE_STRAIGHT_POWER  60u
#define REVERSE_LEFT_BIAS       5u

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

// arc functions
void reverseArcRight(DC_motor *mL, DC_motor *mR);
void reverseArcLeft(DC_motor *mL, DC_motor *mR);

/* Timed straight drive at given power (for path retrace/recovery). */
void drive_timed(DC_motor *mL, DC_motor *mR, uint8_t is_reverse, uint16_t ms, uint8_t power);

#endif

/*
 * File:   dc_motor.c
 * Description: Implements the DC motor driver for a two-motodrive buggy. Handles PWM setup on four CCP channels, ramped
 *              start/stop to avoid current spikes, point turns at multiples
 *              of 45 degrees using a calibrated time base, and reverse arcs
 *              for backing away from colour cards.
 * Input: Motor struct pointers, turn timing from calibration.
 * Output: PWM duty cycle changes that physically drive the motors.
 * Assumptions: initDCmotorsPWM() is called once at startup before any moves.
 */

#include <xc.h>
#include <stdint.h>
#include "dc_motor.h"
#include "calibration/calibration.h"

static uint16_t s_turn_45_ms = TURN_45_MS;

/* Software millisecond delay using a variable count (since __delay_ms needs a constant). */
void delay_ms_var(uint16_t ms) { while (ms--) { __delay_ms(1); } }

/* Store the calibrated number of milliseconds that equals a 45-degree turn. */
void dc_motor_set_turn_ms(uint16_t ms) { s_turn_45_ms = ms; }


/* Set up Timer 2 and four CCP modules for 10 kHz PWM on the motor pins. */
void initDCmotorsPWM(unsigned int PWMperiod){
    // Clear analog select (default is analog on POR)
    ANSELEbits.ANSELE2 = 0;
    ANSELEbits.ANSELE4 = 0;
    ANSELGbits.ANSELG6 = 0;

    // Set pins as outputs
    TRISEbits.TRISE2 = 0; LATEbits.LATE2 = 0; // PWM-A
    TRISEbits.TRISE4 = 0; LATEbits.LATE4 = 0; // PWM-B
    TRISCbits.TRISC7 = 0; LATCbits.LATC7 = 0; // PWM-C
    TRISGbits.TRISG6 = 0; LATGbits.LATG6 = 0; // PWM-D
    
    // Configure PPS to map CCP modules to pins
    uint8_t gie_save = INTCONbits.GIE;
    INTCONbits.GIE = 0;
    PPSLOCK = 0x55;
    PPSLOCK = 0xAA;
    PPSLOCKbits.PPSLOCKED = 0;

    RE2PPS=0x05; //CCP1 on RE2
    RE4PPS=0x06; //CCP2 on RE4
    RC7PPS=0x07; //CCP3 on RC7
    RG6PPS=0x08; //CCP4 on RG6

    PPSLOCK = 0x55;
    PPSLOCK = 0xAA;
    PPSLOCKbits.PPSLOCKED = 1;
    INTCONbits.GIE = gie_save;

    // timer 2 config
    T2CONbits.CKPS=0b100; // 1:16 prescaler
    T2HLTbits.MODE=0b00000; // Free Running Mode, software gate only
    T2CLKCONbits.CS=0b0001; // Fosc/4

    T2PR=99; // Period reg 10kHz base period (0.0001s*16MHz/16 -1 = 99)
    T2CONbits.ON=1;
    
    //setup CCP modules to output PMW signals
    CCPR1H=0; CCPR2H=0; CCPR3H=0; CCPR4H=0; 
    
    //use tmr2 for all CCP modules used
    CCPTMRS0bits.C1TSEL=0; CCPTMRS0bits.C2TSEL=0;
    CCPTMRS0bits.C3TSEL=0; CCPTMRS0bits.C4TSEL=0;
    
    //configure each CCP
    CCP1CONbits.FMT=1; CCP1CONbits.CCP1MODE=0b1100; CCP1CONbits.EN=1; 
    CCP2CONbits.FMT=1; CCP2CONbits.CCP2MODE=0b1100; CCP2CONbits.EN=1; 
    CCP3CONbits.FMT=1; CCP3CONbits.CCP3MODE=0b1100; CCP3CONbits.EN=1; 
    CCP4CONbits.FMT=1; CCP4CONbits.CCP4MODE=0b1100; CCP4CONbits.EN=1; 
}

/* Write the PWM duty cycle for one motor based on its power, direction, and brake mode. */
void setMotorPWM(DC_motor *m) {
    // (Keep your existing setMotorPWM code here! It is correct.)
    unsigned char posDuty, negDuty; 
    
    if(m->brakemode) {
        posDuty = (unsigned char)(m->PWMperiod - ((unsigned int)(m->power)*(m->PWMperiod))/100);
        negDuty = (unsigned char)m->PWMperiod;
    }
    else {
        posDuty = 0;
        negDuty = (unsigned char)(((unsigned int)(m->power)*(m->PWMperiod))/100);
    }
    
    if (m->direction) {
        *(m->posDutyHighByte)=posDuty;  
        *(m->negDutyHighByte)=negDuty;       
    } else {
        *(m->posDutyHighByte)=negDuty;  
        *(m->negDutyHighByte)=posDuty;
    }
}

/* Gradually ramp both motors to zero power so braking is smooth. */
void stop(DC_motor *mL, DC_motor *mR) {
    unsigned char maxP = (mL->power > mR->power) ? mL->power : mR->power;
    if (maxP == 0) return;
    unsigned char steps = (maxP + 9u) / 10u;
    unsigned char stepL = (mL->power + steps - 1u) / steps;
    unsigned char stepR = (mR->power + steps - 1u) / steps;
    for (unsigned char s = 0u; s < steps; s++) {
        if (mL->power > stepL) mL->power -= stepL; else mL->power = 0;
        if (mR->power > stepR) mR->power -= stepR; else mR->power = 0;
        setMotorPWM(mL);
        setMotorPWM(mR);
        __delay_ms(5);
    }
    mL->power = 0;
    mR->power = 0;
    setMotorPWM(mL);
    setMotorPWM(mR);
}

/* Begin a continuous left turn (caller must stop). Left motor reverses. */
void turnLeft(DC_motor *mL, DC_motor *mR) {
    mL->direction = 0;
    mR->direction = 1;
    for (unsigned char i = 0u; i <= TURN_POWER_LEFT; i += TURN_RAMP_STEP) {
        unsigned char right = (unsigned char)(i + TURN_RIGHT_BIAS);
        mL->power = i;
        mR->power = right;
        setMotorPWM(mL);
        setMotorPWM(mR);
        __delay_ms(5);
    }
}

/* Begin a continuous right turn (caller must stop). Right motor reverses. */
void turnRight(DC_motor *mL, DC_motor *mR) {
    mL->direction = 1;
    mR->direction = 0;
    for (unsigned char i = 0u; i <= TURN_POWER_RIGHT; i += TURN_RAMP_STEP) {
        unsigned char right = (unsigned char)(i + TURN_RIGHT_BIAS);
        mL->power = i;
        mR->power = right;
        setMotorPWM(mL);
        setMotorPWM(mR);
        __delay_ms(5);
    }
}

/* Ramp both motors up to full forward speed with right-wheel bias. */
void fullSpeedAhead(DC_motor *mL, DC_motor *mR) {
    mL->direction = 1;
    mR->direction = 1;
    for (unsigned char i = 0u; i <= FWD_POWER; i += TURN_RAMP_STEP) {
        unsigned char right = (unsigned char)(i + FWD_RIGHT_BIAS);
        mL->power = i;
        mR->power = right;
        setMotorPWM(mL);
        setMotorPWM(mR);
        __delay_ms(5);
    }
}

/* Single ramp-up + hold + ramp-down + settle for any turn angle.
 * Matches exactly the structure used by the calibration tool's turn_test().
 * is_left: 1 = left turn (mL reverse, mR forward), 0 = right.
 * hold_ms: time at peak power; pass N * s_turn_45_ms for an N*45 degree turn. */
static void do_turn(DC_motor *mL, DC_motor *mR, uint8_t is_left, uint16_t hold_ms)
{
    unsigned char pwr = is_left ? TURN_POWER_LEFT : TURN_POWER_RIGHT;
    mL->direction = is_left ? 0u : 1u;
    mR->direction = is_left ? 1u : 0u;

    /* ramp up */
    for (unsigned char i = 0u; i <= pwr; i += TURN_RAMP_STEP) {
        unsigned char right = (unsigned char)(i + TURN_RIGHT_BIAS);
        mL->power = i;
        mR->power = right;
        setMotorPWM(mL);
        setMotorPWM(mR);
        __delay_ms(5);
    }
    mL->power = pwr;
    mR->power = (unsigned char)(pwr + TURN_RIGHT_BIAS);
    setMotorPWM(mL);
    setMotorPWM(mR);

    delay_ms_var(hold_ms);

    /* ramp down (safe against unsigned underflow for any power/step combination) */
    for (unsigned char i = pwr; i >= TURN_RAMP_STEP; i -= TURN_RAMP_STEP) {
        unsigned char right = (unsigned char)(i + TURN_RIGHT_BIAS);
        mL->power = i;
        mR->power = right;
        setMotorPWM(mL);
        setMotorPWM(mR);
        __delay_ms(5);
    }
    mL->power = 0u;
    mR->power = 0u;
    setMotorPWM(mL);
    setMotorPWM(mR);

    /* settle */
    __delay_ms(100);
}

void turnRight45(DC_motor *mL, DC_motor *mR)  { do_turn(mL, mR, 0u, s_turn_45_ms); }
void turnLeft45(DC_motor *mL, DC_motor *mR)   { do_turn(mL, mR, 1u, s_turn_45_ms); }
void turnRight90(DC_motor *mL, DC_motor *mR)  { do_turn(mL, mR, 0u, 2u * s_turn_45_ms); }
void turnLeft90(DC_motor *mL, DC_motor *mR)   { do_turn(mL, mR, 1u, 2u * s_turn_45_ms); }
void turnRight135(DC_motor *mL, DC_motor *mR) { do_turn(mL, mR, 0u, 3u * s_turn_45_ms); }
void turnLeft135(DC_motor *mL, DC_motor *mR)  { do_turn(mL, mR, 1u, 3u * s_turn_45_ms); }
void turn180(DC_motor *mL, DC_motor *mR)      { do_turn(mL, mR, 0u, 4u * s_turn_45_ms); }
void turnLeft180(DC_motor *mL, DC_motor *mR)  { do_turn(mL, mR, 1u, 4u * s_turn_45_ms); }

/* Reverse in a curve to the right (left motor faster) to clear a card. */
void reverseArcRight(DC_motor *mL, DC_motor *mR)    
{
    mL->direction = 0;
    mR->direction = 0;

    mL->power = ARC_POWER_OUTER;
    mR->power = ARC_POWER_INNER;
    setMotorPWM(mL);
    setMotorPWM(mR);

    __delay_ms(ARC_REVERSE_MS);

    mL->power = 0u;
    mR->power = 0u;
    setMotorPWM(mL);
    setMotorPWM(mR);

    __delay_ms(100);
}

/* Reverse in a curve to the left (right motor faster) to clear a card. */
void reverseArcLeft(DC_motor *mL, DC_motor *mR)
{
    mL->direction = 0;
    mR->direction = 0;

    mL->power = ARC_POWER_INNER;
    mR->power = ARC_POWER_OUTER;
    setMotorPWM(mL);
    setMotorPWM(mR);

    __delay_ms(ARC_REVERSE_MS);

    mL->power = 0u;
    mR->power = 0u;
    setMotorPWM(mL);
    setMotorPWM(mR);

    __delay_ms(100);
}

/* Drive straight for a set duration; used during path retrace. */
void drive_timed(DC_motor *mL, DC_motor *mR, uint8_t is_reverse, uint16_t ms, uint8_t power)
{
    mL->direction = is_reverse ? 0 : 1;
    mR->direction = is_reverse ? 0 : 1;
    unsigned char bias = is_reverse ? REVERSE_RIGHT_BIAS : FWD_RIGHT_BIAS;
    /* Ramp up */
    for (unsigned char i = 0u; i <= power; i += TURN_RAMP_STEP) {
        unsigned char right = (unsigned char)(i + bias);
        mL->power = i;
        mR->power = right;
        setMotorPWM(mL);
        setMotorPWM(mR);
        __delay_ms(5);
    }
    delay_ms_var(ms);
    stop(mL, mR);
}

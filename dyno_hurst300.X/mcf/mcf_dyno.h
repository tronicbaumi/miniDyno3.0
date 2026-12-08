/**
 * mcf_dyno.h -- dynamometer profile engine of one motor (this machine is the LOAD machine, coupled to a DUT)
 *
 * Everything is visible / writable over X2Cscope as mcf.motor[0].dyno.*.  The engine runs in the 1 ms tick
 * (MCF_DynoTick, only while cmd.remote = 1 and dyno.enable = 1) and writes cmd.mode, cmd.speedRefRpmRemote and
 * cmd.torqueRefNm.  The angle dependent load is evaluated every control cycle (MCF_DynoFastStep) from a table.
 *
 * Sign conventions (machine = the dyno motor):
 *   speed  [rpm]  + = positive rotation (rising encoder angle in the calibrated direction)
 *   torque [Nm]   machine torque, + = accelerates in the positive direction.  A LOAD on the DUT therefore has the
 *                 sign opposite to the rotation: load models below use "loadNm" (positive = opposes rotation) and the
 *                 machine torque is  -sign(speed) * loadNm.
 *   quadrant      1: w>0, T>0   2: w<0, T>0   3: w<0, T<0   4: w>0, T<0   (of the dyno machine)
 *   DUT shaft torque / power = minus the dyno machine's (steady state, friction of the coupling neglected)
 */
#ifndef MCF_DYNO_H
#define MCF_DYNO_H

#include <stdint.h>

#define MCF_DYNO_ANGLE_N     128u        /* table points per mechanical revolution (power of 2) */
#define MCF_DYNO_HARM        3u          /* harmonics of the angle load                          */

typedef enum
{
    MCF_DYNO_P_IDLE = 0,     /* reference 0                                                          */
    MCF_DYNO_P_CONST,        /* constant reference 'level' (speed [rpm] or machine torque [Nm] per dyno.target) */
    MCF_DYNO_P_TRAP,         /* trapezoid low -> high -> low (speed or machine torque per dyno.target)           */
    MCF_DYNO_P_FAN,          /* load: loadNm = t0 + fanK * (rpm / 1000)^2, torque mode                          */
    MCF_DYNO_P_CONSTLOAD,    /* load: loadNm = level, opposes the rotation, torque mode                          */
    MCF_DYNO_P_ANGLE         /* load: loadNm = t0 + sum amp[h] sin(h (theta + angOffDeg) + ph[h]), torque mode   */
} MCF_DYNO_PROFILE;

enum { MCF_DYNO_FLT_HEARTBEAT = 1u };      /* host heartbeat lost: the motor was stopped (coasts) */

typedef struct
{
    /* ---- commands ---- */
    uint16_t enable;          /* 1: the engine drives the references (needs cmd.remote = 1)                         */
    uint16_t run;             /* 1: profile runs, 0: profile reset, references idle (0)                              */
    uint16_t profile;         /* MCF_DYNO_PROFILE                                                                   */
    uint16_t target;          /* CONST / TRAP: 0 = speed reference [rpm], 1 = machine torque reference [Nm]           */
    uint16_t hb;              /* heartbeat: the host changes it regularly                                           */
    uint16_t hbTimeoutMs;     /* 0 = heartbeat supervision off, else stop (coast) when hb did not change this long */
    uint16_t repeat;          /* TRAP: number of cycles, 0 = forever                                                 */
    uint16_t angleDirty;      /* write 1 after changing the angle load parameters: table is rebuilt                  */

    /* ---- profile parameters ---- */
    float    level;           /* CONST / CONSTLOAD                                                                  */
    float    low, high;       /* TRAP                                                                               */
    float    tDelay, tRise, tHigh, tFall, tLow;     /* TRAP [s]                                                      */
    float    t0;              /* FAN / ANGLE: constant (friction like) part of loadNm [Nm]                           */
    float    fanK;            /* FAN: Nm at 1000 rpm                                                                */
    float    amp1, amp2, amp3;                        /* ANGLE: amplitudes of the 1st ... 3rd harmonic [Nm]        */
    float    ph1, ph2, ph3;                           /* ANGLE: their phases [rad]                                 */
    float    angOffDeg;       /* ANGLE: mechanical angle offset [deg]                                                */
    float    blendRpm;        /* load models: the sign of the speed fades in over +-blendRpm (standstill: no chatter) */
    float    loadMaxNm;       /* load models: |loadNm| limit                                                          */
    float    speedLimitRpm;   /* torque mode: torque fades out above this speed in the direction of the torque (0 = off) */
    float    idTestA;         /* controller auto tuning: step added to the d current reference while running [A]     */

    /* ---- outputs / monitor ---- */
    uint16_t phase;           /* TRAP: 0 delay, 1 rise, 2 high, 3 fall, 4 low, 5 done                               */
    uint16_t cycles;          /* TRAP: cycles finished                                                              */
    uint16_t quadrant;        /* 1 ... 4 of the dyno machine, 0 below the dead band                                  */
    uint16_t fault;           /* MCF_DYNO_FLT_*                                                                     */
    uint16_t regenLimited;    /* 1: braking torque is currently suppressed by the bus voltage                        */
    float    refOut;          /* reference written (speed [rpm] or machine torque [Nm])                               */
    float    speedRpm;        /* measured speed [rpm]                                                                */
    float    torqueNm;        /* dyno machine torque (filtered) [Nm]                                                 */
    float    powerW;          /* dyno machine air-gap power (filtered) [W], < 0: the dyno absorbs power from the DUT */
    float    dutTorqueNm;     /* torque the DUT delivers = -torqueNm [Nm]                                            */
    float    dutPowerW;       /* mechanical power the DUT delivers [W] = -powerW                                      */
    float    elecPowerW;      /* electrical power of the dyno inverter [W]                                           */
    float    tProfile;        /* seconds since the profile started                                                   */

    struct
    {
        float    phaseT;
        float    tbl[MCF_DYNO_ANGLE_N];   /* loadNm over the mechanical angle                                      */
        float    angScale;                /* table index per encoder count                                         */
        float    loadNow;                 /* load torque from the table at the present angle [Nm] */
        float    invBlend;
        uint32_t ms;                      /* profile time [ms]                                                     */
        uint16_t hbPrev, hbMs, idx;       /* idx: next table entry to compute                                      */
    } x;
} MCF_DYNO;

#endif /* MCF_DYNO_H */

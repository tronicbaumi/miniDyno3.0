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

typedef enum
{
    MCF_DYNO_P_IDLE = 0,     /* reference 0                                                          */
    MCF_DYNO_P_CONST,        /* constant reference 'level' (speed [rpm] or machine torque [Nm] per dyno.target) */
    MCF_DYNO_P_TRAP,         /* trapezoid low -> high -> low (speed or machine torque per dyno.target)           */
    MCF_DYNO_P_FAN,          /* load: loadNm = t0 + fanK * (rpm / 1000)^2, torque mode                          */
    MCF_DYNO_P_CONSTLOAD,    /* load: loadNm = level, opposes the rotation, torque mode                          */
    MCF_DYNO_P_ANGLE,        /* load: loadNm = angTbl over the mechanical angle (linear interpolation), torque mode
                                with drive = 1: that torque drives (machine torque = +loadNm, no sign of the rotation) */
    MCF_DYNO_P_CURVE         /* drive: torque-speed curve T = level * (1 - n / noLoadRpm), n = speed in the direction of
                                level, T between 0 and level (full torque at standstill, 0 at the no-load speed)     */
} MCF_DYNO_PROFILE;

enum { MCF_DYNO_FLT_HEARTBEAT = 1u };      /* host heartbeat lost: the motor was stopped (coasts) */

/* activation gate of a started profile in torque control (dyno.gate):
 *   OFF     not started (or no dyno profile): nothing gated
 *   WAIT    started, |speed| below activeRpm: ALL SIX TRANSISTORS OFF, the profile time is held, the encoder measures
 *   ACTIVE  energised: the torque reference ramps from 0 over activeRampS after every activation
 * activeRpm = 0 or a speed profile: ACTIVE right at the start (the ramp still applies to torque).  On at |speed| >=
 * activeRpm for MCF_DYNO_GATE_ON_MS, off below MCF_DYNO_GATE_OFF_RATIO * activeRpm for MCF_DYNO_GATE_OFF_MS. */
typedef enum { MCF_DYNO_GATE_OFF = 0, MCF_DYNO_GATE_WAIT, MCF_DYNO_GATE_ACTIVE } MCF_DYNO_GATE;
#define MCF_DYNO_GATE_ON_MS      20u
#define MCF_DYNO_GATE_OFF_MS     200u
#define MCF_DYNO_GATE_OFF_RATIO  0.8f

typedef struct
{
    /* ---- commands ---- */
    uint16_t enable;          /* 1: the engine drives the references (needs cmd.remote = 1)                         */
    uint16_t run;             /* 1: profile runs, 0: profile reset, references idle (0)                              */
    uint16_t profile;         /* MCF_DYNO_PROFILE                                                                   */
    uint16_t target;          /* CONST / TRAP: 0 = speed reference [rpm], 1 = machine torque reference [Nm]           */
    uint16_t hb;              /* heartbeat: the host changes it regularly (supervised in remote mode, also without enable) */
    uint16_t hbTimeoutMs;     /* 0 = heartbeat supervision off, else stop (coast) when hb did not change this long */
    uint16_t repeat;          /* TRAP: number of cycles, 0 = forever                                                 */
    uint16_t angleDirty;      /* write 1 after writing angTbl / loadMaxNm: the table in use is taken over from angTbl */

    /* ---- profile parameters ---- */
    float    level;           /* CONST / CONSTLOAD                                                                  */
    float    low, high;       /* TRAP                                                                               */
    float    tDelay, tRise, tHigh, tFall, tLow;     /* TRAP [s]                                                      */
    float    t0;              /* FAN: constant (friction like) part of loadNm [Nm]                                   */
    float    fanK;            /* FAN: Nm at 1000 rpm                                                                */
    float    angTbl[MCF_DYNO_ANGLE_N];  /* ANGLE: loadNm [Nm] at the mechanical angle i * 360 / MCF_DYNO_ANGLE_N deg,
                                           i.e. at the encoder count i * cpr / MCF_DYNO_ANGLE_N (0 = electrical zero of
                                           the alignment).  Written by the host (CSV profile resampled), then angleDirty = 1;
                                           the running table is replaced in one tick (no half written table is used) */
    float    blendRpm;      /* load models: the sign of the speed fades in over +-blendRpm (standstill: no chatter) */
    float    loadMaxNm;       /* load models: |loadNm| limit                                                          */
    float    speedLimitRpm;   /* torque mode: torque fades out above this speed in the direction of the torque (0 = off) */
    float    idTestA;         /* controller auto tuning: step added to the d current reference while running [A]     */
    float    activeRpm;       /* torque control: transistors off below this |speed| [rpm] (DUT not turning), 0 = off   */
    float    activeRampS;     /* torque reference ramp from 0 at every activation [s], 0 = none                       */
    uint16_t drive;           /* 1 = motor operation: the angle profile drives instead of loading                    */
    float    noLoadRpm;       /* CURVE: speed at which the torque reaches 0 [rpm], <= 0 = constant torque level        */

    /* ---- outputs / monitor ---- */
    uint16_t phase;           /* TRAP: 0 delay, 1 rise, 2 high, 3 fall, 4 low, 5 done                               */
    uint16_t cycles;          /* TRAP: cycles finished                                                              */
    uint16_t quadrant;        /* 1 ... 4 of the dyno machine, 0 below the dead band                                  */
    uint16_t fault;           /* MCF_DYNO_FLT_*                                                                     */
    uint16_t regenLimited;    /* 1: braking torque is currently suppressed by the bus voltage                        */
    uint16_t gate;            /* MCF_DYNO_GATE                                                                       */
    float    rampFrac;        /* activation ramp 0 ... 1 (torque reference factor)                                    */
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
        float    tbl[MCF_DYNO_ANGLE_N];   /* table in use: angTbl clamped to +-loadMaxNm                           */
        float    angScale;                /* table index per encoder count                                         */
        float    loadNow;                 /* load torque from the table at the present angle [Nm] */
        float    invBlend;
        uint32_t ms;                      /* profile time [ms]                                                     */
        uint16_t hbPrev, hbMs;
        uint16_t gateMs;                  /* activation gate: ms the on / off condition has held                   */
        float    rampT;                   /* time since the activation [s]                                         */
    } x;
} MCF_DYNO;

#endif /* MCF_DYNO_H */

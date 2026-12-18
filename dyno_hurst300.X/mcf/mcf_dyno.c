/**
 * mcf_dyno.c -- dynamometer profile engine (see mcf_dyno.h for the conventions)
 */
#include "mcf_motor.h"

#define DYNO_DT   0.001f          /* MCF_DynoTick period [s] */

static inline float fabsf_(float x) { return __builtin_fabsf(x); }
static inline float clampf_(float x, float lo, float hi) { return (x < lo) ? lo : ((x > hi) ? hi : x); }

float MCF_DynoSpeedFade(const MCF_DYNO *d, float torque, float rpm)
{
    if (d->speedLimitRpm <= 0.0f) return torque;
    const float over = ((torque > 0.0f) ? rpm : -rpm) - d->speedLimitRpm;   /* > 0: over the limit in the direction of the torque */
    if (over > 0.0f) torque *= clampf_(1.0f - over * (1.0f / 100.0f), 0.0f, 1.0f);
    return torque;
}

void MCF_DynoInit(MCF_MOTOR *m)
{
    MCF_DYNO *d = &m->dyno;
    d->profile       = MCF_DYNO_P_IDLE;
    d->tRise = d->tFall = d->tHigh = d->tLow = 1.0f;
    d->blendRpm      = 100.0f;
    d->loadMaxNm     = m->cfg->iqMax * m->cfg->torqueFlux;
    d->speedLimitRpm = m->cfg->speedMaxRpm;
    d->x.invBlend    = 1.0f / d->blendRpm;
    d->angleDirty    = 1u;
    d->activeRpm     = 0.0f;                 /* no activation gate unless the host sets one */
    d->activeRampS   = 1.0f;
    d->drive         = 0u;
    d->noLoadRpm     = 0.0f;
}

/* the profile runs in torque control (load models always, CONST / TRAP per dyno.target) */
static bool DynoTorqueMode(const MCF_DYNO *d)
{
    return (d->profile == MCF_DYNO_P_FAN) || (d->profile == MCF_DYNO_P_CONSTLOAD) || (d->profile == MCF_DYNO_P_ANGLE)
        || (d->profile == MCF_DYNO_P_CURVE) || (d->target != 0u);
}

/* ---- 1 ms, remote mode: activation gate (see MCF_DYNO_GATE) and the activation ramp; returns: the motor may run ---- */
bool MCF_DynoGate(MCF_MOTOR *m)
{
    MCF_DYNO *d = &m->dyno;
    const bool started = (d->enable != 0u) && (d->run != 0u) && (m->cmd.runRemote != 0u);
    if (!started)
    {
        d->gate = MCF_DYNO_GATE_OFF;
        d->x.gateMs = 0u;
        d->x.rampT = 0.0f;
        d->rampFrac = 0.0f;
        /* plain motor operation (engine off): cmd.runRemote alone decides.  An enabled profile that does not run
         * never energises the machine - whatever order the host writes enable / runRemote / run in at START / STOP */
        return (d->enable == 0u);
    }
#if MCF_QEI_BUILD
    const float rpm = fabsf_(m->qei.rpm);              /* measured also while the transistors are off */
#else
    const float rpm = fabsf_(m->ctl.omegaEst * m->cfg->rpmPerRadEl);
#endif
    if (!DynoTorqueMode(d) || (d->activeRpm <= 0.0f))
    {
        if (d->gate != MCF_DYNO_GATE_ACTIVE) { d->gate = MCF_DYNO_GATE_ACTIVE; d->x.rampT = 0.0f; }   /* START activates */
        d->x.gateMs = 0u;
    }
    else if (d->gate != MCF_DYNO_GATE_ACTIVE)          /* waiting for the DUT */
    {
        d->gate = MCF_DYNO_GATE_WAIT;
        if (rpm < d->activeRpm)                          d->x.gateMs = 0u;
        else if (++d->x.gateMs >= MCF_DYNO_GATE_ON_MS) { d->gate = MCF_DYNO_GATE_ACTIVE; d->x.gateMs = 0u; d->x.rampT = 0.0f; }
    }
    else                                               /* active: off again when the DUT slows down */
    {
        if (rpm >= MCF_DYNO_GATE_OFF_RATIO * d->activeRpm) d->x.gateMs = 0u;
        else if (++d->x.gateMs >= MCF_DYNO_GATE_OFF_MS)  { d->gate = MCF_DYNO_GATE_WAIT; d->x.gateMs = 0u; }
    }
    if (d->gate == MCF_DYNO_GATE_ACTIVE)
    {
        if (d->x.rampT < 1.0e6f) d->x.rampT += DYNO_DT;
        d->rampFrac = (d->activeRampS > 0.0f) ? clampf_(d->x.rampT / d->activeRampS, 0.0f, 1.0f) : 1.0f;
        return true;
    }
    d->rampFrac = 0.0f;
    return false;
}

/* ---- trapezoid: delay at low, then rise, high, fall, low (repeat) ---- */
static float PhaseLen(const MCF_DYNO *d, uint16_t p)
{
    switch (p)
    {
    case 0:  return d->tDelay;
    case 1:  return d->tRise;
    case 2:  return d->tHigh;
    case 3:  return d->tFall;
    default: return d->tLow;
    }
}

static float TrapStep(MCF_DYNO *d)
{
    d->x.phaseT += DYNO_DT;
    for (uint16_t guard = 0u; (guard < 8u) && (d->phase < 5u); guard++)
    {
        const float len = PhaseLen(d, d->phase);
        if (d->x.phaseT < len) break;
        /* normally the fraction of the last tick is carried over; a time shortened live below the time already spent
         * in the phase ends the phase now and the next one starts from its beginning (no phase / ramp is skipped) */
        d->x.phaseT = ((d->x.phaseT - len) > DYNO_DT) ? 0.0f : (d->x.phaseT - len);
        if (d->phase < 4u)
        {
            d->phase++;
        }
        else
        {
            d->cycles++;
            d->phase = ((d->repeat != 0u) && (d->cycles >= d->repeat)) ? 5u : 1u;
        }
    }
    if (d->phase >= 5u) return d->low;
    const float span = d->high - d->low;
    switch (d->phase)
    {
    case 1:  return d->low  + span * (d->x.phaseT / d->tRise);
    case 2:  return d->high;
    case 3:  return d->high - span * (d->x.phaseT / d->tFall);
    default: return d->low;
    }
}

/* ---- angle load table: the host writes angTbl (a CSV profile resampled to MCF_DYNO_ANGLE_N points) and sets
 * angleDirty; the table in use is replaced here in one tick, clamped to +-loadMaxNm (NaN -> 0).  The control cycle
 * holds its last current for this one tick (MCF_DynoFastStep, angleDirty) and never sees a half written table.
 * Every 1 ms, also while the engine is off: the host sees angleDirty go back to 0 right away. ---- */
void MCF_DynoAngleTable(MCF_MOTOR *m)
{
    MCF_DYNO *d = &m->dyno;
#if MCF_QEI_BUILD
    if (m->qei.cpr != 0u) d->x.angScale = (float)MCF_DYNO_ANGLE_N / (float)m->qei.cpr;
#endif
    if (d->angleDirty == 0u) return;
    const float lim = fabsf_(d->loadMaxNm);
    for (uint16_t i = 0u; i < MCF_DYNO_ANGLE_N; i++)
    {
        const float v = d->angTbl[i];
        d->x.tbl[i] = (v == v) ? clampf_(v, -lim, lim) : 0.0f;
    }
    d->angleDirty = 0u;
}

/* ---- every control cycle: angle dependent load from the table ---- */
float MCF_DynoFastStep(MCF_MOTOR *m, float iqNow)
{
#if MCF_QEI_BUILD
    MCF_DYNO *d = &m->dyno;
    if ((d->enable == 0u) || (d->run == 0u) || (d->profile != MCF_DYNO_P_ANGLE) || (d->angleDirty != 0u)) return iqNow;
    const float f = (float)m->qei.pos * d->x.angScale;
    const uint32_t k = (uint32_t)f;
    const float fr = f - (float)k;
    const uint32_t i = k & (MCF_DYNO_ANGLE_N - 1u), j = (i + 1u) & (MCF_DYNO_ANGLE_N - 1u);
    const float load = d->x.tbl[i] + fr * (d->x.tbl[j] - d->x.tbl[i]);
    const float rpm  = m->ctl.omegaEst * m->cfg->rpmPerRadEl;
    const float s    = clampf_(rpm * d->x.invBlend, -1.0f, 1.0f);
    const float drv  = (d->drive != 0u) ? load : (-s * load);                /* drive torque, or a load against the rotation */
    const float T    = MCF_DynoSpeedFade(d, drv * d->rampFrac, rpm);        /* activation ramp */
    d->x.loadNow = load;
    m->ctl.torqueCmdNm = T;
    return T / m->cfg->torqueFlux;
#else
    (void)m;
    return iqNow;
#endif
}

/* ---- 1 ms, remote mode (dyno profiles and plain motor operation): host heartbeat ---- */
void MCF_DynoHeartbeat(MCF_MOTOR *m)
{
    MCF_DYNO *d = &m->dyno;
    /* the host must change dyno.hb within hbTimeoutMs, else the motor is stopped (coasts) */
    if (d->hbTimeoutMs == 0u)
    {
        d->x.hbPrev = d->hb;
        d->x.hbMs   = 0u;
    }
    else if (d->hb != d->x.hbPrev)
    {
        d->x.hbPrev = d->hb;
        d->x.hbMs   = 0u;
    }
    else if (d->x.hbMs < 0xFFFFu)
    {
        if (++d->x.hbMs >= d->hbTimeoutMs) d->fault |= MCF_DYNO_FLT_HEARTBEAT;
    }
    if ((d->fault & MCF_DYNO_FLT_HEARTBEAT) != 0u)
    {
        m->cmd.runRemote = 0u;
        d->run = 0u;
    }
}

/* ---- 1 ms: profile -> references ---- */
void MCF_DynoTick(MCF_MOTOR *m)
{
    MCF_DYNO *d = &m->dyno;
    const MCF_MOTOR_CFG *c = m->cfg;

    if (d->blendRpm < 1.0f) d->blendRpm = 1.0f;
    d->x.invBlend = 1.0f / d->blendRpm;

    if (d->run == 0u)                              /* idle: reference 0, profile restarts at the next run */
    {
        d->idTestA = 0.0f;                         /* a stop or heartbeat loss also removes the test current */
        d->phase = 0u;  d->cycles = 0u;  d->x.phaseT = 0.0f;  d->x.ms = 0u;  d->tProfile = 0.0f;
    }
    else if (d->gate == MCF_DYNO_GATE_ACTIVE)      /* the profile time is held while the activation gate waits */
    {
        d->x.ms++;
        d->tProfile = (float)d->x.ms * 0.001f;
    }
    const bool active = (d->gate == MCF_DYNO_GATE_ACTIVE);

#if MCF_QEI_BUILD
    const float rpm = m->qei.rpm;                  /* valid also while the transistors are off */
    (void)c;
#else
    const float rpm = m->ctl.omegaEst * c->rpmPerRadEl;
#endif
    const float s   = clampf_(rpm * d->x.invBlend, -1.0f, 1.0f);   /* soft sign of the rotation */
    float ref = 0.0f;
    const uint16_t torqueMode = DynoTorqueMode(d) ? 1u : 0u;

    if (d->run != 0u)
    {
        float load;
        switch (d->profile)
        {
        case MCF_DYNO_P_CONST:
            ref = d->level;
            break;
        case MCF_DYNO_P_TRAP:
            ref = active ? TrapStep(d) : d->low;   /* held while waiting for the DUT */
            break;
        case MCF_DYNO_P_FAN:
            load = clampf_(d->t0 + d->fanK * (rpm * 0.001f) * (rpm * 0.001f), -d->loadMaxNm, d->loadMaxNm);
            ref  = -s * load;
            break;
        case MCF_DYNO_P_CONSTLOAD:
            load = clampf_(d->level, -d->loadMaxNm, d->loadMaxNm);
            ref  = -s * load;
            break;
        case MCF_DYNO_P_ANGLE:                     /* the control cycle (MCF_DynoFastStep) uses the table directly */
            ref = (d->drive != 0u) ? d->x.loadNow : (-s * d->x.loadNow);
            break;
        case MCF_DYNO_P_CURVE:
        {
            /* drive characteristic: full torque at standstill, falling linearly to 0 at the no-load speed */
            const float nDir = (d->level >= 0.0f) ? rpm : -rpm;          /* speed in the direction of the torque */
            const float frac = (d->noLoadRpm > 0.0f) ? clampf_(1.0f - nDir / d->noLoadRpm, 0.0f, 1.0f) : 1.0f;
            ref = d->level * frac;
            break;
        }
        default:
            break;
        }
    }

    if (torqueMode != 0u) ref *= d->rampFrac;      /* activation ramp (0 while the gate waits) */
    d->refOut = ref;
    m->cmd.mode = torqueMode;
    if (torqueMode != 0u)
    {
        m->cmd.torqueRefNm = ref;
        m->cmd.speedRefRpmRemote = 0.0f;
    }
    else
    {
        m->cmd.speedRefRpmRemote = ref;
    }
}

/* ---- 1 ms (also without dyno.enable): quadrant, torque and power numbers ---- */
void MCF_DynoMonitor(MCF_MOTOR *m)
{
    MCF_DYNO *d = &m->dyno;
    const bool running = (m->sys.state == MCF_ST_RUNNING);
#if MCF_QEI_BUILD
    d->speedRpm = m->qei.rpm;
#else
    d->speedRpm = m->ctl.omegaEst * m->cfg->rpmPerRadEl;
#endif
    d->torqueNm    = m->pwr.torque;
    d->powerW      = m->pwr.pMech;
    d->dutTorqueNm = -m->pwr.torque;
    d->dutPowerW   = -m->pwr.pMech;
    d->elecPowerW  = m->pwr.pElec;
    if (running && (fabsf_(d->speedRpm) > 20.0f) && (fabsf_(d->torqueNm) > 0.002f))
        d->quadrant = (d->speedRpm > 0.0f) ? ((d->torqueNm > 0.0f) ? 1u : 4u) : ((d->torqueNm > 0.0f) ? 2u : 3u);
    else
        d->quadrant = 0u;
    d->regenLimited = (m->sys.regenBlock && running && ((d->speedRpm * m->ctl.torqueCmdNm) < 0.0f)) ? 1u : 0u;
}

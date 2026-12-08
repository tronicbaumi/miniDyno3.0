/**
 * mcf_dyno.c -- dynamometer profile engine (see mcf_dyno.h for the conventions)
 */
#include <math.h>
#include "mcf_motor.h"

#define DYNO_DT   0.001f          /* MCF_DynoTick period [s] */
#define DYNO_TWO_PI 6.2831853f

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
        d->x.phaseT -= len;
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

/* ---- angle load table: 16 entries per tick while angleDirty ---- */
static void AngleTableStep(MCF_MOTOR *m)
{
    MCF_DYNO *d = &m->dyno;
#if MCF_QEI_BUILD
    if (m->qei.cpr != 0u) d->x.angScale = (float)MCF_DYNO_ANGLE_N / (float)m->qei.cpr;
#endif
    if (d->angleDirty == 0u) return;
    uint16_t i = d->x.idx;
    const uint16_t end = (uint16_t)(i + 16u);
    const float off = d->angOffDeg * (DYNO_TWO_PI / 360.0f);
    const float amp[MCF_DYNO_HARM] = { d->amp1, d->amp2, d->amp3 };
    const float ph[MCF_DYNO_HARM]  = { d->ph1,  d->ph2,  d->ph3 };
    for (; i < end; i++)
    {
        const float a = (float)i * (DYNO_TWO_PI / (float)MCF_DYNO_ANGLE_N) + off;
        float v = d->t0;
        for (uint16_t h = 0u; h < MCF_DYNO_HARM; h++)
            v += amp[h] * sinf((float)(h + 1u) * a + ph[h]);
        d->x.tbl[i] = clampf_(v, -d->loadMaxNm, d->loadMaxNm);
    }
    if (end >= MCF_DYNO_ANGLE_N) { d->x.idx = 0u; d->angleDirty = 0u; }
    else                         { d->x.idx = end; }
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
    const float T    = MCF_DynoSpeedFade(d, -s * load, rpm);
    d->x.loadNow = load;
    m->ctl.torqueCmdNm = T;
    return T / m->cfg->torqueFlux;
#else
    (void)m;
    return iqNow;
#endif
}

/* ---- 1 ms: profile -> references, heartbeat ---- */
void MCF_DynoTick(MCF_MOTOR *m)
{
    MCF_DYNO *d = &m->dyno;
    const MCF_MOTOR_CFG *c = m->cfg;

    /* heartbeat: the host must change dyno.hb within hbTimeoutMs, else the motor is stopped (coasts) */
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

    if (d->blendRpm < 1.0f) d->blendRpm = 1.0f;
    d->x.invBlend = 1.0f / d->blendRpm;
    AngleTableStep(m);

    if (d->run == 0u)                              /* idle: reference 0, profile restarts at the next run */
    {
        d->idTestA = 0.0f;                         /* a stop or heartbeat loss also removes the test current */
        d->phase = 0u;  d->cycles = 0u;  d->x.phaseT = 0.0f;  d->x.ms = 0u;  d->tProfile = 0.0f;
    }
    else
    {
        d->x.ms++;
        d->tProfile = (float)d->x.ms * 0.001f;
    }

    const float rpm = m->ctl.omegaEst * c->rpmPerRadEl;
    const float s   = clampf_(rpm * d->x.invBlend, -1.0f, 1.0f);   /* soft sign of the rotation */
    float ref = 0.0f;
    uint16_t torqueMode = (d->target != 0u) ? 1u : 0u;

    if (d->run != 0u)
    {
        float load;
        switch (d->profile)
        {
        case MCF_DYNO_P_CONST:
            ref = d->level;
            break;
        case MCF_DYNO_P_TRAP:
            ref = TrapStep(d);
            break;
        case MCF_DYNO_P_FAN:
            torqueMode = 1u;
            load = clampf_(d->t0 + d->fanK * (rpm * 0.001f) * (rpm * 0.001f), -d->loadMaxNm, d->loadMaxNm);
            ref  = -s * load;
            break;
        case MCF_DYNO_P_CONSTLOAD:
            torqueMode = 1u;
            load = clampf_(d->level, -d->loadMaxNm, d->loadMaxNm);
            ref  = -s * load;
            break;
        case MCF_DYNO_P_ANGLE:
            torqueMode = 1u;
            ref = -s * d->x.loadNow;               /* the control cycle (MCF_DynoFastStep) uses the table directly */
            break;
        default:
            break;
        }
    }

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

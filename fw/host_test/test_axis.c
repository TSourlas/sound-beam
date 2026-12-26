/*
 * Host test for fw/common/motion/beam_axis: the sign of the mechanical angle.
 *
 * The plant is a three-phase motor with an encoder, written from the physics and independent of the
 * firmware's sign rules:
 *   phi      true joint angle in the aiming frame (pan: + = head turns left, tilt: + = looks up)
 *   encoder  raw = wrap(k * phi + off), k = +1 or -1 (-1: the sensor reads its magnet from behind)
 *   rotor    electrical angle = w * 11 * phi + ce, w = +1 or -1 (order of the three motor leads)
 *   drive    the three PWM duties -> phase voltages -> Clarke -> the voltage component 90 deg ahead
 *            of the rotor's electrical angle makes torque towards a growing electrical angle
 * The firmware side is exactly what the 5 kHz interrupt runs (beam_axis_step) and what the two
 * calibrations run (beam_foc_calibrate on open-loop steps, beam_axis_sign_from_move on a hand move).
 * All four combinations of k and w must end with the joint where the aiming frame says.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "beam_axis.h"

static int fails;
static void check(const char *what, double v, double lim)
{
    int ok = v <= lim;
    printf("  %-62s %10.4f (limit %.4f) %s\n", what, v, lim, ok ? "ok" : "FAIL");
    if (!ok) fails++;
}

#define D BEAM_DEG
#define PP 11
#define VBUS 20.0f
static const float DT = 1.0f / 5000.0f;

typedef struct {
    int k, w;            /* encoder sense, lead order */
    float off, ce;       /* encoder offset, electrical offset (rad) */
    float phi, om;       /* joint angle (rad), speed (rad/s) */
    float visc;          /* viscous friction (N m s/rad) */
} plant_t;

static float wrapf(float a) { return atan2f(sinf(a), cosf(a)); }

static float plant_enc(const plant_t *p)
{
    const float q = 6.2831853f / 32768.0f;                 /* TLE5012B: 15 bit */
    return wrapf(roundf((float)p->k * p->phi / q) * q + p->off);
}

/* GM3506-like: R 10 ohm, Kt = Ke = 0.1 N m/A, J 2e-4 kg m^2, cogging 0.004 N m at 24 per turn,
 * Coulomb friction 0.003 N m (the values of test_motion.c) */
static void plant_step(plant_t *p, const float duty[3])
{
    const float R = 10, Kt = 0.1f, J = 2e-4f;
    const float m = (duty[0] + duty[1] + duty[2]) / 3.0f;
    const float va = (duty[0] - m) * VBUS, vb = (duty[1] - m) * VBUS, vc = (duty[2] - m) * VBUS;
    const float al = (2.0f / 3.0f) * (va - 0.5f * vb - 0.5f * vc), be = (2.0f / 3.0f) * 0.8660254f * (vb - vc);
    const float th = (float)p->w * PP * p->phi + p->ce;    /* rotor electrical angle */
    const float vq = -al * sinf(th) + be * cosf(th);       /* voltage 90 deg ahead of the rotor */
    const float iq = (vq - Kt * (float)p->w * p->om) / R;  /* back-EMF in the electrical direction */
    const float tq = (float)p->w * Kt * iq - p->visc * p->om - 0.004f * sinf(24 * p->phi) -
                     0.003f * (p->om > 0 ? 1.0f : (p->om < 0 ? -1.0f : 0.0f));
    p->om += tq / J * DT;
    p->phi += p->om * DT;
}

/* motors_calibrate_axis() of fw/rp2350/src/motors.c on the plant (same vector, steps and order;
 * 120 ms per step there, 400 ms here because the model has less friction than a real gimbal) */
static int elec_cal_opt(plant_t *p, beam_foc_cfg_t *foc, bool prealign)
{
    enum { STEPS = 24 };
    float elec[2 * STEPS], mech[2 * STEPS];
    int n = 0;
    const float visc = p->visc;
    p->visc = 0.01f;                                       /* lets the open-loop steps settle in 0.4 s */
    if (prealign) {                                        /* 90 deg, then 0 deg, 250 ms each */
        float d[3];
        beam_foc_svpwm(0.0f, 1.5f, 3.14159265f / 2.0f, VBUS, d);
        for (int s = 0; s < 1250; s++) plant_step(p, d);
        beam_foc_svpwm(0.0f, 1.5f, 0.0f, VBUS, d);
        for (int s = 0; s < 1250; s++) plant_step(p, d);
    }
    for (int dir = 0; dir < 2; dir++)
        for (int i = 0; i < STEPS; i++) {
            const int k = dir ? STEPS - 1 - i : i;
            const float e = (float)k * (3.14159265f / 6.0f);
            float d[3];
            beam_foc_svpwm(0.0f, 1.5f, e, VBUS, d);
            for (int s = 0; s < 2000; s++) plant_step(p, d);
            elec[n] = e;
            mech[n] = plant_enc(p);
            n++;
        }
    p->visc = visc;
    return beam_foc_calibrate(elec, mech, n, PP, foc);
}

static int elec_cal(plant_t *p, beam_foc_cfg_t *foc) { return elec_cal_opt(p, foc, true); }

/* Closed loop to `goal` for `secs`. legacy = the mapping before 2026-12-05 (axis angle = raw - zero,
 * Vq = controller output). Returns the largest |trajectory - true joint angle| (rad). */
static float run_loop(plant_t *p, const beam_axis_cal_t *cal, beam_traj_t *t, beam_axis_ctl_t *c, float goal,
                      float secs, bool legacy)
{
    float worst = 0;
    for (int i = 0; i < (int)(secs / DT); i++) {
        float d[3], vq;
        bool settled;
        const float enc = plant_enc(p);
        if (legacy) {
            beam_traj_step(t, goal, DT);
            float u = beam_axis_ctl_step(c, t, wrapf(enc - cal->mech_zero), DT);
            if (c->stalled) u = 0;
            beam_foc_svpwm(u, 0.0f, beam_foc_elec_angle(&cal->foc, enc), VBUS, d);
        } else {
            beam_axis_step(cal, t, c, goal, enc, VBUS, DT, d, &settled, &vq);
        }
        plant_step(p, d);
        const float e = fabsf(t->p - p->phi);
        if (e > worst) worst = e;
    }
    return worst;
}

static void axis_case(int k, int w)
{
    char what[112];
    plant_t p = {k, w, 2.1f, 0.7f, 0.2f, 0, 2e-4f};        /* starts 11.5 deg off straight ahead */
    beam_axis_cal_t cal = {{PP, 1, 0}, 0, BEAM_TILT_MECH_SIGN_DEFAULT, false, false, 0};

    /* 1. electrical alignment */
    const int rc = elec_cal(&p, &cal.foc);
    cal.calibrated = rc == 0;
    snprintf(what, sizeof what, "k %+d w %+d: electrical calibration rc", k, w);
    check(what, abs(rc), 0);
    snprintf(what, sizeof what, "k %+d w %+d: foc.dir is k*w (|difference|)", k, w);
    check(what, abs(cal.foc.dir - k * w), 0);

    /* 2. aim calibration by hand: straight ahead and level, then 25 deg towards positive */
    p.phi = 0;
    p.om = 0;
    const float enc0 = plant_enc(&p);
    p.phi = 25 * D;
    int sign = 0;
    const int rs = beam_axis_sign_from_move(enc0, plant_enc(&p), &sign);
    snprintf(what, sizeof what, "k %+d w %+d: hand move accepted", k, w);
    check(what, abs(rs), 0);
    snprintf(what, sizeof what, "k %+d w %+d: mech_sign is k (|difference|)", k, w);
    check(what, abs(sign - k), 0);
    cal.mech_zero = enc0;
    cal.mech_sign = (int8_t)sign;
    cal.mech_calibrated = true;
    snprintf(what, sizeof what, "k %+d w %+d: axis angle at the 25 deg pose (deg error)", k, w);
    check(what, fabsf(beam_axis_pos(&cal, plant_enc(&p)) / D - 25.0f), 0.02);

    /* 3. closed loop: the head goes where the aiming frame says and stays in its limits */
    beam_traj_t t;
    beam_axis_ctl_t c;
    beam_axis_ctl_init(&c);
    beam_traj_init(&t, beam_axis_pos(&cal, plant_enc(&p)), 60 * D, 150 * D, 1500 * D, BEAM_TILT_MIN_DEG * D,
                   BEAM_TILT_MAX_DEG * D);
    float e = run_loop(&p, &cal, &t, &c, 0, 2.0f, false);  /* the "back to straight ahead" check move */
    snprintf(what, sizeof what, "k %+d w %+d: back to zero, following error (deg)", k, w);
    check(what, e / D, 0.5);
    snprintf(what, sizeof what, "k %+d w %+d: back to zero, joint angle (deg)", k, w);
    check(what, fabsf(p.phi) / D, 0.05);
    e = run_loop(&p, &cal, &t, &c, -30 * D, 2.0f, false);
    snprintf(what, sizeof what, "k %+d w %+d: goal -30, joint error (deg)", k, w);
    check(what, fabsf(p.phi / D + 30.0f), 0.05);
    snprintf(what, sizeof what, "k %+d w %+d: goal -30, following error (deg)", k, w);
    check(what, e / D, 0.5);
    /* tilt limits: a goal beyond the limit stops at +65 (up) and -95 (down) of the TRUE joint angle */
    run_loop(&p, &cal, &t, &c, 120 * D, 4.0f, false);
    snprintf(what, sizeof what, "k %+d w %+d: goal +120 stops at +65 up (deg error)", k, w);
    check(what, fabsf(p.phi / D - BEAM_TILT_MAX_DEG), 0.05);
    run_loop(&p, &cal, &t, &c, -170 * D, 5.0f, false);
    snprintf(what, sizeof what, "k %+d w %+d: goal -170 stops at -95 down (deg error)", k, w);
    check(what, fabsf(p.phi / D - BEAM_TILT_MIN_DEG), 0.05);
    snprintf(what, sizeof what, "k %+d w %+d: no stall flagged", k, w);
    check(what, c.stalled, 0);
}

int main(void)
{
    printf("beam axis sign test\n");
    check("default pan mech_sign is -1", abs(BEAM_PAN_MECH_SIGN_DEFAULT + 1), 0);
    check("default tilt mech_sign is -1", abs(BEAM_TILT_MECH_SIGN_DEFAULT + 1), 0);

    /* mapping, all four sign combinations */
    for (int ms = -1; ms <= 1; ms += 2)
        for (int dir = -1; dir <= 1; dir += 2) {
            char what[96];
            const beam_axis_cal_t c = {{PP, dir, 0}, 1.0f, (int8_t)ms, true, true, 0};
            snprintf(what, sizeof what, "sign %+d dir %+d: pos = sign * wrap(raw - zero)", ms, dir);
            check(what, fabsf(beam_axis_pos(&c, 1.5f) - (float)ms * 0.5f) +
                            fabsf(beam_axis_pos(&c, -3.0f) - (float)ms * wrapf(-4.0f)), 1e-5);
            snprintf(what, sizeof what, "sign %+d dir %+d: vq = sign * dir * u", ms, dir);
            check(what, fabsf(beam_axis_vq(&c, 2.0f) - 2.0f * (float)(ms * dir)), 0);
        }
    /* a stored sign that is not +-1 (erased flash reads 0) counts as +1, never as zero gain */
    const beam_axis_cal_t z = {{PP, 0, 0}, 0, 0, true, true, 0};
    check("sign 0 / dir 0 behave as +1", fabsf(beam_axis_pos(&z, 0.5f) - 0.5f) + fabsf(beam_axis_vq(&z, 1.0f) - 1.0f), 0);

    /* hand move: what is accepted */
    int s = 7;
    check("hand move 5 deg rejected as too small", abs(beam_axis_sign_from_move(1, 1 + 5 * D, &s) - BEAM_AXIS_MOVE_TOO_SMALL), 0);
    check("hand move -5 deg rejected as too small", abs(beam_axis_sign_from_move(1, 1 - 5 * D, &s) - BEAM_AXIS_MOVE_TOO_SMALL), 0);
    check("hand move 150 deg rejected as too large", abs(beam_axis_sign_from_move(1, 1 + 150 * D, &s) - BEAM_AXIS_MOVE_TOO_LARGE), 0);
    check("rejected move leaves the sign alone", abs(s - 7), 0);
    check("hand move +30 deg -> +1", abs(beam_axis_sign_from_move(3.0f, wrapf(3.0f + 30 * D), &s)) + abs(s - 1), 0);
    check("hand move -30 deg across the wrap -> -1", abs(beam_axis_sign_from_move(-3.0f, wrapf(-3.0f - 30 * D), &s)) + abs(s + 1), 0);

    /* full chain on the motor model */
    for (int k = -1; k <= 1; k += 2)
        for (int w = -1; w <= 1; w += 2) axis_case(k, w);

    /* The test must be able to fail. (a) The mapping used before 2026-12-05 runs away whenever
     * foc.dir is -1. (b) A wrong stored sign sends the head to the mirrored side. */
    {
        plant_t p = {-1, 1, 2.1f, 0.7f, 0, 0, 2e-4f};
        beam_axis_cal_t cal = {{PP, 1, 0}, 0, 1, false, true, 0};
        check("old mapping case: calibration rc", abs(elec_cal(&p, &cal.foc)), 0);
        check("old mapping case: foc.dir is -1", abs(cal.foc.dir + 1), 0);
        p.phi = 0;
        p.om = 0;
        cal.mech_zero = plant_enc(&p);
        beam_traj_t t;
        beam_axis_ctl_t c;
        beam_axis_ctl_init(&c);
        beam_traj_init(&t, 0, 60 * D, 150 * D, 1500 * D, BEAM_TILT_MIN_DEG * D, BEAM_TILT_MAX_DEG * D);
        const float e = run_loop(&p, &cal, &t, &c, 10 * D, 1.0f, true);
        check("old mapping with foc.dir -1 runs away (1 = it did, as expected)", e / D > 3.0f || c.stalled ? 0 : 1, 0);

        plant_t p2 = {-1, 1, 2.1f, 0.7f, 0, 0, 2e-4f};
        beam_axis_cal_t bad = {{PP, 1, 0}, 0, +1, false, true, 0};      /* true sense is -1 */
        bad.calibrated = elec_cal(&p2, &bad.foc) == 0;
        p2.phi = 0;
        p2.om = 0;
        bad.mech_zero = plant_enc(&p2);
        beam_axis_ctl_init(&c);
        beam_traj_init(&t, 0, 60 * D, 150 * D, 1500 * D, BEAM_TILT_MIN_DEG * D, BEAM_TILT_MAX_DEG * D);
        run_loop(&p2, &bad, &t, &c, 30 * D, 2.0f, false);
        check("wrong stored sign: goal +30 ends at -30 (deg error vs -30)", fabsf(p2.phi / D + 30.0f), 0.05);
    }

    /* (c) Without the pre-align step the electrical calibration fails when the rotor rests half an
     * electrical turn from the first vector (k -1, w +1, 0.2 rad: 166 deg away). */
    {
        plant_t p = {-1, 1, 2.1f, 0.7f, 0.2f, 0, 2e-4f};
        beam_foc_cfg_t foc = {PP, 1, 0};
        check("no pre-align from the dead point fails (1 = it did, as expected)", elec_cal_opt(&p, &foc, false) != 0 ? 0 : 1, 0);
    }

    printf(fails ? "FAILED (%d)\n" : "all axis checks passed\n", fails);
    return fails != 0;
}

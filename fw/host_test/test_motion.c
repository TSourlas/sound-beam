/*
 * Host test for fw/common/motion: trajectory limits, closed-loop control of a simulated gimbal
 * motor (voltage-mode FOC averaged model), aiming geometry, deadband, cable-wrap and mount.
 */
#include <math.h>
#include <stdio.h>

#include "beam_foc.h"
#include "beam_motion.h"

static int fails;
static void check(const char *what, double v, double lim)
{
    int ok = v <= lim;
    printf("  %-52s %10.4f (limit %.4f) %s\n", what, v, lim, ok ? "ok" : "FAIL");
    if (!ok) fails++;
}

int main(void)
{
    printf("beam motion test\n");
    const float D = BEAM_DEG;

    /* ---------------- trajectory: 0 -> 40 deg with the quiet limits */
    beam_traj_t t;
    beam_traj_init(&t, 0, 60 * D, 150 * D, 1500 * D, -170 * D, 170 * D);
    const float dt = 1.0f / 5000.0f;
    float vmax = 0, amax = 0, jmax = 0, over = 0, a_prev = 0, t_settle = -1;
    for (int i = 0; i < 5 * 5000; i++) {
        bool s = beam_traj_step(&t, 40 * D, dt);
        if (fabsf(t.v) > vmax) vmax = fabsf(t.v);
        if (fabsf(t.a) > amax) amax = fabsf(t.a);
        if (i && fabsf(t.a - a_prev) / dt > jmax) jmax = fabsf(t.a - a_prev) / dt;
        a_prev = t.a;
        if (t.p - 40 * D > over) over = t.p - 40 * D;
        if (s && t_settle < 0) t_settle = i * dt;
    }
    check("traj: peak velocity (deg/s)", vmax / D, 60.01);
    check("traj: peak acceleration (deg/s^2)", amax / D, 150.01);
    check("traj: peak jerk (deg/s^3)", jmax / D, 1501.0);
    check("traj: overshoot (deg)", over / D, 0.02);
    check("traj: 40 deg settle time (s)", t_settle, 1.4);
    printf("  (40 deg move settles in %.3f s)\n", t_settle);

    /* small 1 deg correction is gentle and quick */
    beam_traj_init(&t, 0, 60 * D, 150 * D, 1500 * D, -170 * D, 170 * D);
    t_settle = -1;
    for (int i = 0; i < 5000 && t_settle < 0; i++) if (beam_traj_step(&t, 1 * D, dt)) t_settle = i * dt;
    check("traj: 1 deg correction settle time (s)", t_settle, 0.35);

    /* ---------------- closed loop: averaged motor model under the axis controller */
    /* GM3506-like: R = 10 ohm, Kt = Ke = 0.1 Nm/A, J = 2e-4 kg m^2 (head), viscous 2e-4,
     * cogging 0.004 Nm at 24 per rev, Coulomb friction 0.003 Nm */
    beam_axis_ctl_t c;
    beam_axis_ctl_init(&c);
    beam_traj_init(&t, 0, 60 * D, 150 * D, 1500 * D, -170 * D, 170 * D);
    float th = 0, w = 0, err_max = 0, err_end = 0, vq_max = 0;
    const float R = 10, Kt = 0.1f, J = 2e-4f, B = 2e-4f;
    for (int i = 0; i < 4 * 5000; i++) {
        float target = (i < 2 * 5000) ? 30 * D : 29 * D;
        beam_traj_step(&t, target, dt);
        const float q = 6.2831853f / 32768.0f;            /* TLE5012B 15-bit */
        float vq = beam_axis_ctl_step(&c, &t, roundf(th / q) * q, dt);
        if (fabsf(vq) > vq_max) vq_max = fabsf(vq);
        float iq = (vq - Kt * w) / R;
        float tq = Kt * iq - B * w - 0.004f * sinf(24 * th) - 0.003f * (w > 0 ? 1 : (w < 0 ? -1 : 0));
        w += tq / J * dt;
        th += w * dt;
        float e = fabsf(t.p - th);
        if (e > err_max) err_max = e;
        err_end = fabsf(29 * D - th);
    }
    check("loop: max following error (deg)", err_max / D, 0.5);
    check("loop: final error after 1 deg step (deg)", err_end / D, 0.05);
    check("loop: peak Vq (V)", vq_max, 3.0);
    check("loop: no stall flagged", c.stalled, 0);

    /* stall: blocked rotor */
    beam_axis_ctl_init(&c);
    beam_traj_init(&t, 0, 60 * D, 150 * D, 1500 * D, -170 * D, 170 * D);
    for (int i = 0; i < 2 * 5000; i++) { beam_traj_step(&t, 30 * D, dt); beam_axis_ctl_step(&c, &t, 0, dt); }
    check("loop: blocked rotor -> stall flag (1 = ok)", c.stalled ? 0 : 1, 0);

    /* ---------------- FOC */
    float duty[3];
    beam_foc_svpwm(0, 0, 1.0f, 20, duty);
    check("svpwm: zero voltage -> 50 % duty", fabsf(duty[0] - 0.5f) + fabsf(duty[1] - 0.5f) + fabsf(duty[2] - 0.5f), 1e-6);
    float worst = 0;
    for (int k = 0; k < 360; k++) {
        float e = k * D;
        beam_foc_svpwm(11.5f, 0, e, 20, duty);         /* 11.5 V < 20/sqrt(3) = 11.55: linear range */
        float m = (duty[0] + duty[1] + duty[2]) / 3.0f;
        float va = (duty[0] - m) * 20, vb = (duty[1] - m) * 20, vc = (duty[2] - m) * 20;
        float al = (2.0f / 3.0f) * (va - 0.5f * vb - 0.5f * vc), be = (2.0f / 3.0f) * 0.8660254f * (vb - vc);
        float amp = sqrtf(al * al + be * be);                                /* phase amplitude */
        if (fabsf(amp - 11.5f) > worst) worst = fabsf(amp - 11.5f);
    }
    check("svpwm: phase amplitude error at 11.5 V on 20 V (V)", worst, 0.02);

    beam_foc_cfg_t cfg;
    float el[16], me[16];
    for (int i = 0; i < 8; i++) { el[i] = i * 1.5708f; }
    for (int i = 0; i < 8; i++) { el[8 + i] = (7 - i) * 1.5708f; }
    for (int i = 0; i < 16; i++) me[i] = -(el[i] + 0.7f) / 11.0f + 1.0f;   /* dir -1, offset */
    int rc = beam_foc_calibrate(el, me, 16, 11, &cfg);
    float chk = beam_foc_elec_angle(&cfg, me[3]) - fmodf(el[3], 6.2831853f);
    chk = fabsf(atan2f(sinf(chk), cosf(chk)));
    check("foc calibration: rc", rc, 0);
    check("foc calibration: dir = -1 recovered (|dir+1|)", fabsf(cfg.dir + 1.0f), 0);
    check("foc calibration: electrical angle error (rad)", chk, 1e-3);

    /* ---------------- aiming geometry */
    float p, tl;
    beam_aim_bearing_to_pantilt(10 * D, 5 * D, 3 * D, -2 * D, &p, &tl);
    check("aim: small bearing adds (pan err deg)", fabsf(p / D - 13.0f), 0.05);
    check("aim: small bearing adds (tilt err deg)", fabsf(tl / D - 3.0f), 0.05);

    beam_aim_t a;
    beam_aim_init(&a);
    beam_gravity_t g;
    beam_gravity_init(&g);
    float acc_up[3] = { 0, 0, 1 };
    beam_gravity_update(&g, acc_up, 0.01f);
    a.goal_pan = 0; a.goal_tilt = 0; a.ear_drop_m = 0;
    int moves = 0;
    for (int i = 0; i < 30; i++) moves += beam_aim_update(&a, 0, 0, 0.5f * D, 0, 2.0f, &g, 1.0f / 30);
    check("aim: 0.5 deg jitter inside deadband -> no move", moves, 0);
    moves = 0;
    for (int i = 0; i < 30; i++) moves += beam_aim_update(&a, 0, 0, 2.0f * D, 0, 2.0f, &g, 1.0f / 30);
    check("aim: 2 deg offset -> moves once settled (|moves-1|)", fabsf(moves - 1.0f), 0);

    /* ear offset: 3 cm below the face centre at 2 m = 0.86 deg down (upright) */
    beam_aim_init(&a);
    a.debounce_s = 0;
    beam_aim_update(&a, 0, 0, 0, 0, 2.0f, &g, 0.1f);
    check("aim: ear offset at 2 m upright (deg error vs -0.86)", fabsf(a.goal_tilt / D + 0.859f), 0.02);
    /* inverted mount: world-down is base +z, so the same face aims 'up' in base coordinates */
    float acc_inv[3] = { 0, 0, -1 };
    beam_gravity_init(&g);
    beam_gravity_update(&g, acc_inv, 0.01f);
    beam_aim_init(&a);
    a.debounce_s = 0;
    beam_aim_update(&a, 0, 0, 0, 0, 2.0f, &g, 0.1f);
    check("aim: inverted mount flips the ear offset (deg error vs +0.86)", fabsf(a.goal_tilt / D - 0.859f), 0.02);
    check("mount: inverted detected (|mount-1|)", fabsf((float)g.mount - 1.0f), 0);

    /* cable wrap: a target behind (+175 deg) is clamped to +170 */
    beam_gravity_init(&g);
    beam_gravity_update(&g, acc_up, 0.01f);
    beam_aim_init(&a);
    a.debounce_s = 0; a.ear_drop_m = 0;
    beam_aim_update(&a, 160 * D, 0, 15 * D, 0, 2.0f, &g, 0.1f);
    check("aim: pan clamped at +170 deg (deg error)", fabsf(a.goal_pan / D - 170.0f), 0.01);
    /* from +165 to -165: the trajectory goes through 0 (never beyond +-170) */
    beam_traj_init(&t, 165 * D, 60 * D, 150 * D, 1500 * D, -170 * D, 170 * D);
    float pmax = -1e9f;
    for (int i = 0; i < 10 * 5000; i++) { beam_traj_step(&t, -165 * D, dt); if (t.p > pmax) pmax = t.p; }
    check("wrap: long way round never exceeds +170 (deg over)", pmax / D - 170.0f, 0);
    check("wrap: arrives at -165 (deg error)", fabsf(t.p / D + 165.0f), 0.01);

    printf(fails ? "FAILED (%d)\n" : "all motion checks passed\n", fails);
    return fails != 0;
}

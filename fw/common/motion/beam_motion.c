#include "beam_motion.h"

#include <math.h>
#include <string.h>

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static float signf(float x) { return x > 0 ? 1.0f : (x < 0 ? -1.0f : 0.0f); }

/* ================================================================== trajectory */

void beam_traj_init(beam_traj_t *t, float p0, float v_max, float a_max, float j_max, float pmin, float pmax)
{
    memset(t, 0, sizeof(*t));
    t->p = p0;
    t->v_max = v_max;
    t->a_max = a_max;
    t->j_max = j_max;
    t->pmin = pmin;
    t->pmax = pmax;
}

/* integrate constant jerk j for time tau */
static void integ(float *p, float *v, float *a, float j, float tau)
{
    *p += *v * tau + 0.5f * *a * tau * tau + j * tau * tau * tau / 6.0f;
    *v += *a * tau + 0.5f * j * tau * tau;
    *a += j * tau;
}

/* Distance covered (towards +) if maximal braking starts now from (v, a): jerk -J down to a
 * peak deceleration (<= A), hold, jerk +J back to zero, ending at v = 0, a = 0. */
static float stop_dist(float v, float a, float A, float J)
{
    float p = 0;
    if (a < 0 && v - a * a / (2.0f * J) <= 0) {
        /* already decelerating hard enough: releasing the brake (jerk +J) stops before v=0 */
        float vv = v, aa = a;
        integ(&p, &vv, &aa, J, -a / J);
        return p;
    }
    float ap2 = 0.5f * a * a + J * v;
    if (ap2 < 0) ap2 = 0;
    float ap = sqrtf(ap2);
    float vv = v, aa = a;
    if (ap <= A) {
        integ(&p, &vv, &aa, -J, (a + ap) / J);
        integ(&p, &vv, &aa, J, ap / J);
    } else {
        integ(&p, &vv, &aa, -J, (a + A) / J);
        float t2 = (vv - A * A / (2.0f * J)) / A;
        if (t2 > 0) integ(&p, &vv, &aa, 0, t2);
        integ(&p, &vv, &aa, J, A / J);
    }
    return p;
}

bool beam_traj_step(beam_traj_t *t, float target, float dt)
{
    target = clampf(target, t->pmin, t->pmax);
    const float A = t->a_max, J = t->j_max;
    float e = target - t->p;

    if (fabsf(e) < 1e-5f && fabsf(t->v) < 1e-3f && fabsf(t->a) < J * dt * 2.0f) {
        t->p = target;
        t->v = 0;
        t->a = 0;
        return true;
    }

    /* work in the direction of the error */
    const float s = e != 0 ? signf(e) : -signf(t->v);
    const float es = s * e, vs = s * t->v, as = s * t->a;

    /* bang-bang jerk: the most aggressive of {+J, 0, -J} after which a full brake still stops
     * at (or short of) the target and the velocity limit can still be respected */
    static const float jc[3] = { 1.0f, 0.0f, -1.0f };
    float j_sel = -J;
    for (int k = 0; k < 3; k++) {
        float p = 0, v = vs, a = as;
        float j = jc[k] * J;
        float an = a + j * dt;
        if (an > A) { j = (A - a) / dt; }
        if (an < -A) { j = (-A - a) / dt; }
        integ(&p, &v, &a, j, dt);
        if (v + (a > 0 ? a * a / (2.0f * J) : 0) > t->v_max + 1e-6f) continue;   /* would exceed v_max */
        if (v < 0 && jc[k] < 0) { j_sel = j; break; }
        if (p + (v > 0 || a > 0 ? stop_dist(v, a, A, J) : 0) <= es) { j_sel = j; break; }
    }
    /* never exceed the acceleration limit */
    float an = as + j_sel * dt;
    if (an > A) j_sel = (A - as) / dt;
    if (an < -A) j_sel = (-A - as) / dt;

    float p = t->p, v = t->v, a = t->a;
    integ(&p, &v, &a, s * j_sel, dt);
    t->p = p;
    t->v = v;
    t->a = a;
    return false;
}

/* ================================================================== axis controller */

void beam_axis_ctl_init(beam_axis_ctl_t *c)
{
    memset(c, 0, sizeof(*c));
    /* starting point for a GM3506 (R ~ 10 ohm, Kv ~ 0.1 V/(rad/s)) holding a balanced head */
    c->kp_pos = 40.0f;
    c->kp_vel = 1.0f;
    c->ki_vel = 100.0f;
    c->k_emf = 0.10f;
    c->k_acc = 0.004f;
    c->vq_max = 3.0f;
    c->vel_tf = 0.004f;
    c->stall_err = 3.0f * BEAM_DEG;
    c->stall_time = 0.5f;
}

float beam_axis_ctl_step(beam_axis_ctl_t *c, const beam_traj_t *ref, float meas, float dt)
{
    if (!c->primed) {
        c->last_meas = meas;
        c->primed = true;
    }
    float d = meas - c->last_meas;
    if (d > 3.14159265f) d -= 6.2831853f;
    if (d < -3.14159265f) d += 6.2831853f;
    c->last_meas = meas;
    c->vel_est += (d / dt - c->vel_est) * (dt / (c->vel_tf + dt));

    const float pos_err = ref->p - meas;
    const float vel_cmd = ref->v + c->kp_pos * pos_err;
    const float ev = vel_cmd - c->vel_est;
    c->integ = clampf(c->integ + c->ki_vel * ev * dt, -c->vq_max, c->vq_max);
    float vq = c->kp_vel * ev + c->integ + c->k_emf * ref->v + c->k_acc * ref->a;
    vq = clampf(vq, -c->vq_max, c->vq_max);

    if (fabsf(pos_err) > c->stall_err) c->stall_timer += dt;
    else c->stall_timer = 0;
    c->stalled = c->stall_timer > c->stall_time;
    return vq;
}

/* ================================================================== gravity / mount */

void beam_gravity_init(beam_gravity_t *g)
{
    memset(g, 0, sizeof(*g));
    g->g[2] = 1.0f;
    g->tau = 0.5f;
}

void beam_gravity_update(beam_gravity_t *g, const float acc[3], float dt)
{
    const float n = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    if (n < 0.7f || n > 1.3f) return;                 /* being moved / bumped: ignore */
    const float k = g->valid ? dt / (g->tau + dt) : 1.0f;
    for (int i = 0; i < 3; i++) g->g[i] += (acc[i] / n - g->g[i]) * k;
    const float m = sqrtf(g->g[0] * g->g[0] + g->g[1] * g->g[1] + g->g[2] * g->g[2]);
    for (int i = 0; i < 3; i++) g->g[i] /= m;
    g->valid = true;
    /* hysteresis between the classes */
    if (g->g[2] > 0.8f) g->mount = MOUNT_UPRIGHT;
    else if (g->g[2] < -0.8f) g->mount = MOUNT_INVERTED;
    else if (fabsf(g->g[2]) < 0.6f) g->mount = MOUNT_SIDEWAYS;
}

/* ================================================================== aiming */

void beam_aim_init(beam_aim_t *a)
{
    memset(a, 0, sizeof(*a));
    a->deadband = 0.7f * BEAM_DEG;
    a->debounce_s = 0.15f;
    a->ear_drop_m = 0.03f;            /* ear canal ~3 cm below the face centre (eye-nose midpoint) */
    a->pan_lim = 170.0f * BEAM_DEG;
    a->tilt_min = -95.0f * BEAM_DEG;
    a->tilt_max = 65.0f * BEAM_DEG;
    a->holding = true;
}

static void dir_from_pantilt(float pan, float tilt, float w[3])
{
    w[0] = cosf(tilt) * cosf(pan);
    w[1] = cosf(tilt) * sinf(pan);
    w[2] = sinf(tilt);
}

static void head_to_base(float pan, float tilt, const float v[3], float w[3])
{
    const float ct = cosf(tilt), st = sinf(tilt), cp = cosf(pan), sp = sinf(pan);
    /* Ry(-tilt): x -> (c, 0, s) */
    const float x1 = ct * v[0] - st * v[2], y1 = v[1], z1 = st * v[0] + ct * v[2];
    /* Rz(pan) */
    w[0] = cp * x1 - sp * y1;
    w[1] = sp * x1 + cp * y1;
    w[2] = z1;
}

void beam_aim_bearing_to_pantilt(float pan, float tilt, float az, float el, float *pan_o, float *tilt_o)
{
    const float v[3] = { cosf(el) * cosf(az), cosf(el) * sinf(az), sinf(el) };
    float w[3];
    head_to_base(pan, tilt, v, w);
    *pan_o = atan2f(w[1], w[0]);
    *tilt_o = atan2f(w[2], sqrtf(w[0] * w[0] + w[1] * w[1]));
}

bool beam_aim_update(beam_aim_t *a, float pan_cap, float tilt_cap, float az, float el, float dist_m,
                     const beam_gravity_t *g, float dt)
{
    const float v[3] = { cosf(el) * cosf(az), cosf(el) * sinf(az), sinf(el) };
    float w[3];
    head_to_base(pan_cap, tilt_cap, v, w);

    /* ear offset: move the aim point ear_drop_m towards world-down (opposite of the measured
     * specific force), at the estimated distance (default 1.8 m) */
    const float D = dist_m > 0.3f ? dist_m : 1.8f;
    float down[3] = { 0, 0, -1 };
    if (g && g->valid) for (int i = 0; i < 3; i++) down[i] = -g->g[i];
    float e[3];
    for (int i = 0; i < 3; i++) e[i] = D * w[i] + a->ear_drop_m * down[i];

    float pan = atan2f(e[1], e[0]) + a->user_az;
    float tilt = atan2f(e[2], sqrtf(e[0] * e[0] + e[1] * e[1])) + a->user_el;

    /* cable wrap: never command beyond +-pan_lim; the trajectory interpolates numerically, so a
     * move from +165 to -165 deg goes the long way round through 0 */
    if (pan > 3.14159265f) pan -= 6.2831853f;
    if (pan < -3.14159265f) pan += 6.2831853f;
    pan = clampf(pan, -a->pan_lim, a->pan_lim);
    tilt = clampf(tilt, a->tilt_min, a->tilt_max);

    /* deadband with debounce, measured as the angle between the two pointing directions */
    float wg[3], wt[3];
    dir_from_pantilt(a->goal_pan, a->goal_tilt, wg);
    dir_from_pantilt(pan, tilt, wt);
    const float dot = clampf(wg[0] * wt[0] + wg[1] * wt[1] + wg[2] * wt[2], -1.0f, 1.0f);
    const float ang = acosf(dot);
    if (ang > a->deadband) a->out_timer += dt;
    else a->out_timer = 0;
    if (a->out_timer >= a->debounce_s || (!a->holding && ang > 0.25f * a->deadband)) {
        a->goal_pan = pan;
        a->goal_tilt = tilt;
        a->holding = false;
        a->out_timer = 0;
        return true;
    }
    a->holding = true;
    return false;
}

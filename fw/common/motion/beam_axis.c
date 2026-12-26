#include "beam_axis.h"

#include <math.h>

#define PI_F 3.14159265f
#define TWO_PI_F 6.2831853f

static float wrap_pi(float a)
{
    while (a > PI_F) a -= TWO_PI_F;
    while (a < -PI_F) a += TWO_PI_F;
    return a;
}

static float sgn(int s) { return s < 0 ? -1.0f : 1.0f; }

float beam_axis_pos(const beam_axis_cal_t *c, float enc)
{
    return sgn(c->mech_sign) * wrap_pi(enc - c->mech_zero);
}

float beam_axis_vq(const beam_axis_cal_t *c, float u)
{
    return sgn(c->mech_sign) * sgn(c->foc.dir) * u;
}

float beam_axis_step(const beam_axis_cal_t *c, beam_traj_t *traj, beam_axis_ctl_t *ctl, float goal, float enc,
                     float vbus, float dt, float duty[3], bool *settled, float *vq)
{
    const float pos = beam_axis_pos(c, enc);
    *settled = beam_traj_step(traj, goal, dt);
    float u = beam_axis_ctl_step(ctl, traj, pos, dt);
    if (ctl->stalled) u = 0.0f;
    *vq = beam_axis_vq(c, u);
    beam_foc_svpwm(*vq, 0.0f, beam_foc_elec_angle(&c->foc, enc), vbus, duty);
    return pos;
}

int beam_axis_sign_from_move(float enc_zero, float enc_moved, int *sign)
{
    const float d = wrap_pi(enc_moved - enc_zero);
    if (fabsf(d) < 10.0f * BEAM_DEG) return BEAM_AXIS_MOVE_TOO_SMALL;
    if (fabsf(d) > 120.0f * BEAM_DEG) return BEAM_AXIS_MOVE_TOO_LARGE;
    *sign = d > 0 ? 1 : -1;
    return BEAM_AXIS_MOVE_OK;
}

const float BEAM_ACC_AXIS_SIGN[3] = {-1.0f, -1.0f, 1.0f};

void beam_acc_sensor_to_hub(const float s[3], float hub[3])
{
    for (int i = 0; i < 3; i++) hub[i] = BEAM_ACC_AXIS_SIGN[i] * s[i];
}

void beam_acc_hub_to_base(const float hub[3], float pan, float base[3])
{
    /* yoke frame of the aiming maths: forward = hub Y, left = -hub X */
    const float f = hub[1], l = -hub[0];
    const float c = cosf(pan), s = sinf(pan);
    base[0] = c * f - s * l;
    base[1] = s * f + c * l;
    base[2] = hub[2];
}

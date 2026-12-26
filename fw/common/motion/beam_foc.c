#include "beam_foc.h"

#include <math.h>

#define TWO_PI 6.28318530717958f
#define SQRT3_2 0.86602540378f

static float wrap2pi(float a)
{
    a = fmodf(a, TWO_PI);
    return a < 0 ? a + TWO_PI : a;
}

float beam_foc_elec_angle(const beam_foc_cfg_t *c, float mech_rad)
{
    return wrap2pi((float)c->dir * (float)c->pole_pairs * mech_rad - c->zero_elec);
}

void beam_foc_svpwm(float vq, float vd, float elec, float vbus, float duty[3])
{
    const float s = sinf(elec), co = cosf(elec);
    /* inverse Park */
    const float va = vd * co - vq * s;
    const float vb = vd * s + vq * co;
    /* inverse Clarke */
    float u[3] = { va, -0.5f * va + SQRT3_2 * vb, -0.5f * va - SQRT3_2 * vb };
    /* midpoint clamp (equivalent to SVPWM): centre the three phase voltages in the bus */
    float mx = u[0], mn = u[0];
    for (int i = 1; i < 3; i++) { if (u[i] > mx) mx = u[i]; if (u[i] < mn) mn = u[i]; }
    const float mid = 0.5f * (mx + mn);
    const float inv = vbus > 1.0f ? 1.0f / vbus : 0.0f;
    for (int i = 0; i < 3; i++) {
        float d = 0.5f + (u[i] - mid) * inv;
        duty[i] = d < 0 ? 0 : (d > 1 ? 1 : d);
    }
}

int beam_foc_calibrate(const float *elec, const float *mech, int n, int pole_pairs, beam_foc_cfg_t *out)
{
    if (n < 4) return -1;
    /* direction: sign of mechanical motion between first and middle sample */
    float dm = 0;
    for (int i = 1; i < n / 2; i++) {
        float d = mech[i] - mech[i - 1];
        if (d > 3.14159f) d -= TWO_PI;
        if (d < -3.14159f) d += TWO_PI;
        dm += d;
    }
    float de = elec[n / 2 - 1] - elec[0];
    if (fabsf(dm) < 1e-4f) return -2;           /* rotor did not move: wiring / supply fault */
    out->pole_pairs = pole_pairs;
    out->dir = ((dm > 0) == (de > 0)) ? 1 : -1;
    /* pole-pair sanity: electrical travel / mechanical travel should be ~pole_pairs */
    float ratio = fabsf(de / dm);
    if (ratio < 0.7f * pole_pairs || ratio > 1.3f * pole_pairs) return -3;
    /* zero offset: circular mean of (dir*pp*mech - elec) */
    float sx = 0, sy = 0;
    for (int i = 0; i < n; i++) {
        float z = (float)out->dir * (float)pole_pairs * mech[i] - elec[i];
        sx += cosf(z);
        sy += sinf(z);
    }
    out->zero_elec = wrap2pi(atan2f(sy, sx));
    return 0;
}

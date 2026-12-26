/* Beam audio DSP core. See beam_dsp.h. */
#include "beam_dsp.h"

#include <math.h>
#include <string.h>

#ifndef BEAM_RAMFUNC
#define BEAM_RAMFUNC               /* target build places hot code in SRAM (see fw/rp2350) */
#endif

#define PI_F 3.14159265358979f

static float coef_from_tau(float tau_s, float fs) { return 1.0f - expf(-1.0f / (tau_s * fs)); }

static inline float bq_run(const beam_bq_coef_t *c, beam_bq_state_t *s, float x)
{
    float y = c->b0 * x + s->z1;
    s->z1 = c->b1 * x - c->a1 * y + s->z2;
    s->z2 = c->b2 * x - c->a2 * y;
    return y;
}

static inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

/* ================================================================== input stage */

void beam_front_init(beam_front_t *f, uint32_t fs_in)
{
    memset(f, 0, sizeof(*f));
    f->fs = fs_in;
    if (fs_in == 44100) {
        f->hpf = beam_hpf_44100; f->bass_bp = beam_bass_bp_44100;
        f->bass_out = beam_bass_out_44100; f->pe = beam_preemph_44100;
    } else {
        f->hpf = beam_hpf_48000; f->bass_bp = beam_bass_bp_48000;
        f->bass_out = beam_bass_out_48000; f->pe = beam_preemph_48000;
    }
    f->bass_on = true;
    f->pe_on = true;
    f->bass_gain = BEAM_BASS_GAIN;
    f->bass_aa = coef_from_tau(BEAM_BASS_ENV_ATT_S, (float)fs_in);
    f->bass_ar = coef_from_tau(BEAM_BASS_ENV_REL_S, (float)fs_in);
    f->volume = f->volume_target = 1.0f;
    f->volume_a = coef_from_tau(0.020f, (float)fs_in);
    f->lim_g = 1.0f;
    f->lim_aa = coef_from_tau(BEAM_LIM_ATT_S, (float)fs_in);
    f->lim_ar = coef_from_tau(BEAM_LIM_REL_S, (float)fs_in);
}

void beam_front_set_volume(beam_front_t *f, float lin) { f->volume_target = clampf(lin, 0.0f, 4.0f); }

void beam_i2s_to_mono(const int32_t *lr, float *mono, int n_frames)
{
    const float k = 0.5f / 2147483648.0f;
    for (int i = 0; i < n_frames; i++)
        mono[i] = ((float)lr[2 * i] + (float)lr[2 * i + 1]) * k;
}

BEAM_RAMFUNC void beam_front_process(beam_front_t *f, const float *in, float *out, int n)
{
    enum { W = BEAM_LIM_LOOKAHEAD + 1, DQ = BEAM_LIM_LOOKAHEAD + 2 };
    for (int i = 0; i < n; i++) {
        f->volume += f->volume_a * (f->volume_target - f->volume);
        const float x = in[i] * f->volume;

        /* main path: 4th-order Butterworth high-pass at 250 Hz */
        float y = bq_run(&f->hpf[1], &f->hpf_s[1], bq_run(&f->hpf[0], &f->hpf_s[0], x));

        /* psychoacoustic bass: band 50-250 Hz -> level-normalised Chebyshev harmonics 2..4 */
        if (f->bass_on) {
            float b = x;
            for (int k = 0; k < 3; k++) b = bq_run(&f->bass_bp[k], &f->bass_bp_s[k], b);
            const float ab = fabsf(b);
            f->bass_env += (ab > f->bass_env ? f->bass_aa : f->bass_ar) * (ab - f->bass_env);
            const float u = clampf(b / (f->bass_env + 1e-6f), -1.0f, 1.0f);
            const float u2 = u * u;
            const float t2 = 2.0f * u2 - 1.0f;
            const float t3 = (4.0f * u2 - 3.0f) * u;
            const float t4 = 8.0f * u2 * (u2 - 1.0f) + 1.0f;
            float h = (BEAM_BASS_H2 * t2 + BEAM_BASS_H3 * t3 + BEAM_BASS_H4 * t4) * f->bass_env;
            h = bq_run(&f->bass_out[0], &f->bass_out_s[0], h);
            h = bq_run(&f->bass_out[1], &f->bass_out_s[1], h);
            y += f->bass_gain * h;
        }

        /* pre-emphasis (cut-only shelves fitted to the simulated composite response) */
        if (f->pe_on)
            for (int k = 0; k < 3; k++) y = bq_run(&f->pe[k], &f->pe_s[k], y);

        /* look-ahead peak limiter: window max over the last W samples (monotonic deque) */
        const uint32_t nn = f->lim_n;
        const float ay = fabsf(y);
        f->lim_buf[nn % W] = y;
        while (f->lim_tail != f->lim_head) {
            int last = (f->lim_tail + DQ - 1) % DQ;
            if (fabsf(f->lim_buf[f->lim_dq[last] % W]) <= ay) f->lim_tail = last; else break;
        }
        f->lim_dq[f->lim_tail] = nn;
        f->lim_tail = (f->lim_tail + 1) % DQ;
        while ((uint32_t)(nn - f->lim_dq[f->lim_head]) >= (uint32_t)W) f->lim_head = (f->lim_head + 1) % DQ;
        const float pk = fabsf(f->lim_buf[f->lim_dq[f->lim_head] % W]);
        const float gt = pk <= BEAM_LIM_THRESH ? 1.0f : BEAM_LIM_THRESH / pk;
        f->lim_g += (gt < f->lim_g ? f->lim_aa : f->lim_ar) * (gt - f->lim_g);
        /* the sample leaving the window: index nn - L (zero before the start) */
        const float xd = (nn >= BEAM_LIM_LOOKAHEAD) ? f->lim_buf[(nn - BEAM_LIM_LOOKAHEAD) % W] : 0.0f;
        out[i] = clampf(f->lim_g * xd, -1.0f, 1.0f);
        f->lim_n = nn + 1;
    }
}

/* ================================================================== resampler */

void beam_rs_init(beam_rs_t *r, uint32_t fs_in, uint32_t fs_out)
{
    memset(r, 0, sizeof(*r));
    r->tab = (fs_in == 44100) ? beam_rs_tab_44100 : beam_rs_tab_48000;
    r->step_nom = (uint64_t)(((double)fs_in / (double)fs_out) * 4294967296.0 + 0.5);
    r->step = r->step_nom;
    /* history before the first sample is zero; start position 0 */
    for (int k = 0; k < BEAM_RS_TAPS / 2; k++) r->buf[(uint32_t)(-k - 1) & (BEAM_RS_FIFO - 1)] = 0.0f;
}

void beam_rs_push(beam_rs_t *r, const float *in, int n)
{
    for (int i = 0; i < n; i++) r->buf[(r->n_in + i) & (BEAM_RS_FIFO - 1)] = in[i];
    r->n_in += (uint32_t)n;
}

BEAM_RAMFUNC int beam_rs_pull(beam_rs_t *r, float *out, int max_out)
{
    enum { HALF = BEAM_RS_TAPS / 2 };
    const float phase_scale = 1.0f / 33554432.0f;          /* 2^-25: 7 bits select the phase */
    int n = 0;
    while (n < max_out) {
        const uint32_t i = (uint32_t)(r->pos >> 32);
        /* need x[i + HALF] */
        if ((int32_t)(r->n_in - 1u - (i + HALF)) < 0) break;
        const uint32_t frac = (uint32_t)r->pos;
        const uint32_t p = frac >> 25;
        const float fr = (float)(frac & 0x1FFFFFFu) * phase_scale;
        const float *h0 = r->tab[p], *h1 = r->tab[p + 1];
        float acc = 0.0f;
        uint32_t j = i + HALF;
        for (int k = 0; k < BEAM_RS_TAPS; k++, j--) {
            const float h = h0[k] + (h1[k] - h0[k]) * fr;
            acc += h * r->buf[j & (BEAM_RS_FIFO - 1)];
        }
        out[n++] = acc;
        r->pos += r->step;
    }
    return n;
}

void beam_rs_set_eps(beam_rs_t *r, float eps)
{
    r->step = (uint64_t)((double)r->step_nom * (1.0 + (double)eps));
}

float beam_rs_fill(const beam_rs_t *r)
{
    const uint32_t i = (uint32_t)(r->pos >> 32);
    const float frac = (float)(uint32_t)r->pos * (1.0f / 4294967296.0f);
    return (float)(int32_t)(r->n_in - i) - frac;
}

void beam_rate_pi_init(beam_rate_pi_t *pi, float target_fill, uint32_t fs_in, float block_s)
{
    memset(pi, 0, sizeof(*pi));
    pi->target = target_fill;
    pi->fill_f = target_fill;
    pi->kp = 4e-6f;                                         /* crossover fs_in*kp = 0.19 rad/s */
    pi->ki = pi->kp * ((float)fs_in * pi->kp / 4.0f) * block_s;   /* PI zero at w_c / 4 */
    pi->lim = 1e-3f;                                        /* +-1000 ppm */
}

float beam_rate_pi_update(beam_rate_pi_t *pi, float fill)
{
    pi->fill_f += 0.05f * (fill - pi->fill_f);
    const float err = pi->fill_f - pi->target;
    pi->integ += err;
    float eps = pi->kp * err + pi->ki * pi->integ;
    if (eps > pi->lim) { eps = pi->lim; pi->integ -= err; }           /* anti-windup */
    if (eps < -pi->lim) { eps = -pi->lim; pi->integ -= err; }
    pi->eps = eps;
    return eps;
}

/* ================================================================== modulator */

static void mod_build_amp_tab(beam_mod_t *m)
{
    for (int t = 0; t <= BEAM_HALF_P; t++)
        m->amp_tab[t] = sinf(PI_F * (float)t / (float)BEAM_P_CYCLES);
    m->amp_tab[BEAM_HALF_P] = 1.0f;
}

void beam_mod_init(beam_mod_t *m, beam_mod_mode_t mode)
{
    static const float apod[BEAM_N_ZONES] = BEAM_APOD_INIT;
    memset(m, 0, sizeof(*m));
    m->mode = mode;
    m->c = BEAM_CAR_FLOOR;
    m->c_aa = coef_from_tau(BEAM_CAR_ATT_S, (float)BEAM_FS_MOD);
    m->c_ar = coef_from_tau(BEAM_CAR_REL_S, (float)BEAM_FS_MOD);
    m->margin = BEAM_CAR_MARGIN;
    m->floor_ = BEAM_CAR_FLOOR;
    m->fade_on = true;
    m->hold_n = (uint32_t)(BEAM_SILENCE_HOLD_S * (float)BEAM_FS_MOD);
    m->quiet = m->hold_n;
    m->gf = 0.0f;
    m->fade_dn = 1.0f / (BEAM_FADE_OUT_S * (float)BEAM_FS_MOD);
    m->fade_up = 1.0f / (BEAM_FADE_IN_S * (float)BEAM_FS_MOD);
    m->thr = powf(10.0f, BEAM_SILENCE_DBFS / 20.0f);
    m->g = m->g_target = 1.0f;
    m->g_a = coef_from_tau(0.2f, (float)BEAM_FS_MOD);
    float sum = 0.0f;
    for (int z = 0; z < BEAM_N_ZONES; z++) { m->apod[z] = apod[z]; m->a_cap[z] = 1.0f; sum += apod[z]; }
    for (int z = 0; z < BEAM_N_ZONES; z++) m->apod_w[z] = apod[z] / sum;
    m->vbus_scale = 1.0f;
    mod_build_amp_tab(m);
}

void beam_mod_set_gain(beam_mod_t *m, float g_amp) { m->g_target = clampf(g_amp, 0.0f, 1.0f); }

void beam_mod_set_vbus(beam_mod_t *m, float vbus_volts)
{
    /* Amplitude of the bridge fundamental is proportional to VBUS: ask for more theta when the
     * bus is low so the acoustic level does not depend on the PD contract (until theta hits P/2). */
    m->vbus_scale = (vbus_volts > 4.0f) ? (20.0f / vbus_volts) : 1.0f;
}

bool beam_mod_is_silent(const beam_mod_t *m) { return m->gf <= 0.0f; }

/* largest t in [0, P/2-1] with amp_tab[t] <= a */
static inline int amp_floor(const float *tab, float a)
{
    int lo = 0, hi = BEAM_HALF_P - 1;
    if (a >= tab[hi]) return hi;
    while (lo < hi) {                       /* invariant: tab[lo] <= a (a >= 0 = tab[0]) */
        const int mid = (lo + hi + 1) >> 1;
        if (tab[mid] <= a) lo = mid; else hi = mid - 1;
    }
    return lo;
}

BEAM_RAMFUNC void beam_mod_process(beam_mod_t *m, const float *s_in, beam_frame_t *fr, int n)
{
    enum { D = BEAM_MOD_LOOKAHEAD, W = BEAM_MOD_LOOKAHEAD + 1, B = 256, DQ = 256 };
    for (int i = 0; i < n; i++) {
        const float s = clampf(s_in[i], -1.0f, 1.0f);
        const float as = fabsf(s);
        const uint32_t nn = m->n;
        m->buf[nn & (B - 1)] = s;

        /* window max of |s| over the last W frames */
        while (m->dq_tail != m->dq_head) {
            int last = (m->dq_tail + DQ - 1) & (DQ - 1);
            if (fabsf(m->buf[m->dq[last] & (B - 1)]) <= as) m->dq_tail = last; else break;
        }
        m->dq[m->dq_tail] = nn;
        m->dq_tail = (m->dq_tail + 1) & (DQ - 1);
        while ((uint32_t)(nn - m->dq[m->dq_head]) >= (uint32_t)W) m->dq_head = (m->dq_head + 1) & (DQ - 1);
        const float pk = fabsf(m->buf[m->dq[m->dq_head] & (B - 1)]);
        const float sd = (nn >= D) ? m->buf[(nn - D) & (B - 1)] : 0.0f;

        /* adaptive carrier: c >= margin * |s| over the look-ahead, slow release */
        const float ct = clampf(m->margin * pk, m->floor_, 1.0f);
        m->c += (ct > m->c ? m->c_aa : m->c_ar) * (ct - m->c);

        float e2;
        switch (m->mode) {
        case BEAM_MOD_SRAM: e2 = 0.5f * (1.0f + sd); break;
        case BEAM_MOD_DSB: { const float e = (1.0f + 0.8f * sd) / 1.8f; e2 = e * e; } break;
        default: e2 = 0.5f * (m->c + sd); break;
        }
        e2 = clampf(e2, 0.0f, 1.0f);

        /* silence fade-out after SILENCE_HOLD_S, fade-in on the undelayed signal (look-ahead) */
        if (m->fade_on) {
            m->quiet = (as >= m->thr) ? 0u : m->quiet + 1u;
            if (m->quiet < m->hold_n) m->gf = fminf(1.0f, m->gf + m->fade_up);
            else m->gf = fmaxf(0.0f, m->gf - m->fade_dn);
        } else {
            m->gf = 1.0f;
        }
        m->g += m->g_a * (m->g_target - m->g);
        const float E = sqrtf(e2) * m->gf * m->g;
        fr[i].env = E;

        /* apodization + predistortion + joint rounding over the zones (on-axis sum) */
        int tf[BEAM_N_ZONES];
        float dz[BEAM_N_ZONES];
        float r = 0.0f;
        for (int z = 0; z < BEAM_N_ZONES; z++) {
            const float a = clampf(m->apod[z] * E * m->vbus_scale, 0.0f, m->a_cap[z]);
            const int t = amp_floor(m->amp_tab, a);
            tf[z] = t;
            r += m->apod_w[z] * (a - m->amp_tab[t]);
            dz[z] = m->apod_w[z] * (m->amp_tab[t + 1] - m->amp_tab[t]);
        }
        int best = 0;
        float best_err = fabsf(r);
        for (int msk = 1; msk < (1 << BEAM_N_ZONES); msk++) {
            float d = 0.0f;
            for (int z = 0; z < BEAM_N_ZONES; z++) if (msk & (1 << z)) d += dz[z];
            const float err = fabsf(r - d);
            if (err < best_err) { best_err = err; best = msk; }
        }
        for (int z = 0; z < BEAM_N_ZONES; z++)
            fr[i].theta[z] = (uint16_t)(tf[z] + ((best >> z) & 1));
        m->n = nn + 1;
    }
}

/* ================================================================== PIO leg words */

void beam_legs_init(beam_legs_t *l)
{
    static const int16_t trim[BEAM_N_ZONES] = BEAM_TRIM_INIT;
    memset(l, 0, sizeof(*l));
    for (int z = 0; z < BEAM_N_ZONES; z++) l->trim[z] = trim[z];
}

void beam_legs_prime(beam_legs_t *l, const beam_frame_t *f0)
{
    for (int z = 0; z < BEAM_N_ZONES; z++) {
        const int32_t th = f0->theta[z];
        l->e_prev[2 * z] = l->trim[z] + (th + 1) / 2;
        l->e_prev[2 * z + 1] = l->trim[z] - th / 2;
    }
    l->primed = true;
}

static inline int32_t floor_div2(int32_t d) { return d >= 0 ? d / 2 : -((-d + 1) / 2); }

BEAM_RAMFUNC void beam_legs_words(beam_legs_t *l, const beam_frame_t *fr, int n, uint32_t *words)
{
    if (!l->primed && n > 0) beam_legs_prime(l, &fr[0]);
    for (int k = 0; k < n; k++) {
        for (int z = 0; z < BEAM_N_ZONES; z++) {
            const int32_t th = fr[k].theta[z];
            const int32_t e[2] = { l->trim[z] + (th + 1) / 2, l->trim[z] - th / 2 };
            for (int leg = 0; leg < 2; leg++) {
                const int idx = 2 * z + leg;
                const int32_t d = e[leg] - l->e_prev[idx];
                const int32_t hi = BEAM_HALF_P + floor_div2(d);
                const int32_t lo = BEAM_HALF_P + d - floor_div2(d);
                words[k * BEAM_N_LEGS + idx] = ((uint32_t)(hi - BEAM_PIO_LOOP_OVERHEAD) & 0xFFFFu) |
                                               (((uint32_t)(lo - BEAM_PIO_LOOP_OVERHEAD) & 0xFFFFu) << 16);
                l->e_prev[idx] = e[leg];
            }
        }
    }
}

uint32_t beam_legs_initial_delay(const beam_legs_t *l, int leg)
{
    /* Preamble: "out x,32 side 0 ; jmp x-- ini side 0" lasts x + 2 cycles, then the first rising
     * edge. A base of P/4 keeps every leg's offset positive (e_B >= trim - P/4). */
    return (uint32_t)(BEAM_P_CYCLES / 4 + l->e_prev[leg] - BEAM_PIO_LOOP_OVERHEAD);
}

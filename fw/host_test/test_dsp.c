/*
 * Host test: run the portable C DSP (fw/common/dsp) on the vectors written by sim/gen_vectors.py
 * and compare every stage with the Python reference (sim/beam_sim/dsp.py).
 *
 *   front   : input stage + limiter at 48 kHz      (float32 vs float64 reference)
 *   s       : adaptive resampler output at 40 kHz
 *   E       : modulator envelope (adaptive carrier, fade)
 *   theta   : per-zone leg phase difference, sysclk cycles (joint zone rounding)
 *   words   : the 8 PIO words per frame
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "beam_dsp.h"

#ifndef VEC_DIR
#define VEC_DIR "vectors"
#endif

static void *load(const char *name, size_t *n_bytes)
{
    char path[512];
    snprintf(path, sizeof path, "%s/%s", VEC_DIR, name);
    FILE *f = fopen(path, "rb");
    if (!f) { fprintf(stderr, "cannot open %s (run sim/gen_vectors.py)\n", path); exit(2); }
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    void *p = malloc((size_t)sz);
    if (fread(p, 1, (size_t)sz, f) != (size_t)sz) { fprintf(stderr, "short read %s\n", path); exit(2); }
    fclose(f);
    *n_bytes = (size_t)sz;
    return p;
}

static int failures;

static void check(const char *what, double val, double lim)
{
    const int ok = val <= lim;
    printf("  %-44s %12.3e  (limit %.1e)  %s\n", what, val, lim, ok ? "ok" : "FAIL");
    if (!ok) failures++;
}

static double max_abs_diff(const float *a, const float *b, size_t n, size_t skip)
{
    double m = 0;
    for (size_t i = skip; i < n; i++) { double d = fabs((double)a[i] - (double)b[i]); if (d > m) m = d; }
    return m;
}

int main(void)
{
    size_t nb;
    const float *in = load("in_f32.bin", &nb);
    const size_t n_in = nb / sizeof(float);
    const float *ref_front = load("front_f32.bin", &nb);
    const float *ref_s = load("s_f32.bin", &nb);
    const size_t n_mod_ref = nb / sizeof(float);
    const float *ref_E = load("E_f32.bin", &nb);
    const int32_t *ref_th = load("theta_i32.bin", &nb);
    const uint32_t *ref_w = load("words_u32.bin", &nb);

    printf("beam DSP host test: %zu input samples, %zu reference frames\n", n_in, n_mod_ref);

    /* ---- front end, processed in I2S-sized blocks of 48 samples (1 ms) like the firmware */
    static beam_front_t fe;
    beam_front_init(&fe, 48000);
    float *front = malloc(n_in * sizeof(float));
    for (size_t i = 0; i < n_in; i += 48) {
        int n = (int)((n_in - i) < 48 ? (n_in - i) : 48);
        beam_front_process(&fe, in + i, front + i, n);
    }
    check("front: max |C - Py| (full scale 1.0)", max_abs_diff(front, ref_front, n_in, 0), 2e-3);

    /* ---- resampler fed from the *reference* front output so its error is isolated */
    static beam_rs_t rs;
    beam_rs_init(&rs, 48000, 40000);
    float *s = malloc((n_mod_ref + 64) * sizeof(float));
    size_t n_s = 0;
    for (size_t i = 0; i < n_in; i += 48) {
        int n = (int)((n_in - i) < 48 ? (n_in - i) : 48);
        beam_rs_push(&rs, ref_front + i, n);
        n_s += (size_t)beam_rs_pull(&rs, s + n_s, (int)(n_mod_ref + 64 - n_s));
    }
    printf("  resampler produced %zu frames (reference %zu; the tail waits for future input)\n", n_s, n_mod_ref);
    const size_t n_cmp = n_s < n_mod_ref ? n_s : n_mod_ref;
    check("resampler: max |C - Py|", max_abs_diff(s, ref_s, n_cmp, 0), 5e-4);
    if (n_mod_ref - n_cmp > 40) { printf("  too few resampler frames\n"); failures++; }

    /* ---- modulator + legs fed from the reference s (isolates the stage) */
    static beam_mod_t mod;
    beam_mod_init(&mod, BEAM_MOD_SRAM_ADAPTIVE);
    static beam_legs_t legs;
    beam_legs_init(&legs);
    beam_frame_t *fr = malloc(n_mod_ref * sizeof(beam_frame_t));
    uint32_t *w = malloc(n_mod_ref * BEAM_N_LEGS * sizeof(uint32_t));
    for (size_t k = 0; k < n_mod_ref; k += 40) {
        int n = (int)((n_mod_ref - k) < 40 ? (n_mod_ref - k) : 40);
        beam_mod_process(&mod, ref_s + k, fr + k, n);
        beam_legs_words(&legs, fr + k, n, w + k * BEAM_N_LEGS);
    }
    double e_err = 0;
    for (size_t k = 0; k < n_mod_ref; k++) { double d = fabs(fr[k].env - ref_E[k]); if (d > e_err) e_err = d; }
    check("modulator E: max |C - Py|", e_err, 1e-4);

    size_t th_diff = 0, th_big = 0;
    for (size_t k = 0; k < n_mod_ref; k++)
        for (int z = 0; z < BEAM_N_ZONES; z++) {
            int d = abs((int)fr[k].theta[z] - ref_th[k * BEAM_N_ZONES + z]);
            if (d) th_diff++;
            if (d > 1) th_big++;
        }
    /* Joint rounding has many near-ties (which zone takes the +1 is often equally good), so the
     * per-zone theta may differ; it is reported, and the on-axis quality below is the criterion. */
    printf("  theta: %.2f %% of zone-frames differ from Python (%.3f %% by > 1 cycle) -- info\n",
           100.0 * th_diff / (n_mod_ref * BEAM_N_ZONES), 100.0 * th_big / (n_mod_ref * BEAM_N_ZONES));

    /* what matters: the on-axis amplitude after joint rounding is as close to the request as the
     * reference's (requested A_z = apod_z * E, sum weighted by the normalised apodization) */
    double worst_c = 0, ss_c = 0, ss_py = 0;
    for (size_t k = 0; k < n_mod_ref; k++) {
        double want = 0, want_py = 0, got_c = 0, got_py = 0;
        for (int z = 0; z < BEAM_N_ZONES; z++) {
            const double a = (double)mod.apod[z] * fr[k].env, ap = (double)mod.apod[z] * ref_E[k];
            want += mod.apod_w[z] * (a > 1 ? 1 : a);
            want_py += mod.apod_w[z] * (ap > 1 ? 1 : ap);
            got_c += mod.apod_w[z] * sin(M_PI * fr[k].theta[z] / BEAM_P_CYCLES);
            got_py += mod.apod_w[z] * sin(M_PI * ref_th[k * BEAM_N_ZONES + z] / BEAM_P_CYCLES);
        }
        const double ec = fabs(got_c - want), ep = fabs(got_py - want_py);
        ss_c += ec * ec; ss_py += ep * ep;
        if (ec > worst_c) worst_c = ec;
    }
    /* Each side rounds from its own floors, so compare the statistics, not frame by frame. */
    const double rms_c = sqrt(ss_c / n_mod_ref), rms_py = sqrt(ss_py / n_mod_ref);
    printf("  joint rounding rms on-axis error: C %.3e, Python %.3e\n", rms_c, rms_py);
    check("joint rounding: rms error C / Python", rms_c / rms_py, 1.02);
    check("joint rounding: worst on-axis error (x step)", worst_c / (M_PI / BEAM_P_CYCLES), 0.5);

    /* words are a pure function of theta: compare only where theta agreed on this and the previous frame */
    size_t w_bad = 0, w_cmp = 0;
    for (size_t k = 1; k < n_mod_ref; k++) {
        int same = 1;
        for (int z = 0; z < BEAM_N_ZONES; z++)
            if (fr[k].theta[z] != ref_th[k * BEAM_N_ZONES + z] || fr[k - 1].theta[z] != ref_th[(k - 1) * BEAM_N_ZONES + z]) same = 0;
        if (!same) continue;
        for (int l = 0; l < BEAM_N_LEGS; l++) { w_cmp++; if (w[k * BEAM_N_LEGS + l] != ref_w[k * BEAM_N_LEGS + l]) w_bad++; }
    }
    printf("  compared %zu PIO words\n", w_cmp);
    check("PIO words: mismatches", (double)w_bad, 0);

    /* ---- invariants of the drive */
    size_t inv_bad = 0;
    for (size_t k = 0; k < n_mod_ref * BEAM_N_LEGS; k++) {
        uint32_t hi = (w[k] & 0xFFFF) + BEAM_PIO_LOOP_OVERHEAD, lo = (w[k] >> 16) + BEAM_PIO_LOOP_OVERHEAD;
        if (hi < BEAM_HALF_P / 2 || lo < BEAM_HALF_P / 2 || hi > 3 * BEAM_HALF_P / 2 || lo > 3 * BEAM_HALF_P / 2) inv_bad++;
    }
    check("PIO words: half-periods outside P/4..3P/4", (double)inv_bad, 0);

    /* the carrier must be fully off during the long silence and back afterwards */
    const size_t k_sil = (size_t)((0.2 + 0.5 + 0.4 + 0.3 + 1.25) * 40000);
    check("silence: E at end of 1.3 s gap", fr[k_sil].env, 1e-6);

    /* ---- full chain in one go (front -> resampler -> modulator) runs and is finite */
    static beam_front_t fe2; static beam_rs_t rs2; static beam_mod_t m2;
    beam_front_init(&fe2, 48000); beam_rs_init(&rs2, 48000, 40000); beam_mod_init(&m2, BEAM_MOD_SRAM_ADAPTIVE);
    float blk[48], sb[64]; beam_frame_t fb[64]; size_t nan_cnt = 0;
    for (size_t i = 0; i + 48 <= n_in; i += 48) {
        beam_front_process(&fe2, in + i, blk, 48);
        beam_rs_push(&rs2, blk, 48);
        int n = beam_rs_pull(&rs2, sb, 64);
        beam_mod_process(&m2, sb, fb, n);
        for (int j = 0; j < n; j++) if (!isfinite(fb[j].env)) nan_cnt++;
    }
    check("full chain: non-finite envelopes", (double)nan_cnt, 0);

    /* ---- rate PI loop: +100 ppm source settles */
    beam_rate_pi_t pi; beam_rate_pi_init(&pi, 384.0f, 48000, 0.001f);
    double fill = 384.0, eps = 0;
    for (int b = 0; b < 180000; b++) {
        fill += 48000.0 * 0.001 * (100e-6 - eps);
        eps = beam_rate_pi_update(&pi, (float)fill);
    }
    check("rate PI: |eps - 100 ppm| after 180 s (ppm)", fabs(eps * 1e6 - 100.0), 1.0);
    check("rate PI: |fill - target| after 180 s", fabs(fill - 384.0), 1.0);

    printf(failures ? "FAILED (%d)\n" : "all DSP checks passed\n", failures);
    return failures ? 1 : 0;
}

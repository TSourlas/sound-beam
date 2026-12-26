/*
 * Beam audio DSP core -- portable C99, single-precision float (Cortex-M33 FPU on the RP2350).
 *
 *   I2S (fs_in = 48 or 44.1 kHz)                                   carrier frames (40 kHz)
 *   mono -> volume -> HPF 250 Hz + psychoacoustic bass -> pre-emphasis -> limiter
 *        -> adaptive resampler -> [SRAM + adaptive carrier, fade, exposure gain]
 *        -> apodization -> predistortion (theta = 2 asin A) with joint zone rounding
 *        -> PIO words (8 legs)
 *
 * The Python reference in sim/beam_sim/dsp.py implements the same algorithms; the host test in
 * fw/host_test compares the two sample by sample. Every block is allocation-free and runs in
 * place on caller-provided buffers. No block calls into the platform.
 */
#ifndef BEAM_DSP_H
#define BEAM_DSP_H

#include <stdint.h>
#include <stdbool.h>
#include "beam_dsp_types.h"
#include "beam_dsp_coeffs.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BEAM_N_LEGS (2 * BEAM_N_ZONES)

/* ------------------------------------------------------------------ input stage (fs_in) */
typedef struct {
    const beam_bq_coef_t *hpf, *bass_bp, *bass_out, *pe;
    beam_bq_state_t hpf_s[2], bass_bp_s[3], bass_out_s[2], pe_s[3];
    float bass_env, bass_aa, bass_ar, bass_gain;
    bool bass_on, pe_on;
    float volume;                 /* linear, AVRCP absolute volume x user cap, ramped */
    float volume_target, volume_a;
    /* limiter */
    float lim_buf[BEAM_LIM_LOOKAHEAD + 1];
    uint32_t lim_dq[BEAM_LIM_LOOKAHEAD + 2];  /* monotonic deque of sample indices (window max) */
    uint32_t lim_n;
    int lim_head, lim_tail;
    float lim_g, lim_aa, lim_ar;
    uint32_t fs;
} beam_front_t;

void beam_front_init(beam_front_t *f, uint32_t fs_in);
void beam_front_set_volume(beam_front_t *f, float lin);   /* ramped over ~20 ms */
/* in: mono float samples (full scale +-1). out: limited, |out| <= 1. in == out allowed. */
void beam_front_process(beam_front_t *f, const float *in, float *out, int n);
/* Convenience: interleaved int32 I2S frames (L,R; data left-justified) -> mono float. */
void beam_i2s_to_mono(const int32_t *lr, float *mono, int n_frames);

/* ------------------------------------------------------------------ resampler */
#define BEAM_RS_FIFO 1024          /* input history, power of two */
typedef struct {
    const float (*tab)[BEAM_RS_TAPS];
    float buf[BEAM_RS_FIFO];
    uint32_t n_in;                 /* total samples pushed */
    uint64_t pos;                  /* read position, 32.32 fixed point, in input samples */
    uint64_t step_nom, step;       /* fs_in / fs_out in 32.32 */
} beam_rs_t;

void beam_rs_init(beam_rs_t *r, uint32_t fs_in, uint32_t fs_out);
void beam_rs_push(beam_rs_t *r, const float *in, int n);
/* Pull up to max_out output samples; returns how many were produced. */
int beam_rs_pull(beam_rs_t *r, float *out, int max_out);
/* Ratio correction from the FIFO-fill PI loop: step = nominal * (1 + eps). */
void beam_rs_set_eps(beam_rs_t *r, float eps);
/* Input samples buffered beyond the current read position (for the PI loop). */
float beam_rs_fill(const beam_rs_t *r);

typedef struct {
    float kp, ki, integ, fill_f, target, eps, lim;
} beam_rate_pi_t;
void beam_rate_pi_init(beam_rate_pi_t *pi, float target_fill, uint32_t fs_in, float block_s);
float beam_rate_pi_update(beam_rate_pi_t *pi, float fill);   /* once per block; returns eps */

/* ------------------------------------------------------------------ modulator (40 kHz) */
typedef enum { BEAM_MOD_SRAM_ADAPTIVE = 0, BEAM_MOD_SRAM = 1, BEAM_MOD_DSB = 2 } beam_mod_mode_t;

typedef struct {
    beam_mod_mode_t mode;
    float buf[256];                /* delay line, power of two >= BEAM_MOD_LOOKAHEAD + 1 */
    uint32_t dq[256];              /* window-max deque of frame indices */
    uint32_t n;
    int dq_head, dq_tail;
    float c, c_aa, c_ar, margin, floor_;
    /* silence fade */
    uint32_t quiet, hold_n;
    float gf, fade_dn, fade_up, thr;
    bool fade_on;
    /* exposure / power gain on the envelope (amplitude), ramped */
    float g, g_target, g_a;
    float apod[BEAM_N_ZONES];
    float apod_w[BEAM_N_ZONES];    /* normalised apodization for the on-axis joint rounding */
    float a_cap[BEAM_N_ZONES];     /* per-zone amplitude cap (transducer voltage / power limit) */
    /* Predistortion table: fundamental amplitude produced by theta = 0..P/2 cycles. Default
     * sin(pi*theta/P); replaced by a measured, monotone curve after acoustic calibration.
     * The inverse (theta for a wanted amplitude) is a binary search, so the rounding is exact
     * with respect to whatever the table says. */
    float amp_tab[BEAM_HALF_P + 1];
    float vbus_scale;              /* VBUS_nominal / VBUS_measured, applied to the wanted amplitude */
} beam_mod_t;

typedef struct {
    uint16_t theta[BEAM_N_ZONES];  /* leg phase difference, sysclk cycles, 0..P/2 */
    float env;                     /* E after fade and gain (diagnostic / telemetry) */
} beam_frame_t;

void beam_mod_init(beam_mod_t *m, beam_mod_mode_t mode);
void beam_mod_set_gain(beam_mod_t *m, float g_amp);       /* exposure limiter, 0..1, ramped */
void beam_mod_set_vbus(beam_mod_t *m, float vbus_volts);  /* rebuilds the LUT */
void beam_mod_process(beam_mod_t *m, const float *s, beam_frame_t *fr, int n);
bool beam_mod_is_silent(const beam_mod_t *m);             /* carrier faded out completely */

/* ------------------------------------------------------------------ PIO leg words */
typedef struct {
    int32_t e_prev[BEAM_N_LEGS];
    int16_t trim[BEAM_N_ZONES];    /* per-zone phase trim (sysclk cycles) */
    bool primed;
} beam_legs_t;

void beam_legs_init(beam_legs_t *l);
/* Set every leg's starting edge from the first frame (done automatically by the first
 * beam_legs_words call if not called). Call before beam_legs_initial_delay(). */
void beam_legs_prime(beam_legs_t *l, const beam_frame_t *f0);
/* One word per leg per frame: (hi-2) | (lo-2)<<16, see fw/rp2350/src/polar_leg.pio.
 * words[k * BEAM_N_LEGS + leg]; leg = 2*zone + {0:A, 1:B}. */
void beam_legs_words(beam_legs_t *l, const beam_frame_t *fr, int n, uint32_t *words);
/* First-word initial offsets so all legs start at their frame-0 edge (PIO preamble). */
uint32_t beam_legs_initial_delay(const beam_legs_t *l, int leg);

#ifdef __cplusplus
}
#endif
#endif

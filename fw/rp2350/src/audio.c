/*
 * Core 1: hard real-time audio. Nothing else runs on this core and it takes no interrupts.
 *
 * Every 1 ms block (40 carrier frames):
 *   I2S ring (DMA) -> mono/volume/HPF/bass/pre-emphasis/limiter (fs_in) -> adaptive resampler
 *   -> SRAM adaptive-carrier modulator -> joint-rounded theta per zone -> 8 PIO leg words
 *   -> leg rings (8 endless DMA channels feeding PIO0/PIO1).
 * The block is produced when the PIO read pointer is less than LEAD_FRAMES behind the write
 * pointer, so production is paced by the PIO itself (the carrier clock is the master clock).
 * The ESP32's I2S clock is tracked by the PI loop on the resampler FIFO fill.
 */
#include <math.h>
#include <string.h>

#include "array_drive.h"
#include "beam_dsp.h"
#include "hardware/sync.h"
#include "i2s_in.h"
#include "pico/stdlib.h"
#include "shared.h"

#define BLOCK 40u                 /* frames per block = 1 ms */
#define LEAD_FRAMES 160u          /* keep 4 ms of words queued ahead of the PIO */
#define RS_TARGET_FILL 192.0f     /* input samples held in the resampler (4 ms at 48 kHz) */

static beam_front_t s_fe;
static beam_rs_t s_rs;
static beam_mod_t s_mod;
static beam_legs_t s_legs;
static beam_rate_pi_t s_pi;

static float s_mono[I2S_RING_WORDS / 2];
static float s_s[BLOCK + 8];
static beam_frame_t s_fr[BLOCK];
static uint32_t s_words[BLOCK * BEAM_N_LEGS];

static void chain_init(uint32_t fs)
{
    beam_front_init(&s_fe, fs);
    beam_rs_init(&s_rs, fs, BEAM_FS_MOD);
    beam_rate_pi_init(&s_pi, RS_TARGET_FILL, fs, BLOCK / (float)BEAM_FS_MOD);
}

/* test tone / sweep generator replacing the I2S input (calibration from the setup page) */
static void test_input(float *x, int n, uint32_t fs)
{
    static float ph = 0, f = 1000.0f;
    for (int i = 0; i < n; i++) {
        x[i] = 0.25f * sinf(ph);
        ph += 6.2831853f * f / (float)fs;
        if (ph > 6.2831853f) ph -= 6.2831853f;
        if (g_shared.test_mode == 2) { f *= 1.0000150f; if (f > 12000.0f) f = 200.0f; }
    }
}

void core1_audio_main(void)
{
    uint32_t fs = g_shared.fs_in ? g_shared.fs_in : 48000;
    chain_init(fs);
    beam_mod_init(&s_mod, BEAM_MOD_SRAM_ADAPTIVE);
    beam_legs_init(&s_legs);

    /* start the drive with the carrier at zero amplitude (theta = 0 on every zone) */
    beam_frame_t f0;
    memset(&f0, 0, sizeof f0);
    beam_legs_prime(&s_legs, &f0);
    for (uint32_t i = 1; i < LEG_RING_WORDS; i++) {
        uint32_t w[8];
        beam_legs_words(&s_legs, &f0, 1, w);
        array_drive_put(i, w);
    }
    array_drive_start(&f0);
    uint32_t wi = 1 + LEAD_FRAMES;          /* next ring slot to write */
    uint32_t i2s_rd = i2s_in_write_index(); /* start reading at "now" */

    float env_acc = 0, env_pk = 0;
    uint32_t env_n = 0;

    for (;;) {
        /* pace on the PIO: wait until fewer than LEAD_FRAMES words are queued */
        const uint32_t ri = array_drive_read_index();
        const uint32_t queued = (wi - ri) & (LEG_RING_WORDS - 1);
        if (queued >= LEAD_FRAMES) {
            tight_loop_contents();
            continue;
        }
        if (queued < BLOCK) g_shared.late_blocks++;
        const uint32_t t0 = time_us_32();

        /* sample-rate change from the ESP32 (A2DP reconfiguration) */
        if (g_shared.fs_in && g_shared.fs_in != fs) { fs = g_shared.fs_in; chain_init(fs); }
        beam_front_set_volume(&s_fe, g_shared.mute ? 0.0f : g_shared.volume);
        beam_mod_set_gain(&s_mod, g_shared.exposure_gain);
        beam_mod_set_vbus(&s_mod, g_shared.vbus);
        s_mod.margin = g_shared.carrier_margin;

        /* 1. drain the I2S ring into the front end */
        const uint32_t iw = i2s_in_write_index() & ~1u;
        uint32_t nwords = (iw - i2s_rd) & (I2S_RING_WORDS - 1);
        uint32_t nfr = nwords / 2;
        for (uint32_t k = 0; k < nfr; k++) {
            const uint32_t j = (i2s_rd + 2 * k) & (I2S_RING_WORDS - 1);
            s_mono[k] = ((float)g_i2s_ring[j] + (float)g_i2s_ring[j + 1]) * (0.5f / 2147483648.0f);
        }
        i2s_rd = (i2s_rd + 2 * nfr) & (I2S_RING_WORDS - 1);
        if (g_shared.test_mode) test_input(s_mono, (int)nfr, fs);
        beam_front_process(&s_fe, s_mono, s_mono, (int)nfr);
        beam_rs_push(&s_rs, s_mono, (int)nfr);

        /* 2. clock-drift loop on the resampler fill, then 40 output frames */
        beam_rs_set_eps(&s_rs, beam_rate_pi_update(&s_pi, beam_rs_fill(&s_rs)));
        int n = beam_rs_pull(&s_rs, s_s, BLOCK);
        if (n < (int)BLOCK) {                       /* source stalled: pad with silence */
            g_shared.underruns++;
            for (int k = n; k < (int)BLOCK; k++) s_s[k] = 0.0f;
        }

        /* 3. modulate, predistort, PIO words */
        beam_mod_process(&s_mod, s_s, s_fr, BLOCK);
        beam_legs_words(&s_legs, s_fr, BLOCK, s_words);
        for (uint32_t k = 0; k < BLOCK; k++) array_drive_put(wi + k, &s_words[k * BEAM_N_LEGS]);
        __dmb();
        wi = (wi + BLOCK) & (LEG_RING_WORDS - 1);

        /* 4. telemetry for core 0 (exposure / power / fade state) */
        for (uint32_t k = 0; k < BLOCK; k++) {
            env_acc += s_fr[k].env * s_fr[k].env;
            if (s_fr[k].env > env_pk) env_pk = s_fr[k].env;
        }
        if (++env_n == 100) {
            g_shared.env_rms = sqrtf(env_acc / (100.0f * BLOCK));
            g_shared.env_peak = env_pk;
            env_acc = env_pk = 0;
            env_n = 0;
        }
        g_shared.silent = beam_mod_is_silent(&s_mod);
        g_shared.rate_eps = s_pi.eps;
        g_shared.latency_us = (uint32_t)(1e6f * (beam_rs_fill(&s_rs) / (float)fs)) +
                              1000000u * (BEAM_LIM_LOOKAHEAD) / fs +
                              1000000u * (BEAM_MOD_LOOKAHEAD + LEAD_FRAMES) / BEAM_FS_MOD;
        g_shared.cycles_per_ms = (time_us_32() - t0) * (SYS_CLK_HZ / 1000000u);
    }
}

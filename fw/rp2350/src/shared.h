/* State shared between core 0 (control) and core 1 (audio). Each field has exactly one writer;
 * 32-bit aligned loads/stores are atomic on the M33, so no locks are needed. */
#ifndef SHARED_H
#define SHARED_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    /* core 0 -> core 1 */
    volatile float volume;          /* linear, from AVRCP x user cap x night mode */
    volatile float exposure_gain;   /* envelope amplitude cap from the ultrasound limiter, 0..1 */
    volatile float vbus;            /* measured VBUS (V) for the predistortion */
    volatile float carrier_margin;  /* adaptive carrier k (clarity setting) */
    volatile uint32_t fs_in;        /* 44100 / 48000 from the ESP32 */
    volatile bool mute;             /* privacy for sound is not a thing; mute = fault / standby */
    volatile bool array_enable;     /* core 0 owns the DRV8876 nSLEEP */
    volatile uint8_t test_mode;     /* 0 off, 1 test tone, 2 carrier sweep */
    /* core 1 -> core 0 */
    volatile bool silent;           /* carrier faded out (core 0 may sleep the bridges) */
    volatile float env_rms;         /* envelope rms over the last 100 ms (power, exposure) */
    volatile float env_peak;
    volatile float rate_eps;        /* resampler ratio correction (clock drift, ppm*1e-6) */
    volatile uint32_t latency_us;   /* I2S in -> PIO out */
    volatile uint32_t underruns;    /* audio FIFO starvation events */
    volatile uint32_t late_blocks;  /* blocks produced with < 1 ms margin */
    volatile uint32_t cycles_per_ms;/* core 1 load: busy cycles per 1 ms block */
} shared_t;

extern shared_t g_shared;

#endif

/* PIO phase-shift drive of the 4 array zones (8 legs) fed by 8 endless ring DMA channels. */
#ifndef ARRAY_DRIVE_H
#define ARRAY_DRIVE_H

#include <stdbool.h>
#include <stdint.h>
#include "beam_dsp.h"
#include "hardware/regs/dma.h"

/* DMA transfer count in ENDLESS mode (RP2350): never completes, count does not decrement. */
#define BEAM_DMA_ENDLESS ((DMA_CH0_TRANS_COUNT_MODE_VALUE_ENDLESS << DMA_CH0_TRANS_COUNT_MODE_LSB) | 1u)

#define LEG_RING_WORDS 256u               /* per leg: 6.4 ms of carrier cycles */
#define LEG_RING_BITS 10u                 /* log2(bytes) for the DMA read ring */

void array_drive_init(void);
/* Start all 8 SMs in sync from frame f0 (sets the initial-offset words). */
void array_drive_start(const beam_frame_t *f0);
void array_drive_stop(void);
/* Index (0..LEG_RING_WORDS-1) of the next word the DMA will read (same for all legs). */
uint32_t array_drive_read_index(void);
/* Write frame words at ring index idx for all legs (8 words from beam_legs_words). */
static inline void array_drive_put(uint32_t idx, const uint32_t *w8);
extern uint32_t g_leg_ring[8][LEG_RING_WORDS];

static inline void array_drive_put(uint32_t idx, const uint32_t *w8)
{
    idx &= LEG_RING_WORDS - 1;
    for (int l = 0; l < 8; l++) g_leg_ring[l][idx] = w8[l];
}

#endif

/* I2S slave input from the ESP32: PIO2 SM0 -> endless DMA into a 1024-word ring (L,R int32). */
#ifndef I2S_IN_H
#define I2S_IN_H
#include <stdint.h>

#define I2S_RING_WORDS 1024u            /* 512 stereo frames = 10.7 ms at 48 kHz */
#define I2S_RING_BITS 12u               /* log2(bytes) */
extern int32_t g_i2s_ring[I2S_RING_WORDS];

void i2s_in_init(void);
/* Word index the DMA writes next (0..I2S_RING_WORDS-1). */
uint32_t i2s_in_write_index(void);
/* Total stereo frames received since start (wraps at 2^32). */
uint32_t i2s_in_frames(void);
#endif

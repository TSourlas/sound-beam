#include "i2s_in.h"
#include "array_drive.h"   /* BEAM_DMA_ENDLESS */

#include "hardware/dma.h"
#include "hardware/pio.h"
#include "i2s_slave_rx.pio.h"
#include "pin_config.h"

int32_t g_i2s_ring[I2S_RING_WORDS] __attribute__((aligned(I2S_RING_WORDS * 4)));
static int s_dma;
static uint32_t s_last_idx, s_wraps;

void i2s_in_init(void)
{
    PIO pio = pio2;
    /* GPIO window already set to PIO2_GPIO_BASE in main(); take whichever state machine is free */
    const uint off = pio_add_program(pio, &i2s_slave_rx_program);
    const uint sm = (uint)pio_claim_unused_sm(pio, true);
    i2s_slave_rx_program_init(pio, sm, off, PIN_I2S_DIN);

    s_dma = dma_claim_unused_channel(true);
    dma_channel_config c = dma_channel_get_default_config((uint)s_dma);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_ring(&c, true, I2S_RING_BITS);
    channel_config_set_dreq(&c, pio_get_dreq(pio, sm, false));
    dma_channel_configure((uint)s_dma, &c, g_i2s_ring, &pio->rxf[sm], BEAM_DMA_ENDLESS, true);
    pio_sm_set_enabled(pio, sm, true);
}

uint32_t i2s_in_write_index(void)
{
    const uintptr_t a = (uintptr_t)dma_hw->ch[s_dma].write_addr;
    return (uint32_t)((a - (uintptr_t)g_i2s_ring) >> 2) & (I2S_RING_WORDS - 1);
}

uint32_t i2s_in_frames(void)
{
    /* called from core 1 only, at least once per ring period */
    const uint32_t idx = i2s_in_write_index();
    if (idx < s_last_idx) s_wraps++;
    s_last_idx = idx;
    return (s_wraps * I2S_RING_WORDS + idx) >> 1;
}

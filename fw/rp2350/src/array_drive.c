#include "array_drive.h"

#include "hardware/dma.h"
#include "hardware/pio.h"
#include "pin_config.h"
#include "polar_leg.pio.h"

/* each ring must be aligned to its size for the DMA read-address ring */
uint32_t g_leg_ring[8][LEG_RING_WORDS] __attribute__((aligned(LEG_RING_WORDS * 4)));

static PIO s_pio[2];
static uint s_off[2];
static int s_dma[8];

static inline PIO leg_pio(int leg) { return s_pio[leg >> 2]; }
static inline uint leg_sm(int leg) { return (uint)(leg & 3); }

void array_drive_init(void)
{
    s_pio[0] = pio0;
    s_pio[1] = pio1;
    for (int p = 0; p < 2; p++) {
        pio_set_gpio_base(s_pio[p], 0);   /* legs live in GPIO 0..31 */
        s_off[p] = pio_add_program(s_pio[p], &polar_leg_program);
        for (uint sm = 0; sm < 4; sm++) pio_sm_claim(s_pio[p], sm);
    }
    for (int l = 0; l < 8; l++) {
        polar_leg_program_init(leg_pio(l), leg_sm(l), s_off[l >> 2], LEG_PIN(l));
        s_dma[l] = dma_claim_unused_channel(true);
    }
}

void array_drive_start(const beam_frame_t *f0)
{
    static beam_legs_t legs;
    beam_legs_init(&legs);
    beam_legs_prime(&legs, f0);

    /* ring[0] = initial delay of each leg; the producer fills 1.. onwards */
    for (int l = 0; l < 8; l++) {
        g_leg_ring[l][0] = beam_legs_initial_delay(&legs, l);
        PIO pio = leg_pio(l);
        uint sm = leg_sm(l);
        pio_sm_set_enabled(pio, sm, false);
        pio_sm_clear_fifos(pio, sm);
        pio_sm_restart(pio, sm);
        pio_sm_exec(pio, sm, pio_encode_jmp(s_off[l >> 2]));

        dma_channel_config c = dma_channel_get_default_config((uint)s_dma[l]);
        channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
        channel_config_set_read_increment(&c, true);
        channel_config_set_write_increment(&c, false);
        channel_config_set_ring(&c, false, LEG_RING_BITS);
        channel_config_set_dreq(&c, pio_get_dreq(pio, sm, true));
        channel_config_set_high_priority(&c, true);
        dma_channel_configure((uint)s_dma[l], &c, &pio->txf[sm], g_leg_ring[l],
                              BEAM_DMA_ENDLESS, false);
    }
    /* start DMA first (fills the 8-deep FIFOs), then all 8 SMs on the same clock edge */
    uint32_t mask = 0;
    for (int l = 0; l < 8; l++) mask |= 1u << s_dma[l];
    dma_start_channel_mask(mask);
    pio_enable_sm_multi_mask_in_sync(pio0, 0, 0x0Fu, 0x0Fu);   /* PIO0 SM0-3 + PIO1 SM0-3 */
}

void array_drive_stop(void)
{
    for (int l = 0; l < 8; l++) {
        pio_sm_set_enabled(leg_pio(l), leg_sm(l), false);
        dma_channel_abort((uint)s_dma[l]);
        /* both legs low: no voltage across the zone */
        pio_sm_exec(leg_pio(l), leg_sm(l), pio_encode_nop() | pio_encode_sideset(1, 0));
    }
}

uint32_t array_drive_read_index(void)
{
    const uintptr_t a = (uintptr_t)dma_hw->ch[s_dma[0]].read_addr;
    return (uint32_t)((a - (uintptr_t)g_leg_ring[0]) >> 2) & (LEG_RING_WORDS - 1);
}

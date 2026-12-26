/*
 * Beam RP2350B firmware entry.
 *   core 0: app (1 kHz loop) + FOC ISR (5 kHz) + UART RX ISRs
 *   core 1: audio engine (I2S in -> DSP -> PIO array drive), no interrupts
 * Runs at the default 150 MHz: 3750 sysclk per 40 kHz carrier period (0.096 deg phase step).
 */
#include "app.h"
#include "array_drive.h"
#include "hardware/pio.h"
#include "hardware/watchdog.h"
#include "i2s_in.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "pin_config.h"
#include "shared.h"

void core1_audio_main(void);

int main(void)
{
    /* the bridges stay asleep (nSLEEP low by pull-down) until app_init and the first audio */
    /* PIO2 carries I2S (GPIO33-35), the encoder SSC (26/28) and the LED (36): window 16..47.
     * The base can only be set while PIO2 has no program loaded, so do it before any init. */
    hard_assert(pio_set_gpio_base(pio2, PIO2_GPIO_BASE) == PICO_OK);
    app_init();
    array_drive_init();
    i2s_in_init();
    multicore_launch_core1(core1_audio_main);
    watchdog_enable(200, true);   /* also the TBYB fallback if a new image hangs */
    app_run();
}

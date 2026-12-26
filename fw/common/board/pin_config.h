/*
 * RP2350B (QFN-80) and ESP32 pin map of the MAIN board. This is the only file that names GPIO numbers.
 * Synced on 2026-12-05 to boards/main (netlist of main.kicad_sch, after the relayout pin swap).
 * The board wins: if the layout swaps pins, change this
 * file to match and keep these rules:
 *   - I2S_DIN, I2S_BCLK, I2S_LRCK on three CONSECUTIVE GPIOs in that order (PIO 'wait pin' and
 *     'in pins' are relative to one base pin).
 *   - Each PIO block sees a 32-GPIO window (GPIO base 0 -> GPIO 0..31, or 16 -> 16..47):
 *       PIO0 + PIO1: the 8 array legs, window base 0 (PIO_LEGS_GPIO_BASE).
 *       PIO2: I2S in, encoder SSC (SCK, DATA) and LED data, window base 16 (PIO2_GPIO_BASE).
 *     Every pin of a group must lie inside its block's window.
 *   - The 6 motor phase pins on 6 different PWM slice channels (slice = (gpio / 2) mod 8 for
 *     GPIO 0..31, slices 8..11 for GPIO 32..47).
 *   - ADC only on GPIO 40..47.
 *   - Each link's TX/RX on pins that have that UART's TX/RX function, primary or UART_AUX (links.c uses
 *     UART_FUNCSEL_NUM): UART1 TX/RX on 38/39 (aux) for the ESP32, UART0 TX/RX on 0/1 for the Luckfox here.
 *     ESP_LINK_UART / VIS_LINK_UART below name the RP2350 UART instance of each link.
 *   - I2C1 SDA/SCL on pins that have that function (30/31 here).
 */
#ifndef PIN_CONFIG_H
#define PIN_CONFIG_H

/* ---- ESP32 link: RP2350 UART1 <-> ESP32 UART0 (also the ESP32 ROM flashing port) */
#define ESP_LINK_UART       1   /* RP2350 UART instance of the ESP32 link */
#define PIN_ESP_UART_TX    38   /* net ESP_RXD: RP2350 UART1 TX (UART_AUX function) -> ESP32 RXD0 (IO3) */
#define PIN_ESP_UART_RX    39   /* net ESP_TXD: RP2350 UART1 RX (UART_AUX function) <- ESP32 TXD0 (IO1) */
#define PIN_ESP_EN         23   /* open-drain, ESP32 EN (reset) */
#define PIN_ESP_IO0        22   /* open-drain, ESP32 GPIO0 (download mode) */
#define PIN_ESP_IRQ        37   /* from ESP32 IO13 */

/* ---- Luckfox link (RP2350 UART0, 1 k series) through the J402 jumper */
#define VIS_LINK_UART       0   /* RP2350 UART instance of the Luckfox link */
#define PIN_VIS_UART_TX     0   /* net LF_RXD: RP2350 UART0 TX */
#define PIN_VIS_UART_RX     1   /* net LF_TXD: RP2350 UART0 RX */
#define PIN_VIS_NRST       20   /* Luckfox reset through a 2N7002 */
#define PIN_VIS_PWR_EN     21   /* Luckfox 5 V load switch, high = on (hard privacy / power-down) */

/* ---- Array drive: 4 zones x 2 legs (DRV8876 IN1/IN2 in independent half-bridge mode) */
#define PIN_LEG_BASE        8   /* Z1A=8 Z1B=9 Z2A=10 Z2B=11 Z3A=12 Z3B=13 Z4A=14 Z4B=15 */
#define PIN_ARRAY_NSLEEP    7   /* all 4 array DRV8876 nSLEEP */
#define PIN_ARRAY_NFAULT    6   /* wired-OR nFAULT, 10 k pull-up */
#define PIO_LEGS_GPIO_BASE  0

/* ---- Gimbal motors: 2 x DRV8876 per motor, 3 half-bridges used, phase-correct PWM 40 kHz */
#define PIN_PAN_U          16   /* slice 0A */
#define PIN_PAN_V          17   /* slice 0B */
#define PIN_PAN_W          18   /* slice 1A */
#define PIN_TILT_U          4   /* slice 2A */
#define PIN_TILT_V          3   /* slice 1B */
#define PIN_TILT_W          5   /* slice 2B */
#define PIN_MOT_NSLEEP      2
#define PIN_MOT_NFAULT     27   /* wired-OR nFAULT, 10 k pull-up */

/* ---- PIO2 group (window base 16): I2S in, encoder SSC, LED data */
#define PIO2_GPIO_BASE     16
/* I2S from the ESP32 (ESP32 is master) -- must be consecutive */
#define PIN_I2S_DIN        33
#define PIN_I2S_BCLK       34   /* = DIN + 1 */
#define PIN_I2S_LRCK       35   /* = DIN + 2 */
/* TLE5012B x2, SSC (3-wire, shared SCK/DATA, separate CS) */
#define PIN_ENC_CS_TILT    25
#define PIN_ENC_SCK        26
#define PIN_ENC_DATA       28   /* one bidirectional pin, 470 ohm series on MAIN, 10 k pull-up on the bus */
#define PIN_ENC_CS_PAN     29
/* Status LEDs on BASE (SK6812, through the FFCs) */
#define PIN_LED_DIN        36
/* MAIN (Q500) and BASE (Q2) each invert the LED data with a 2N7002 level shifter, so the two cancel:
 * 0 = send normal data. Set to 1 only if one of the two stages is removed from the boards. */
#define LED_DIN_INVERT      0

/* ---- Sensors */
#define PIN_IR_EN          24   /* IR LED string low-side switch (IR_LED_K), high = on */
#define PIN_I2C_SDA        30   /* I2C1: accelerometer on YOKE (0x19), 2.2 k pull-ups on MAIN */
#define PIN_I2C_SCL        31
#define PIN_ACC_INT        32

/* ---- ADC (GPIO 40..47 on RP2350B) */
#define PIN_ADC_VBUS       40   /* VBUS20 divider 100k/10k */
#define PIN_ADC_ARRAY_I    41   /* 4 array DRV8876 IPROPI summed into 1 k + 1 uF */
#define PIN_ADC_MOT_I      42   /* motor IPROPI sum, 1 k + 100 nF */
#define PIN_ADC_BTN        43   /* BTN_ADC resistor ladder from BASE, 1 k + 100 nF */
#define PIN_ADC_NTC        44   /* 10 k NTC near the array bridges / inductors */
#define PIN_ADC_USB_VBUS   45   /* service USB-C VBUS divider 10k/15k */
#define PIN_ADC_PROBE      46   /* calibration probe input (J505 tip) */
#define ADC_CH(pin)        ((pin) - 40)

/* ---- derived */
#define N_LEGS 8
#define LEG_PIN(leg)       (PIN_LEG_BASE + (leg))

#if PIN_I2S_BCLK != PIN_I2S_DIN + 1 || PIN_I2S_LRCK != PIN_I2S_DIN + 2
#error "I2S pins must be consecutive: DIN, BCLK, LRCK"
#endif
#if PIN_LEG_BASE < PIO_LEGS_GPIO_BASE || PIN_LEG_BASE + N_LEGS > PIO_LEGS_GPIO_BASE + 32
#error "array legs outside the PIO0/PIO1 GPIO window"
#endif
#define PIN_IN_PIO2_WINDOW(p) ((p) >= PIO2_GPIO_BASE && (p) < PIO2_GPIO_BASE + 32)
#if !(PIN_IN_PIO2_WINDOW(PIN_I2S_DIN) && PIN_IN_PIO2_WINDOW(PIN_I2S_LRCK) && PIN_IN_PIO2_WINDOW(PIN_ENC_SCK) && \
      PIN_IN_PIO2_WINDOW(PIN_ENC_DATA) && PIN_IN_PIO2_WINDOW(PIN_LED_DIN))
#error "a PIO2 pin (I2S, encoder SSC, LED) is outside the PIO2 GPIO window"
#endif

#if ESP_LINK_UART == VIS_LINK_UART || ESP_LINK_UART > 1 || VIS_LINK_UART > 1
#error "the ESP32 and Luckfox links need the two different RP2350 UARTs"
#endif

/* =====================================================================================
 * ESP32-WROOM-32U side (boards/main netlist, U3)
 * ===================================================================================== */
#define ESP_PIN_I2S_BCLK   26   /* -> RP2350 PIN_I2S_BCLK, 33 ohm series */
#define ESP_PIN_I2S_LRCK   32   /* -> RP2350 PIN_I2S_LRCK */
#define ESP_PIN_I2S_DOUT   22   /* -> RP2350 PIN_I2S_DIN */
/* Link on the ESP32's UART0 so the RP2350 can also flash the ESP32 through its ROM loader.
 * The console must be off UART0 (sdkconfig.defaults: CONFIG_ESP_CONSOLE_NONE). The ROM still prints a
 * few lines at reset; the link framing (CRC) discards them. */
#define ESP_LINK_UART_NUM   0
#define ESP_PIN_LINK_TX     1   /* TXD0 -> RP2350 PIN_ESP_UART_RX */
#define ESP_PIN_LINK_RX     3   /* RXD0 <- RP2350 PIN_ESP_UART_TX */
#define ESP_PIN_IRQ        13   /* -> RP2350 PIN_ESP_IRQ */
/* Fallback RP2350 programming over SWD (if the in-app A/B update is unusable): */
#define ESP_PIN_RP_SWCLK   18   /* -> RP2350 SWCLK (via 100 R) */
#define ESP_PIN_RP_SWDIO   19   /* <-> RP2350 SWDIO (via 100 R) */
#define ESP_PIN_RP_RUN     23   /* open-drain -> RP2350 RUN */

#endif

/*
 * Core 0 application: system state machine, tracking, ultrasound exposure limiter, power,
 * sensors, buttons and LED, link handling. Runs a 1 kHz cooperative loop; the FOC ISR (5 kHz)
 * and UART RX ISRs are the only interrupts on this core. Core 1 is the audio engine (audio.c).
 */
#include "app.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "array_drive.h"
#include "beam_accel.h"
#include "beam_motion.h"
#include "beam_proto.h"
#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/flash.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/pio.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "links.h"
#include "motors.h"
#include "ota.h"
#include "pico/stdlib.h"
#include "pin_config.h"
#include "shared.h"
#include "ws2812.pio.h"

#define FW_MAJOR 0
#define FW_MINOR 1
#define FW_PATCH 0

/* ---------------------------------------------------------------- exposure model
 * On-axis 40 kHz SPL with full drive (E = 1), from sim/out/results.json 'levels': surface
 * level 144 dB, Rayleigh distance 2.4 m (aperture 0.0205 m^2), 140 dB at 2 m. Inside the
 * Rayleigh distance the on-axis level stays near the surface level (minus absorption); beyond
 * it falls 6 dB per doubling. Replace with a measurement (calibrated 1/4" mic, 40 kHz band)
 * before release. */
#define US_SPL_NEAR_FULL_DB 144.0f
#define US_RAYLEIGH_M 2.4f
#define US_ABSORB_DB_PER_M 1.3f
#define US_DIST_DEFAULT_M 0.6f            /* unknown distance (privacy, nobody seen): assume close */
#define US_DIST_MIN_M 0.4f
#define US_RELEASE_DB_PER_S 3.0f

/* ---------------------------------------------------------------- persisted config */
/* The low word is the layout version of this sector. 2: motor_cal_t gained mech_sign and
 * mech_calibrated (2026-12-05). A sector with another version is replaced by the defaults, so
 * both calibrations are asked for again. */
#define CFG_MAGIC 0xBEA30002u
typedef struct {
    uint32_t magic;
    motor_cal_t mot[2];
    beam_esp_settings_t settings;
    uint8_t mount_override;
    uint8_t pad[3];
    uint32_t crc;
} config_t;

static config_t s_cfg;

/* Config: last 4 KB sector of the flash, outside both image slots (see partitions.json). */
#define CFG_FLASH_OFS (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)

static uint32_t cfg_crc(const config_t *c)
{
    const uint8_t *p = (const uint8_t *)c;
    uint32_t h = 2166136261u;                         /* FNV-1a, integrity only */
    for (size_t i = 0; i < offsetof(config_t, crc); i++) h = (h ^ p[i]) * 16777619u;
    return h;
}

static void cfg_defaults(config_t *c)
{
    memset(c, 0, sizeof *c);
    c->magic = CFG_MAGIC;
    c->settings.version = 1;
    c->settings.vol_cap_pct = 80;
    c->settings.clarity = 1;
    c->settings.us_limit_db = BEAM_US_DEFAULT_DB;
    c->settings.us_boost_db = BEAM_US_BOOST_DB;
    c->settings.led_level = 64;
    for (int i = 0; i < 2; i++) { c->mot[i].foc.pole_pairs = 11; c->mot[i].foc.dir = 1; }
    /* direction of the two encoders from the geometry (beam_axis.h); the aim calibration measures it */
    c->mot[AX_PAN].mech_sign = BEAM_PAN_MECH_SIGN_DEFAULT;
    c->mot[AX_TILT].mech_sign = BEAM_TILT_MECH_SIGN_DEFAULT;
}

static void cfg_load(void)
{
    /* Raw READ (0x03) of the physical sector: with A/B partitions the XIP window is address-
     * translated to the running slot, so the config sector is not visible through XIP. */
    static uint8_t tx[4 + sizeof(config_t)], rx[4 + sizeof(config_t)];
    memset(tx, 0, sizeof tx);
    tx[0] = 0x03;
    tx[1] = (uint8_t)(CFG_FLASH_OFS >> 16);
    tx[2] = (uint8_t)(CFG_FLASH_OFS >> 8);
    tx[3] = (uint8_t)CFG_FLASH_OFS;
    const uint32_t irq = save_and_disable_interrupts();
    flash_do_cmd(tx, rx, sizeof tx);
    restore_interrupts(irq);
    config_t f;
    memcpy(&f, rx + 4, sizeof f);
    if (f.magic == CFG_MAGIC && f.crc == cfg_crc(&f)) s_cfg = f;
    else cfg_defaults(&s_cfg);
}

static void cfg_save(void)
{
    static uint8_t page[FLASH_PAGE_SIZE * 2];
    _Static_assert(sizeof(config_t) <= sizeof page, "config too big");
    s_cfg.crc = cfg_crc(&s_cfg);
    memset(page, 0xFF, sizeof page);
    memcpy(page, &s_cfg, sizeof s_cfg);
    /* core 1 runs from SRAM (copy_to_ram), so only core 0 needs to keep off the flash */
    const uint32_t irq = save_and_disable_interrupts();
    flash_range_erase(CFG_FLASH_OFS, FLASH_SECTOR_SIZE);
    flash_range_program(CFG_FLASH_OFS, page, sizeof page);
    restore_interrupts(irq);
}

/* ---------------------------------------------------------------- state */
static struct {
    uint8_t sys, trk;
    uint16_t faults;
    uint32_t t_ms;
    /* audio / ESP */
    beam_esp_audio_t audio;
    bool esp_seen;
    float vol_lin;
    /* vision */
    beam_vis_track_t vt;
    beam_vis_status_t vs;
    uint32_t vt_ms;
    uint32_t owner_seen_ms;
    bool vis_seen;
    float owner_dist_m;
    bool ir_on;
    uint32_t dark_ms;
    uint8_t enrol_shots;
    /* motion */
    beam_aim_t aim;
    beam_gravity_t grav;
    float hist_pan[64], hist_tilt[64];        /* 100 Hz head-angle history for capture-time lookup */
    uint32_t hist_n;
    /* exposure */
    float us_gain_db;                          /* <= 0 */
    float us_db_est;
    float pwr_gain_db;                         /* PD-contract power limiter, <= 0 */
    /* power */
    float vbus, array_w, temp_c;
    uint32_t silent_ms;
    /* UI */
    uint8_t btn_raw, btn;
    uint32_t btn_ms;
    bool btn_long_sent, btn_vlong_sent;
    uint32_t led_rgb;
    /* calibration */
    bool motors_on;
    uint8_t aim_step;                          /* 0 idle, else the last beam_aim_cal_step done */
    float aim_zero[2];                         /* raw encoder angles taken at AIM_CAL_ZERO */
} S;

shared_t g_shared;

/* ---------------------------------------------------------------- helpers */
static float clampf(float x, float a, float b) { return x < a ? a : (x > b ? b : x); }
static float db2lin(float db) { return powf(10.0f, db / 20.0f); }
static float lin2db(float x) { return 20.0f * log10f(x > 1e-9f ? x : 1e-9f); }

static void send_event(uint8_t ev, uint8_t a0, uint8_t a1)
{
    const beam_rp_event_t e = {ev, a0, a1, 0};
    links_send(LINK_ESP, MSG_RP_EVENT, &e, sizeof e);
}

/* ---------------------------------------------------------------- calibration state */
static bool cal_ready(void)
{
    for (int ax = 0; ax < 2; ax++)
        if (!s_cfg.mot[ax].calibrated || !s_cfg.mot[ax].mech_calibrated) return false;
    return true;
}

static void send_cal(uint8_t what, uint8_t err)
{
    uint8_t f = 0;
    if (s_cfg.mot[AX_PAN].calibrated) f |= CAL_F_PAN_ELEC;
    if (s_cfg.mot[AX_TILT].calibrated) f |= CAL_F_TILT_ELEC;
    if (s_cfg.mot[AX_PAN].mech_calibrated) f |= CAL_F_PAN_AIM;
    if (s_cfg.mot[AX_TILT].mech_calibrated) f |= CAL_F_TILT_AIM;
    if (s_cfg.mot[AX_PAN].mech_sign < 0) f |= CAL_F_PAN_NEG;
    if (s_cfg.mot[AX_TILT].mech_sign < 0) f |= CAL_F_TILT_NEG;
    const beam_rp_event_t e = {EV_CAL, what, err, f};
    links_send(LINK_ESP, MSG_RP_EVENT, &e, sizeof e);
}

static void set_state(uint8_t st)
{
    if (st == S.sys) return;
    S.sys = st;
    send_event(EV_STATE, st, 0);
}

static void fault(uint16_t bit)
{
    if (S.faults & bit) return;
    S.faults |= bit;
    send_event(EV_FAULT, (uint8_t)bit, (uint8_t)(bit >> 8));
}

/* ---------------------------------------------------------------- sensors */
static uint16_t adc_ch(uint pin)
{
    adc_select_input(ADC_CH(pin));
    return adc_read();
}

/* I2C1 register access for beam_accel (the accelerometer is the only device on the bus) */
static beam_accel_t s_acc;

static bool acc_bus_read(void *ctx, uint8_t reg, uint8_t *buf, size_t n)
{
    (void)ctx;
    return i2c_write_timeout_us(i2c1, BEAM_ACCEL_I2C_ADDR, &reg, 1, true, 2000) == 1 &&
           i2c_read_timeout_us(i2c1, BEAM_ACCEL_I2C_ADDR, buf, n, false, 2000) == (int)n;
}

static bool acc_bus_write(void *ctx, uint8_t reg, uint8_t val)
{
    (void)ctx;
    const uint8_t b[2] = {reg, val};
    return i2c_write_timeout_us(i2c1, BEAM_ACCEL_I2C_ADDR, b, 2, false, 2000) == 2;
}

static void sensors_init(void)
{
    adc_init();
    const uint pins[] = {PIN_ADC_VBUS, PIN_ADC_ARRAY_I, PIN_ADC_BTN, PIN_ADC_NTC, PIN_ADC_MOT_I};
    for (unsigned i = 0; i < sizeof pins / sizeof pins[0]; i++) adc_gpio_init(pins[i]);

    i2c_init(i2c1, 400000);
    gpio_set_function(PIN_I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(PIN_I2C_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(PIN_I2C_SDA);
    gpio_pull_up(PIN_I2C_SCL);
    /* YOKE accelerometer: MSKSEMI LIS2DW12TR-MS (WHO_AM_I 0x11, LIS2DH-style map); ST LIS2DH12 and
     * LIS2DW12 are accepted too. Identification and register maps are in beam_accel.c. The part needs
     * about 1 ms after power-up and then loads its trim, so try a few times before raising the fault. */
    static const beam_accel_bus_t bus = {acc_bus_read, acc_bus_write, NULL};
    bool ok = false;
    for (int i = 0; i < 5 && !ok; i++) {
        if (i) sleep_ms(5);
        ok = beam_accel_init(&s_acc, &bus);
    }
    if (!ok) fault(FLT_ACCEL);
}

/* Acceleration in hub axes (X to the right arm, Y forward, Z up). */
static bool accel_read(float g[3])
{
    float raw[3];
    if (!beam_accel_read(&s_acc, raw)) return false;
    /* YOKE is mounted parts-up since the 2026-12-05 layout, U2 at 0 deg with pin 1 top-left in KiCad.
     * Datasheet page 3: sensor +X points to the pin 1-4 side (unit left), +Y to the INT1/INT2 side
     * (unit rear), +Z out of the top (up). So hub X = -X, hub Y = -Y, hub Z = +Z, no swap:
     * BEAM_ACC_AXIS_SIGN = {-1, -1, +1} (beam_axis.c). Standing upright the part reads +1 g on Z. */
    beam_acc_sensor_to_hub(raw, g);
    return true;
}

/* VBUS divider 100k/10k, 3.3 V ref, 12 bit */
static float vbus_volts(uint16_t raw) { return (float)raw * (3.3f / 4096.0f) * 11.0f; }
/* DRV8876 IPROPI: 1000 uA/A (A_IPROPI); 4 outputs summed into 1k -> 1 V per A total */
static float array_amps(uint16_t raw) { return (float)raw * (3.3f / 4096.0f); }
/* NTC 10k B3950 to GND, 10k pull-up to 3.3 V */
static float ntc_celsius(uint16_t raw)
{
    const float r = 10000.0f * (float)raw / (4096.0f - (float)raw + 0.5f);
    return 1.0f / (1.0f / 298.15f + logf(r / 10000.0f) / 3950.0f) - 273.15f;
}

/* ---------------------------------------------------------------- buttons + LED */
/* BASE button ladder: levels in btn_decode() */
enum { BTN_NONE = 0, BTN_VOLDN = 1, BTN_MAIN = 2, BTN_VOLUP = 3 };
static uint8_t btn_decode(uint16_t raw)
{
    /* BASE ladder, 12-bit ADC at 3.3 V:
     * VOL- 0.59 V (732), MAIN 1.11 V (1378), VOL+ 1.65 V (2048), none 3.3 V (4095).
     * Thresholds at the midpoints. Two-button combos sit ~52 mV apart and are not decoded. */
    if (raw < 400) return BTN_NONE;     /* below any single press: fault/combo, ignore */
    if (raw < 1055) return BTN_VOLDN;
    if (raw < 1713) return BTN_MAIN;
    if (raw < 3071) return BTN_VOLUP;
    return BTN_NONE;
}

static PIO s_led_pio;
static uint s_led_sm;
static void led_init(void)
{
    s_led_pio = pio2;
    s_led_sm = (uint)pio_claim_unused_sm(s_led_pio, true);
    ws2812_program_init(s_led_pio, s_led_sm, pio_add_program(s_led_pio, &ws2812_program), PIN_LED_DIN);
    gpio_set_outover(PIN_LED_DIN, LED_DIN_INVERT ? GPIO_OVERRIDE_INVERT : GPIO_OVERRIDE_NORMAL);
}
static void led_set(uint8_t r, uint8_t g, uint8_t b)
{
    const uint32_t lvl = S.sys == SYS_STANDBY ? 0 : (s_cfg.settings.night_mode ? 8 : s_cfg.settings.led_level);
    const uint32_t grb = ((g * lvl / 255) << 16) | ((r * lvl / 255) << 8) | (b * lvl / 255);
    if (grb == S.led_rgb) return;
    S.led_rgb = grb;
    pio_sm_put(s_led_pio, s_led_sm, grb << 8);
}

static void ui_led(void)
{
    const bool blink = (S.t_ms / 250) & 1, slow = (S.t_ms / 1000) & 1;
    switch (S.sys) {
    case SYS_BOOT:     led_set(255, 255, 255); break;
    case SYS_SETUP:    led_set(0, 0, slow ? 255 : 40); break;            /* blue breathing: phone setup */
    case SYS_PAIRING:  led_set(0, 0, blink ? 255 : 0); break;            /* blue fast blink */
    case SYS_PLAYING:  led_set(0, S.trk == TRK_FOLLOW ? 255 : 120, 0); break;   /* green; dim = holding */
    case SYS_ENROL:    led_set(blink ? 255 : 0, 0, blink ? 255 : 0); break;     /* magenta blink */
    case SYS_PRIVACY:  led_set(255, 120, 0); break;                      /* amber: camera off */
    case SYS_FAULT:    led_set(blink ? 255 : 0, 0, 0); break;            /* red blink */
    case SYS_UPDATE:   led_set(0, blink ? 255 : 0, 255); break;
    case SYS_STANDBY:  led_set(0, 0, 0); break;
    default:           led_set(0, 60, 0); break;                         /* idle: dim green */
    }
}

static void privacy_set(bool on);

static void ui_buttons(void)
{
    const uint8_t b = btn_decode(adc_ch(PIN_ADC_BTN));
    if (b != S.btn_raw) { S.btn_raw = b; S.btn_ms = S.t_ms; return; }   /* 1 sample debounce at 1 kHz ... */
    if (S.t_ms - S.btn_ms < 30) return;                                  /* ... then 30 ms stable */
    if (b != S.btn) {
        if (b == BTN_NONE && S.btn != BTN_NONE && !S.btn_long_sent)
            send_event(EV_BTN_SHORT, S.btn, 0);   /* ESP: MAIN = play/pause (AVRCP), VOL = volume step */
        S.btn = b;
        S.btn_long_sent = S.btn_vlong_sent = false;
        return;
    }
    if (b == BTN_NONE) return;
    const uint32_t held = S.t_ms - S.btn_ms;
    if (b == BTN_MAIN && held > 1500 && !S.btn_long_sent) {
        S.btn_long_sent = true;                         /* MAIN 1.5 s: camera privacy toggle */
        privacy_set(!s_cfg.settings.privacy);
        send_event(EV_BTN_LONG, b, 0);
    }
    if (b == BTN_MAIN && held > 5000 && !S.btn_vlong_sent) {
        S.btn_vlong_sent = true;                        /* MAIN 5 s: Bluetooth pairing + setup AP */
        privacy_set(!s_cfg.settings.privacy);           /* undo the 1.5 s toggle */
        send_event(EV_PAIRING_REQ, 0, 0);
        set_state(SYS_PAIRING);
    }
    if (b != BTN_MAIN && held > 600 && !S.btn_long_sent) {
        S.btn_long_sent = true;                         /* VOL hold: repeat handled by the ESP */
        send_event(EV_BTN_LONG, b, 0);
    }
}

/* ---------------------------------------------------------------- vision + tracking */
static void vis_cmd(uint8_t cmd, uint8_t arg)
{
    const beam_vis_cmd_t c = {cmd, arg};
    links_send(LINK_VIS, MSG_VIS_CMD, &c, sizeof c);
}

static void privacy_set(bool on)
{
    s_cfg.settings.privacy = on;
    if (on) {
        vis_cmd(VIS_CMD_PRIVACY, 1);
        gpio_put(PIN_IR_EN, 0);
        S.ir_on = false;
        /* hard privacy: cut the camera module's power after it has acknowledged (or 500 ms) */
        gpio_put(PIN_VIS_PWR_EN, 0);
    } else {
        gpio_put(PIN_VIS_PWR_EN, 1);    /* Luckfox boots in ~3 s and sends HELLO */
    }
}

/* head angles at the camera capture time (vision latency ~60-90 ms) */
static void head_at(uint32_t age_us, float *pan, float *tilt)
{
    const uint32_t back = (age_us + 5000) / 10000;            /* 10 ms history steps */
    const uint32_t n = S.hist_n;
    if (n == 0) { *pan = g_mot.pos[AX_PAN]; *tilt = g_mot.pos[AX_TILT]; return; }
    const uint32_t k = back >= 63 ? 63 : back;
    const uint32_t i = (n - 1 - (k < n ? k : n - 1)) & 63;
    *pan = S.hist_pan[i];
    *tilt = S.hist_tilt[i];
}

static void on_vis_track(const beam_vis_track_t *t)
{
    S.vt = *t;
    S.vt_ms = S.t_ms;
    if (t->flags & VIS_F_DARK) S.dark_ms = S.t_ms;
    if (S.sys == SYS_PRIVACY || s_cfg.settings.privacy) return;

    const bool owner = t->state == VIS_ST_OWNER_FACE || t->state == VIS_ST_OWNER_TRACK;
    if (owner) {
        S.owner_seen_ms = S.t_ms;
        if (t->dist_mm && t->dist_q > 64) {
            const float d = (float)t->dist_mm * 1e-3f;
            S.owner_dist_m = S.owner_dist_m > 0 ? S.owner_dist_m + 0.3f * (d - S.owner_dist_m) : d;
        }
        float pc, tc;
        head_at((uint32_t)t->age_us_div8 * 8u, &pc, &tc);
        beam_aim_update(&S.aim, pc, tc, t->az_cdeg * 0.01f * BEAM_DEG, t->el_cdeg * 0.01f * BEAM_DEG,
                        S.owner_dist_m, &S.grav, 1.0f / 30.0f);
        motors_set_goal(S.aim.goal_pan, S.aim.goal_tilt);
        S.trk = TRK_FOLLOW;
    }
}

static void tracking_tick(void)
{
    /* 100 Hz: history, head message, lost/hold logic */
    const uint32_t i = S.hist_n++ & 63;
    S.hist_pan[i] = g_mot.pos[AX_PAN];
    S.hist_tilt[i] = g_mot.pos[AX_TILT];

    const beam_vis_head_t h = {
        (int16_t)(g_mot.pos[AX_PAN] / BEAM_DEG * 100.0f), (int16_t)(g_mot.pos[AX_TILT] / BEAM_DEG * 100.0f),
        (int16_t)(g_mot.vel[AX_PAN] / BEAM_DEG * 100.0f), (int16_t)(g_mot.vel[AX_TILT] / BEAM_DEG * 100.0f),
        (uint8_t)!(g_mot.settled[AX_PAN] && g_mot.settled[AX_TILT]), S.ir_on,
        (uint8_t)(S.grav.mount == MOUNT_INVERTED ? 2 : 0),
    };
    if (!s_cfg.settings.privacy) links_send(LINK_VIS, MSG_VIS_HEAD, &h, sizeof h);

    if (S.trk == TRK_FOLLOW && S.t_ms - S.owner_seen_ms > 400) S.trk = TRK_HOLD;   /* lost: hold the last aim */
    if (S.trk == TRK_HOLD && S.t_ms - S.owner_seen_ms > 10u * 60u * 1000u) S.trk = TRK_PARKED;
    if (S.vis_seen && S.t_ms - g_link[LINK_VIS].last_rx_ms > 2000 && !s_cfg.settings.privacy) {
        fault(FLT_VIS_LINK);
        if (S.trk == TRK_FOLLOW) S.trk = TRK_HOLD;
    }

    /* IR: on while the camera reports a dark scene, off 30 s after the last dark frame, never in privacy */
    const bool want_ir = !s_cfg.settings.privacy && S.dark_ms && S.t_ms - S.dark_ms < 30000;
    if (want_ir != S.ir_on) { S.ir_on = want_ir; gpio_put(PIN_IR_EN, want_ir); }
}

/* ---------------------------------------------------------------- exposure + power (100 Hz) */
static void exposure_tick(void)
{
    /* Distance: tracked owner if fresh; otherwise assume close. The limiter caps the
     * envelope amplitude so that even a full-scale peak stays under the limit. */
    float d = US_DIST_DEFAULT_M;
    if (S.trk == TRK_FOLLOW && S.owner_dist_m > 0) d = S.owner_dist_m;
    d = d < US_DIST_MIN_M ? US_DIST_MIN_M : d;
    const float spl_full = US_SPL_NEAR_FULL_DB - US_ABSORB_DB_PER_M * d -
                           (d > US_RAYLEIGH_M ? 20.0f * log10f(d / US_RAYLEIGH_M) : 0.0f);
    /* Boost (TV/YouTube) reverts to the normal cap after 10 min without programme. */
    static uint32_t s_quiet_ticks;
    s_quiet_ticks = g_shared.env_rms < 1e-3f ? s_quiet_ticks + 1 : 0;
    if (s_quiet_ticks > 60000u) s_cfg.settings.boost_on = 0;               /* 10 ms ticks */
    float limit = (float)(s_cfg.settings.boost_on ? s_cfg.settings.us_boost_db : s_cfg.settings.us_limit_db);
    if (limit > (float)BEAM_US_CEILING_DB) limit = (float)BEAM_US_CEILING_DB;  /* hard ceiling */
    const float want_db = clampf(limit - spl_full, -60.0f, 0.0f);
    if (want_db < S.us_gain_db) S.us_gain_db = want_db;                       /* instant attack */
    else S.us_gain_db = fminf(want_db, S.us_gain_db + US_RELEASE_DB_PER_S * 0.01f);
    g_shared.exposure_gain = db2lin(S.us_gain_db);
    S.us_db_est = spl_full + lin2db(g_shared.env_rms);

    /* power: VBUS and array current (40 kHz ripple averaged by the RC on the ADC input) */
    S.vbus = 0.9f * S.vbus + 0.1f * vbus_volts(adc_ch(PIN_ADC_VBUS));
    g_shared.vbus = S.vbus;
    motors_set_vbus(S.vbus);
    S.array_w = S.vbus * array_amps(adc_ch(PIN_ADC_ARRAY_I));
    S.temp_c = ntc_celsius(adc_ch(PIN_ADC_NTC));

    /* array power cap from the PD contract (architecture section 3): 20 V 25 W, 15 V 15 W,
     * 9 V 6 W, 5 V quiet-only 2 W. Slow loop on the measured power, applied as a gain. */
    const float p_cap = S.vbus > 17.0f ? 25.0f : S.vbus > 12.5f ? 15.0f : S.vbus > 7.0f ? 6.0f : 2.0f;
    if (S.array_w > p_cap) S.pwr_gain_db = fmaxf(S.pwr_gain_db - 0.5f, -30.0f);
    else if (S.array_w < 0.8f * p_cap) S.pwr_gain_db = fminf(S.pwr_gain_db + 0.05f, 0.0f);
    g_shared.exposure_gain *= db2lin(S.pwr_gain_db);

    if (S.vbus < 4.2f && S.sys != SYS_BOOT) fault(FLT_VBUS);
    if (S.temp_c > 75.0f) fault(FLT_OVERTEMP);
    if (S.array_w > 30.0f) fault(FLT_ARRAY_OVERCURRENT);
    /* thermal derate before the fault: -6 dB from 60 to 75 C */
    if (S.temp_c > 60.0f) g_shared.exposure_gain *= db2lin(-6.0f * (S.temp_c - 60.0f) / 15.0f);
}

static void array_power_tick(void)
{
    /* DRV8876 sleep after 5 s of faded-out carrier; wake (1 ms) as soon as audio returns */
    const bool streaming = S.audio.flags & AUD_F_STREAMING;
    if (g_shared.silent) S.silent_ms += 10; else S.silent_ms = 0;
    const bool on = S.faults == 0 && (streaming || g_shared.test_mode) && S.silent_ms < 5000;
    if (on != g_shared.array_enable) {
        g_shared.array_enable = on;
        gpio_put(PIN_ARRAY_NSLEEP, on);
    }
    if (!gpio_get(PIN_ARRAY_NFAULT)) fault(FLT_ARRAY_DRV);
    if (!gpio_get(PIN_MOT_NFAULT)) fault(FLT_MOTOR_DRV);
    if (g_mot.stalled[AX_PAN]) fault(FLT_PAN_STALL);
    if (g_mot.stalled[AX_TILT]) fault(FLT_TILT_STALL);
}

static void volume_update(void)
{
    /* AVRCP 0..127 -> 50 dB range; cap in % of full scale; night mode -12 dB */
    float db = S.audio.avrcp_vol ? -50.0f + 50.0f * (float)S.audio.avrcp_vol / 127.0f : -120.0f;
    float lin = db2lin(db) * (float)s_cfg.settings.vol_cap_pct / 100.0f;
    if (s_cfg.settings.night_mode) lin *= db2lin(-12.0f);
    g_shared.volume = lin;
    const float k[3] = {1.25f, 2.0f, 3.0f};
    g_shared.carrier_margin = k[s_cfg.settings.clarity > 2 ? 2 : s_cfg.settings.clarity];
}

/* ---------------------------------------------------------------- link messages */
static void send_hello(link_id_t id)
{
    const beam_hello_t h = {BEAM_PROTO_VERSION, 1, FW_MAJOR, FW_MINOR, FW_PATCH, 0, ota_running_slot()};
    links_send(id, MSG_HELLO, &h, sizeof h);
}

static void send_status(void)
{
    beam_rp_status_t s = {0};
    s.sys_state = S.sys;
    s.track_state = S.trk;
    s.vis_state = S.vt.state;
    s.vis_id_q = S.vt.id_q;
    s.pan_cdeg = (int16_t)(g_mot.pos[AX_PAN] / BEAM_DEG * 100.0f);
    s.tilt_cdeg = (int16_t)(g_mot.pos[AX_TILT] / BEAM_DEG * 100.0f);
    s.owner_dist_mm = (uint16_t)(S.owner_dist_m * 1000.0f);
    s.vbus_mv = (uint16_t)(S.vbus * 1000.0f);
    s.pd_contract_v = (uint8_t)(S.vbus + 0.5f);
    s.array_w_x10 = (uint8_t)clampf(S.array_w * 10.0f, 0, 255);
    s.us_db_est = (uint8_t)clampf(S.us_db_est, 0, 255);
    s.out_gain_db_neg = (uint8_t)clampf(-S.us_gain_db, 0, 255);
    s.fault_bits = S.faults;
    s.pipeline_latency_us_div16 = (uint16_t)(g_shared.latency_us / 16u);
    s.temp_c = (int8_t)S.temp_c;
    s.enrol_shots = S.enrol_shots;
    s.mount_detected = (uint8_t)S.grav.mount;
    links_send(LINK_ESP, MSG_RP_STATUS, &s, sizeof s);
}

static void apply_settings(const beam_esp_settings_t *n)
{
    const bool priv_changed = n->privacy != s_cfg.settings.privacy;
    const bool changed = memcmp(n, &s_cfg.settings, sizeof *n) != 0;
    s_cfg.settings = *n;
    if (priv_changed) privacy_set(n->privacy);
    S.aim.user_az = n->aim_az_cdeg * 0.01f * BEAM_DEG;
    S.aim.user_el = n->aim_el_cdeg * 0.01f * BEAM_DEG;
    motors_set_quiet(n->night_mode);
    volume_update();
    if (changed) cfg_save();
}

/* ---------------------------------------------------------------- motor + aim calibration */
static void motors_resume(void)
{
    /* drive only with both calibrations stored, and never out of a fault or an update */
    const bool on = cal_ready() && S.sys != SYS_FAULT && S.sys != SYS_UPDATE && S.sys != SYS_BOOT;
    motors_enable(on);
    S.motors_on = on;
}

static void motor_cal(void)
{
    S.aim_step = 0;
    motors_enable(false);
    S.motors_on = false;
    uint8_t err = 0;
    for (int ax = 0; ax < 2; ax++)
        if (motors_calibrate_axis(ax, &s_cfg.mot[ax]) != 0) err = CAL_E_MOTOR;
    cfg_save();
    motors_resume();
    send_cal(CAL_W_MOTOR, err);
}

/* Zero and direction of both axes, by hand (steps in beam_proto.h). The direction cannot be taken
 * from the motor: which way a positive electrical turn moves the head depends on the order of the
 * three motor leads. */
static void aim_cal(uint8_t step)
{
    uint8_t err = 0;
    float raw[2] = {0, 0};
    const bool enc_ok = motors_raw_angle(AX_PAN, &raw[AX_PAN]) & motors_raw_angle(AX_TILT, &raw[AX_TILT]);
    switch (step) {
    case AIM_CAL_START:
        motors_enable(false);                 /* the head now turns freely */
        S.motors_on = false;
        S.aim_step = AIM_CAL_START;
        break;
    case AIM_CAL_ZERO:
        if (S.aim_step < AIM_CAL_START) { err = CAL_E_ORDER; break; }
        if (!enc_ok) err |= CAL_E_ENCODER;
        /* "left" and "up" are defined for a unit standing on a table (not checked if the
         * accelerometer is missing: FLT_ACCEL is already reported) */
        if (!(S.faults & FLT_ACCEL) && (!S.grav.valid || S.grav.mount != MOUNT_UPRIGHT)) err |= CAL_E_NOT_UPRIGHT;
        if (err) break;
        S.aim_zero[AX_PAN] = raw[AX_PAN];
        S.aim_zero[AX_TILT] = raw[AX_TILT];
        S.aim_step = AIM_CAL_ZERO;
        break;
    case AIM_CAL_SIGN: {
        if (S.aim_step != AIM_CAL_ZERO) { err = CAL_E_ORDER; break; }
        if (!enc_ok) { err = CAL_E_ENCODER; break; }
        int sign[2] = {1, 1};
        for (int ax = 0; ax < 2; ax++) {
            const int r = beam_axis_sign_from_move(S.aim_zero[ax], raw[ax], &sign[ax]);
            if (r == BEAM_AXIS_MOVE_TOO_SMALL) err |= ax == AX_PAN ? CAL_E_PAN_SMALL : CAL_E_TILT_SMALL;
            if (r == BEAM_AXIS_MOVE_TOO_LARGE) err |= ax == AX_PAN ? CAL_E_PAN_LARGE : CAL_E_TILT_LARGE;
        }
        if (err) break;                       /* nothing stored; the person can move again and repeat this step */
        for (int ax = 0; ax < 2; ax++) {
            s_cfg.mot[ax].mech_zero = S.aim_zero[ax];
            s_cfg.mot[ax].mech_sign = (int8_t)sign[ax];
            s_cfg.mot[ax].mech_calibrated = true;
            motors_set_mech(ax, S.aim_zero[ax], sign[ax]);
        }
        cfg_save();
        S.aim_step = 0;
        motors_resume();
        /* visible check: the head goes back to where the person called straight ahead */
        if (S.motors_on) motors_set_goal(0.0f, 0.0f);
        break;
    }
    default:                                  /* AIM_CAL_CANCEL */
        step = CAL_W_STATUS;
        S.aim_step = 0;
        motors_resume();
        break;
    }
    send_cal(step, err);
}

static void fw_relay_to_vis(const beam_msg_t *m) { links_send(LINK_VIS, m->type, m->body, m->len); }

static void handle_esp(const beam_msg_t *m)
{
    static uint8_t fw_target;
    S.esp_seen = true;
    if (S.faults & FLT_ESP_LINK) {
        S.faults &= (uint16_t)~FLT_ESP_LINK;
        if (S.sys != SYS_FAULT && S.sys != SYS_UPDATE) g_shared.mute = false;
    }
    switch (m->type) {
    case MSG_HELLO:
        send_hello(LINK_ESP);
        send_cal(CAL_W_STATUS, 0);            /* the setup page asks for what is missing */
        break;
    case MSG_ESP_AUDIO:
        if (m->len >= sizeof(beam_esp_audio_t)) {
            memcpy(&S.audio, m->body, sizeof S.audio);
            if (S.audio.sample_rate == 44100 || S.audio.sample_rate == 48000) g_shared.fs_in = S.audio.sample_rate;
            volume_update();
            if (S.sys == SYS_IDLE || S.sys == SYS_PAIRING || S.sys == SYS_STANDBY)
                if (S.audio.flags & AUD_F_CONNECTED) set_state(SYS_PLAYING);
            if (S.sys == SYS_PLAYING && !(S.audio.flags & AUD_F_CONNECTED)) set_state(SYS_IDLE);
            if (S.audio.flags & AUD_F_PAIRING) set_state(SYS_PAIRING);
        }
        break;
    case MSG_ESP_SETTINGS:
        if (m->len >= sizeof(beam_esp_settings_t)) apply_settings((const beam_esp_settings_t *)m->body);
        break;
    case MSG_ESP_CMD: {
        const beam_esp_cmd_t *c = (const beam_esp_cmd_t *)m->body;
        switch (c->cmd) {
        case ESP_CMD_ENROL_START: vis_cmd(VIS_CMD_ENROL_START, 0); set_state(SYS_ENROL); break;
        case ESP_CMD_ENROL_CANCEL: vis_cmd(VIS_CMD_ENROL_CANCEL, 0); set_state(SYS_IDLE); break;
        case ESP_CMD_FORGET_OWNER: vis_cmd(VIS_CMD_FORGET_OWNER, 0); break;
        case ESP_CMD_TEST_TONE: g_shared.test_mode = c->arg[0] ? 1 : 0; break;
        case ESP_CMD_CAL_SWEEP: g_shared.test_mode = c->arg[0] ? 2 : 0; break;
        case ESP_CMD_IDENTIFY: motors_set_goal(g_mot.pos[AX_PAN], g_mot.pos[AX_TILT] + 8 * BEAM_DEG); break;
        case ESP_CMD_MOTOR_CAL: motor_cal(); break;
        case ESP_CMD_AIM_CAL: aim_cal(c->arg[0]); break;
        case ESP_CMD_REBOOT: watchdog_reboot(0, 0, 10); break;
        case ESP_CMD_FACTORY_RESET:
            cfg_defaults(&s_cfg);
            cfg_save();
            vis_cmd(VIS_CMD_FORGET_OWNER, 0);
            watchdog_reboot(0, 0, 100);
            break;
        default: break;
        }
        break;
    }
    case MSG_FW_BEGIN: {
        const beam_fw_begin_t *b = (const beam_fw_begin_t *)m->body;
        fw_target = b->target;
        if (fw_target == FW_T_RP2350) {
            beam_fw_status_t st;
            set_state(SYS_UPDATE);
            g_shared.mute = true;
            ota_begin(b, &st);
            links_send(LINK_ESP, MSG_FW_STATUS, &st, sizeof st);
        } else {
            fw_relay_to_vis(m);     /* Luckfox verifies the Ed25519 signature itself */
        }
        break;
    }
    case MSG_FW_CHUNK:
    case MSG_FW_END:
        if (fw_target == FW_T_RP2350) {
            beam_fw_status_t st;
            if (m->type == MSG_FW_CHUNK) ota_chunk(m->body, m->len, &st);
            else ota_end(&st);
            links_send(LINK_ESP, MSG_FW_STATUS, &st, sizeof st);
            if (st.state == 4) { g_shared.mute = false; set_state(SYS_IDLE); }
            if (st.state == 3) {
                motors_enable(false);
                S.motors_on = false;
                gpio_put(PIN_ARRAY_NSLEEP, 0);
                sleep_ms(20);           /* let the status frame leave the UART */
                ota_reboot_if_pending();
            }
        } else {
            fw_relay_to_vis(m);
        }
        break;
    default: break;
    }
}

static void handle_vis(const beam_msg_t *m)
{
    S.vis_seen = true;
    S.faults &= (uint16_t)~FLT_VIS_LINK;
    switch (m->type) {
    case MSG_HELLO:
        send_hello(LINK_VIS);
        vis_cmd(VIS_CMD_SET_MOUNT, S.grav.mount == MOUNT_INVERTED);
        vis_cmd(s_cfg.settings.privacy ? VIS_CMD_PRIVACY : VIS_CMD_RUN, 0);
        break;
    case MSG_VIS_TRACK: on_vis_track((const beam_vis_track_t *)m->body); break;
    case MSG_VIS_STATUS: memcpy(&S.vs, m->body, sizeof S.vs); break;
    case MSG_VIS_ENROL: {
        const beam_vis_enrol_t *e = (const beam_vis_enrol_t *)m->body;
        S.enrol_shots = e->shots;
        if (e->phase >= 2) {
            send_event(EV_ENROL_DONE, e->phase == 2, e->hint);
            set_state(S.audio.flags & AUD_F_CONNECTED ? SYS_PLAYING : SYS_IDLE);
        }
        break;
    }
    case MSG_FW_STATUS:
        links_send(LINK_ESP, MSG_FW_STATUS, m->body, m->len);   /* numeric status only */
        break;
    default: break;
    }
}

/* ---------------------------------------------------------------- main loop */
void app_init(void)
{
    memset(&S, 0, sizeof S);
    cfg_load();
    S.sys = SYS_BOOT;
    S.vbus = 12.0f;
    S.us_gain_db = -60.0f;
    g_shared.volume = 0;
    g_shared.exposure_gain = 0;
    g_shared.vbus = 12.0f;
    g_shared.carrier_margin = 2.0f;
    g_shared.fs_in = 48000;

    const uint outs[] = {PIN_ARRAY_NSLEEP, PIN_IR_EN, PIN_VIS_PWR_EN};
    for (unsigned i = 0; i < 3; i++) { gpio_init(outs[i]); gpio_set_dir(outs[i], GPIO_OUT); gpio_put(outs[i], 0); }
    gpio_init(PIN_ARRAY_NFAULT);
    gpio_pull_up(PIN_ARRAY_NFAULT);
    /* ESP EN/IO0 and Luckfox reset: open-drain, released */
    const uint od[] = {PIN_ESP_EN, PIN_ESP_IO0, PIN_VIS_NRST};
    for (unsigned i = 0; i < 3; i++) { gpio_init(od[i]); gpio_set_dir(od[i], GPIO_IN); gpio_put(od[i], 0); }

    links_init();       /* first: fault() reports over the ESP link */
    sensors_init();
    led_init();
    ota_init();
    beam_aim_init(&S.aim);
    beam_gravity_init(&S.grav);
    motors_init(s_cfg.mot);
    if (!s_cfg.settings.privacy) gpio_put(PIN_VIS_PWR_EN, 1);
    volume_update();
}

void app_run(void)
{
    absolute_time_t next = get_absolute_time();
    uint32_t hello_ms = 0, status_ms = 0;
    for (;;) {
        next = delayed_by_us(next, 1000);
        S.t_ms = to_ms_since_boot(get_absolute_time());

        beam_msg_t m;
        while (links_poll(LINK_ESP, &m)) handle_esp(&m);
        while (links_poll(LINK_VIS, &m)) handle_vis(&m);

        ui_buttons();
        if (S.t_ms % 10 == 0) {
            float acc[3];
            if (accel_read(acc)) {
                /* the accelerometer sits on the yoke, which turns with pan: hub axes (X right, Y forward)
                 * -> aiming frame of the base (x forward, y left), turned back by the pan angle */
                float b[3];
                beam_acc_hub_to_base(acc, g_mot.pos[AX_PAN], b);
                beam_gravity_update(&S.grav, b, 0.01f);
            }
            exposure_tick();
            array_power_tick();
            tracking_tick();
            ui_led();
        }

        /* boot: wait for gravity + encoders, then enable the motors and leave BOOT */
        if (S.sys == SYS_BOOT && S.t_ms > 500) {
            set_state(s_cfg.settings.privacy ? SYS_PRIVACY : SYS_IDLE);
            motors_resume();                      /* stays off until both calibrations are stored */
            send_cal(CAL_W_STATUS, 0);            /* the setup page offers what is missing */
        }
        if (s_cfg.settings.privacy && S.sys != SYS_PRIVACY && S.sys != SYS_UPDATE && S.sys != SYS_FAULT)
            set_state(SYS_PRIVACY);
        if (!s_cfg.settings.privacy && S.sys == SYS_PRIVACY) set_state(SYS_IDLE);
        if (S.faults & (FLT_ARRAY_DRV | FLT_MOTOR_DRV | FLT_PAN_STALL | FLT_TILT_STALL | FLT_VBUS | FLT_OVERTEMP |
                        FLT_ARRAY_OVERCURRENT)) {
            if (S.sys != SYS_FAULT) {
                set_state(SYS_FAULT);
                g_shared.mute = true;
                S.aim_step = 0;
                if (S.motors_on) { motors_enable(false); S.motors_on = false; }
            }
        }

        if (S.t_ms - hello_ms > 2000) {
            hello_ms = S.t_ms;
            if (!S.esp_seen) send_hello(LINK_ESP);
            if (!S.vis_seen && !s_cfg.settings.privacy) send_hello(LINK_VIS);
            if (S.esp_seen && S.t_ms - g_link[LINK_ESP].last_rx_ms > 3000) { fault(FLT_ESP_LINK); g_shared.mute = true; }
        }
        if (S.t_ms - status_ms >= 250) { status_ms = S.t_ms; send_status(); }

        /* self-test passed after an update: links up and 10 s of running -> keep this image */
        if (S.t_ms > 10000 && S.esp_seen && ota_pending_confirm()) ota_confirm();

        watchdog_update();
        sleep_until(next);
    }
}

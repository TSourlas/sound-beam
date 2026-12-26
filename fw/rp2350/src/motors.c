/*
 * Motor control on core 0.
 *
 * PWM: 6 channels, phase-correct (centre-aligned), TOP = 1874 -> 150 MHz / (2 * 1875) = 40.000 kHz,
 * the same frequency as the array carrier. Any PWM ripple then lands on 40 kHz and its harmonics,
 * which is already the carrier (no new beat products in the audio band), and it is far above
 * hearing. Duty resolution 1875 steps (10.9 bit).
 * The FOC loop runs every 8th PWM wrap (5 kHz) from the slice-of-PAN_U wrap interrupt:
 *   read both TLE5012B (SSC via PIO2 SM1, 6 MHz) -> trajectory step -> position/velocity PI ->
 *   Vq -> inverse Park + SVPWM -> compare registers (double-buffered, latched at the wrap).
 */
#include "motors.h"

#include <math.h>
#include <string.h>

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "pico/stdlib.h"
#include "pin_config.h"
#include "tle5012_ssc.pio.h"

#define PWM_TOP 1874u
#define FOC_DIV 8u                     /* 40 kHz / 8 = 5 kHz */
#define FOC_DT (FOC_DIV / 40000.0f)
#define SSC_HZ 6000000.0f
#define TLE_CMD_READ_AVAL 0x8021u      /* read, update off, addr 0x02 (AVAL), 1 word + safety */

volatile motor_state_t g_mot;

static const uint s_pin[2][3] = {{PIN_PAN_U, PIN_PAN_V, PIN_PAN_W}, {PIN_TILT_U, PIN_TILT_V, PIN_TILT_W}};
static const uint s_cs[2] = {PIN_ENC_CS_PAN, PIN_ENC_CS_TILT};
static motor_cal_t s_cal[2];
static beam_traj_t s_traj[2];
static beam_axis_ctl_t s_ctl[2];
static volatile float s_goal[2];
static volatile float s_vbus = 12.0f;
static volatile bool s_run;
static uint32_t s_div;
static PIO s_ssc_pio;
static uint s_ssc_sm;

/* ------------------------------------------------------------------ TLE5012B */
/* CRC-8 SAE J1850 (poly 0x1D, init 0xFF, xorout 0xFF) over command + data words, per datasheet */
static uint8_t tle_crc8(const uint16_t *w, int n)
{
    uint8_t crc = 0xFF;
    for (int i = 0; i < n; i++) {
        for (int b = 1; b >= 0; b--) {
            crc ^= (uint8_t)(w[i] >> (8 * b));
            for (int k = 0; k < 8; k++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x1D) : (uint8_t)(crc << 1);
        }
    }
    return (uint8_t)~crc;
}

/* Returns 0 and the angle (rad, -pi..pi) or -1 on CRC/status error. ~9 us at 6 MHz. */
static int tle_read_angle(int ax, float *rad)
{
    gpio_put(s_cs[ax], 0);
    busy_wait_at_least_cycles(30);
    pio_sm_put_blocking(s_ssc_pio, s_ssc_sm, (uint32_t)TLE_CMD_READ_AVAL << 16);
    pio_sm_put_blocking(s_ssc_pio, s_ssc_sm, 32u - 1u);
    const uint32_t r = pio_sm_get_blocking(s_ssc_pio, s_ssc_sm);
    gpio_put(s_cs[ax], 1);
    const uint16_t w[2] = {TLE_CMD_READ_AVAL, (uint16_t)(r >> 16)};
    const uint16_t safety = (uint16_t)r;
    if (tle_crc8(w, 2) != (uint8_t)safety) return -1;
    if ((safety & 0x7000u) != 0x7000u) return -1;          /* STAT.RESP: system/interface/angle error bits low-active */
    int16_t v = (int16_t)((w[1] & 0x7FFFu) << 1) >> 1;     /* 15-bit two's complement */
    *rad = (float)v * (3.14159265f / 16384.0f);
    return 0;
}

/* ------------------------------------------------------------------ PWM */
static void pwm_write(int ax, const float d[3])
{
    for (int k = 0; k < 3; k++) pwm_set_gpio_level(s_pin[ax][k], (uint16_t)(d[k] * (float)PWM_TOP + 0.5f));
}

static void __time_critical_func(foc_isr)(void)
{
    pwm_clear_irq(pwm_gpio_to_slice_num(PIN_PAN_U));
    if (++s_div < FOC_DIV) return;
    s_div = 0;
    const uint32_t t0 = time_us_32();
    for (int ax = 0; ax < 2; ax++) {
        float m;
        if (tle_read_angle(ax, &m) != 0) { g_mot.enc_err[ax]++; g_mot.enc_ok[ax] = false; continue; }   /* hold last output */
        g_mot.enc_raw[ax] = m;
        g_mot.enc_ok[ax] = true;
        const beam_axis_cal_t *c = &s_cal[ax];
        /* no zero or sign yet: the limits would mean nothing, so the axis is not driven */
        if (!s_run || !c->calibrated || !c->mech_calibrated) { g_mot.pos[ax] = beam_axis_pos(c, m); continue; }
        float d[3];
        bool settled;
        float vq;
        /* axis angle = mech_sign * wrap(raw - zero); Vq = mech_sign * foc.dir * controller output;
         * commutation from the raw angle (beam_axis.c, host tested against a motor model) */
        g_mot.pos[ax] = beam_axis_step(c, &s_traj[ax], &s_ctl[ax], s_goal[ax], m, s_vbus, FOC_DT, d, &settled, &vq);
        g_mot.settled[ax] = settled;
        if (s_ctl[ax].stalled) g_mot.stalled[ax] = true;
        g_mot.vq[ax] = vq;
        g_mot.vel[ax] = s_ctl[ax].vel_est;
        pwm_write(ax, d);
    }
    g_mot.isr_cycles = (time_us_32() - t0) * 150u;
}

void motors_init(const motor_cal_t cal[2])
{
    memcpy(s_cal, cal, sizeof s_cal);

    gpio_init(PIN_MOT_NSLEEP);
    gpio_set_dir(PIN_MOT_NSLEEP, GPIO_OUT);
    gpio_put(PIN_MOT_NSLEEP, 0);
    gpio_init(PIN_MOT_NFAULT);
    gpio_pull_up(PIN_MOT_NFAULT);
    for (int ax = 0; ax < 2; ax++) {
        gpio_init(s_cs[ax]);
        gpio_set_dir(s_cs[ax], GPIO_OUT);
        gpio_put(s_cs[ax], 1);
    }

    /* SSC master on PIO2 (shares the block with I2S in and the LED) */
    s_ssc_pio = pio2;
    s_ssc_sm = (uint)pio_claim_unused_sm(s_ssc_pio, true);
    const uint off = pio_add_program(s_ssc_pio, &tle5012_ssc_program);
    tle5012_ssc_program_init(s_ssc_pio, s_ssc_sm, off, PIN_ENC_SCK, PIN_ENC_DATA, SSC_HZ);

    /* 6 PWM channels, 40 kHz phase-correct, all slices started together */
    uint32_t slice_mask = 0;
    for (int ax = 0; ax < 2; ax++)
        for (int k = 0; k < 3; k++) {
            const uint pin = s_pin[ax][k];
            gpio_set_function(pin, GPIO_FUNC_PWM);
            const uint sl = pwm_gpio_to_slice_num(pin);
            pwm_config c = pwm_get_default_config();
            pwm_config_set_phase_correct(&c, true);
            pwm_config_set_clkdiv_int(&c, 1);
            pwm_config_set_wrap(&c, PWM_TOP);
            pwm_init(sl, &c, false);
            pwm_set_gpio_level(pin, PWM_TOP / 2);   /* 50 %: zero differential voltage */
            slice_mask |= 1u << sl;
        }
    pwm_set_mask_enabled(slice_mask);

    for (int ax = 0; ax < 2; ax++) {
        float m = 0;
        g_mot.enc_ok[ax] = tle_read_angle(ax, &m) == 0;
        g_mot.enc_raw[ax] = m;
        const float p0 = beam_axis_pos(&s_cal[ax], m);
        g_mot.pos[ax] = p0;
        /* soft limits in the aiming frame, i.e. after mech_sign: tilt -95 (down) .. +65 (up) */
        if (ax == AX_PAN)
            beam_traj_init(&s_traj[ax], p0, 60 * BEAM_DEG, 150 * BEAM_DEG, 1500 * BEAM_DEG,
                           -BEAM_PAN_LIM_DEG * BEAM_DEG, BEAM_PAN_LIM_DEG * BEAM_DEG);
        else
            beam_traj_init(&s_traj[ax], p0, 60 * BEAM_DEG, 150 * BEAM_DEG, 1500 * BEAM_DEG,
                           BEAM_TILT_MIN_DEG * BEAM_DEG, BEAM_TILT_MAX_DEG * BEAM_DEG);
        beam_axis_ctl_init(&s_ctl[ax]);
        s_goal[ax] = p0;
    }

    const uint sl = pwm_gpio_to_slice_num(PIN_PAN_U);
    pwm_clear_irq(sl);
    pwm_set_irq_enabled(sl, true);
    irq_set_exclusive_handler(PWM_DEFAULT_IRQ_NUM(), foc_isr);
    irq_set_priority(PWM_DEFAULT_IRQ_NUM(), PICO_HIGHEST_IRQ_PRIORITY);
    irq_set_enabled(PWM_DEFAULT_IRQ_NUM(), true);
}

void motors_enable(bool on)
{
    if (on) {
        for (int ax = 0; ax < 2; ax++) {
            /* restart from where the head is now, no jump */
            s_traj[ax].p = g_mot.pos[ax];
            s_traj[ax].v = s_traj[ax].a = 0;
            s_goal[ax] = g_mot.pos[ax];
            s_ctl[ax].primed = false;
            s_ctl[ax].integ = 0;
            s_ctl[ax].stalled = false;
            g_mot.stalled[ax] = false;
        }
    }
    s_run = on;
    gpio_put(PIN_MOT_NSLEEP, on);
    if (!on) {
        const float mid[3] = {0.5f, 0.5f, 0.5f};
        pwm_write(AX_PAN, mid);
        pwm_write(AX_TILT, mid);
    }
}

void motors_set_goal(float pan, float tilt)
{
    s_goal[AX_PAN] = pan;
    s_goal[AX_TILT] = tilt;
}

void motors_set_quiet(bool night)
{
    /* written between ISR runs; single floats are atomic */
    const float k = night ? 0.5f : 1.0f;
    for (int ax = 0; ax < 2; ax++) {      /* limits verified in fw/host_test/test_motion.c */
        s_traj[ax].v_max = 60 * BEAM_DEG * k;
        s_traj[ax].a_max = 150 * BEAM_DEG * k * k;
        s_traj[ax].j_max = 1500 * BEAM_DEG * k * k * k;
    }
    s_ctl[AX_PAN].vq_max = s_ctl[AX_TILT].vq_max = night ? 2.5f : 4.0f;
}

float motors_vbus(void) { return s_vbus; }
void motors_set_vbus(float v) { s_vbus = v > 4.0f ? v : 4.0f; }

int motors_calibrate_axis(int ax, motor_cal_t *out)
{
    /* Open-loop: hold a 1.5 V vector at elec angles stepping by pi/6 over 2 electrical turns
     * forward and back, record the settled encoder angle, fit direction + zero. */
    enum { STEPS = 24 };
    static float elec[2 * STEPS], mech[2 * STEPS];
    const bool was = s_run;
    s_run = false;
    gpio_put(PIN_MOT_NSLEEP, 1);
    int n = 0;
    /* Pre-align at 90 deg, then the first step at 0 deg. A rotor that happens to rest half an
     * electrical turn from the first vector gets no torque from it and would be recorded unsettled
     * (the fit then fails its pole-pair check). Host test: fw/host_test/test_axis.c. */
    {
        float d[3];
        beam_foc_svpwm(0.0f, 1.5f, 3.14159265f / 2.0f, s_vbus, d);
        pwm_write(ax, d);
        sleep_ms(250);
        watchdog_update();
        beam_foc_svpwm(0.0f, 1.5f, 0.0f, s_vbus, d);
        pwm_write(ax, d);
        sleep_ms(250);
        watchdog_update();
    }
    for (int dir = 0; dir < 2; dir++)
        for (int i = 0; i < STEPS; i++) {
            const int k = dir ? STEPS - 1 - i : i;
            const float e = (float)k * (3.14159265f / 6.0f);
            float d[3];
            beam_foc_svpwm(0.0f, 1.5f, e, s_vbus, d);   /* d-axis vector pulls the rotor to e */
            pwm_write(ax, d);
            sleep_ms(120);
            watchdog_update();
            float m = 0;
            if (tle_read_angle(ax, &m) != 0) { gpio_put(PIN_MOT_NSLEEP, was); s_run = was; return -1; }
            elec[n] = e;
            mech[n] = m;
            n++;
        }
    const float mid[3] = {0.5f, 0.5f, 0.5f};
    pwm_write(ax, mid);
    /* only the electrical part changes: zero, sign and their flag stay as they are */
    beam_foc_cfg_t foc = s_cal[ax].foc;
    const int r = beam_foc_calibrate(elec, mech, n, 11, &foc);
    if (r == 0) {
        const uint32_t irq = save_and_disable_interrupts();
        s_cal[ax].foc = foc;
        s_cal[ax].calibrated = true;
        restore_interrupts(irq);
    }
    *out = s_cal[ax];
    gpio_put(PIN_MOT_NSLEEP, was);
    s_run = was;
    return r;
}

bool motors_raw_angle(int ax, float *rad)
{
    const uint32_t irq = save_and_disable_interrupts();
    const bool ok = g_mot.enc_ok[ax];
    *rad = g_mot.enc_raw[ax];
    restore_interrupts(irq);
    return ok;
}

void motors_set_mech(int ax, float mech_zero, int mech_sign)
{
    const uint32_t irq = save_and_disable_interrupts();
    s_cal[ax].mech_zero = mech_zero;
    s_cal[ax].mech_sign = (int8_t)(mech_sign < 0 ? -1 : 1);
    s_cal[ax].mech_calibrated = true;
    /* the same place has a new number: restart the set-point there so nothing jumps */
    const float p = beam_axis_pos(&s_cal[ax], g_mot.enc_raw[ax]);
    g_mot.pos[ax] = p;
    s_traj[ax].p = p;
    s_traj[ax].v = s_traj[ax].a = 0;
    s_goal[ax] = p;
    s_ctl[ax].primed = false;
    s_ctl[ax].integ = 0;
    restore_interrupts(irq);
}

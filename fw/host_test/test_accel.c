/*
 * Host test for fw/common/motion/beam_accel: a register-level model of the three accelerometers the
 * driver accepts. The MSKSEMI LIS2DW12TR-MS model follows its datasheet: WHO_AM_I 0x11, LIS2DH-style
 * control registers, 12-bit left-justified output that is only valid when the part was configured the
 * way that map requires, and multi-byte reads that only advance with bit 7 of the sub-address set.
 * Then the full path: sensor axes -> hub axes -> aiming frame -> beam_gravity -> mount class, with the
 * same functions accel_read() and app_run() in fw/rp2350/src/app.c use (beam_axis.c). The expected
 * values are written out here from the datasheet figure and the board, not taken from the table.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "beam_accel.h"
#include "beam_axis.h"
#include "beam_motion.h"

static int fails;
static void check(const char *what, double v, double lim)
{
    int ok = v <= lim;
    printf("  %-58s %10.4f (limit %.4f) %s\n", what, v, lim, ok ? "ok" : "FAIL");
    if (!ok) fails++;
}

typedef struct {
    uint8_t id;
    uint8_t reg[128];
    float g[3];          /* true acceleration in sensor axes */
    bool dead;           /* no acknowledge */
    int writes;
} fake_t;

static int16_t fake_sample(const fake_t *f, int axis)
{
    const uint8_t *r = f->reg;
    if (f->id == BEAM_ACCEL_ID_LIS2DW) {
        /* ST LIS2DW12: needs ODR != 0 in CTRL1; 14-bit left-justified, 0.244 mg/LSB at +-2 g */
        if ((r[0x20] >> 4) == 0 || (r[0x25] & 0x30)) return 0;
        return (int16_t)(lrintf(f->g[axis] * 1000.0f / 0.244f) * 4);
    }
    /* LIS2DH-style: ODR != 0, axis enabled, high-pass off, +-2 g, little-endian */
    if ((r[0x20] >> 4) == 0 || !(r[0x20] & (1 << axis)) || (r[0x21] & 0x08) || (r[0x23] & 0x70)) return 0;
    if (f->id == BEAM_ACCEL_ID_MSK)                       /* 1024 counts/g, 12-bit left-justified */
        return (int16_t)(lrintf(f->g[axis] * 1024.0f) * 16);
    if (!(r[0x23] & 0x08) || (r[0x20] & 0x08)) return 0;  /* LIS2DH12: the test expects HR mode */
    return (int16_t)(lrintf(f->g[axis] * 1000.0f) * 16);  /* 1 mg/digit, 12-bit left-justified */
}

static bool fake_read(void *ctx, uint8_t reg, uint8_t *buf, size_t n)
{
    fake_t *f = ctx;
    if (f->dead) return false;
    bool inc;
    if (f->id == BEAM_ACCEL_ID_LIS2DW) {
        if (reg & 0x80) return false;                     /* not a register on this part */
        inc = f->reg[0x21] & 0x04;                        /* IF_ADD_INC */
    } else {
        inc = reg & 0x80;
        reg &= 0x7F;
    }
    for (size_t i = 0; i < n; i++) {
        const uint8_t a = (uint8_t)((reg + (inc ? i : 0)) & 0x7F);
        if (a == 0x0F) buf[i] = f->id;
        else if (a >= 0x28 && a <= 0x2D) {
            const int16_t s = fake_sample(f, (a - 0x28) / 2);
            buf[i] = (uint8_t)((a & 1) ? (uint16_t)s >> 8 : (uint16_t)s & 0xFF);
        } else buf[i] = f->reg[a];
    }
    return true;
}

static bool fake_write(void *ctx, uint8_t reg, uint8_t val)
{
    fake_t *f = ctx;
    if (f->dead || (reg & 0x80)) return false;
    f->reg[reg] = val;
    f->writes++;
    return true;
}

static void fake_init(fake_t *f, uint8_t id)
{
    memset(f, 0, sizeof *f);
    f->id = id;
    if (id == BEAM_ACCEL_ID_MSK) {
        f->reg[0x1F] = 0x1D;   /* a warm-started part left in HR + ODR/2 with the undocumented bits set */
        f->reg[0x20] = 0x07;
        f->reg[0x70] = 0x28;
    } else if (id == BEAM_ACCEL_ID_LIS2DH) f->reg[0x20] = 0x07;
}

static void run_part(uint8_t id, const char *name, double tol_g)
{
    char what[96];
    fake_t f;
    beam_accel_t a;
    const beam_accel_bus_t bus = {fake_read, fake_write, &f};
    fake_init(&f, id);
    f.g[0] = 0.25f; f.g[1] = -0.5f; f.g[2] = 1.0f;

    snprintf(what, sizeof what, "%s: init fails (0 = ok)", name);
    check(what, beam_accel_init(&a, &bus) ? 0 : 1, 0);
    snprintf(what, sizeof what, "%s: WHO_AM_I mismatch", name);
    check(what, a.who_am_i == id ? 0 : 1, 0);

    float g[3] = {0, 0, 0};
    snprintf(what, sizeof what, "%s: read fails (0 = ok)", name);
    check(what, beam_accel_read(&a, g) ? 0 : 1, 0);
    double err = 0;
    for (int i = 0; i < 3; i++) err = fmax(err, fabs(g[i] - f.g[i]));
    snprintf(what, sizeof what, "%s: worst axis error (g)", name);
    check(what, err, tol_g);

    /* full path: chip face-up on the parts-up YOKE board. Unit upright -> sensor Z reads +1 g;
     * ceiling mount -> -1 g. */
    for (int inverted = 0; inverted < 2; inverted++) {
        beam_gravity_t grav;
        beam_gravity_init(&grav);
        f.g[0] = 0.02f; f.g[1] = -0.03f; f.g[2] = inverted ? -1.0f : 1.0f;
        for (int i = 0; i < 300; i++) {
            float s[3], hub[3], base[3];
            if (!beam_accel_read(&a, s)) { fails++; break; }
            beam_acc_sensor_to_hub(s, hub);
            beam_acc_hub_to_base(hub, 0.3f, base);
            beam_gravity_update(&grav, base, 0.01f);
        }
        snprintf(what, sizeof what, "%s: mount %s not detected", name, inverted ? "inverted" : "upright");
        check(what, grav.valid && grav.mount == (inverted ? MOUNT_INVERTED : MOUNT_UPRIGHT) ? 0 : 1, 0);
    }
}

/* Axis mapping, from the geometry. Datasheet page 3 (top view, pin 1 top-left): +X to the pin 1-4
 * side, +Y to the INT1/INT2 side, +Z out of the top. YOKE parts-up, U2 at 0 deg: pin 1-4 side =
 * KiCad -x = unit left, INT side = KiCad +y = unit rear. The part reports the specific force, which
 * points up when the unit rests. */
static void axis_mapping(void)
{
    static const struct {
        const char *what;
        float s[3];          /* sensor reading (g) */
        float pan_deg;
        float hub[3];        /* expected: X right arm, Y forward, Z up */
        float base[3];       /* expected: x forward, y left, z up, base frame */
    } t[] = {
        {"upright", {0, 0, 1}, 0, {0, 0, 1}, {0, 0, 1}},
        {"ceiling", {0, 0, -1}, 0, {0, 0, -1}, {0, 0, -1}},
        /* nose down 30 deg: 'up' leans to the rear = sensor +Y */
        {"nose down 30", {0, 0.5f, 0.8660254f}, 0, {0, -0.5f, 0.8660254f}, {-0.5f, 0, 0.8660254f}},
        /* left arm down 30 deg: 'up' leans to the right = sensor -X */
        {"left side down 30", {-0.5f, 0, 0.8660254f}, 0, {0.5f, 0, 0.8660254f}, {0, -0.5f, 0.8660254f}},
        /* base nose down 30 deg with the yoke panned 90 deg left: the base's front is the yoke's
         * right, so 'up' leans to the yoke's left = sensor +X */
        {"base nose down 30, pan +90", {0.5f, 0, 0.8660254f}, 90, {-0.5f, 0, 0.8660254f}, {-0.5f, 0, 0.8660254f}},
        /* wall mount, base front pointing at the floor, pan 0: 'up' is the rear = sensor +Y */
        {"wall, front down", {0, 1, 0}, 0, {0, -1, 0}, {-1, 0, 0}},
    };
    char what[96];
    check("axis signs are {-1, -1, +1}", fabs(BEAM_ACC_AXIS_SIGN[0] + 1) + fabs(BEAM_ACC_AXIS_SIGN[1] + 1) +
                                             fabs(BEAM_ACC_AXIS_SIGN[2] - 1), 0);
    for (unsigned i = 0; i < sizeof t / sizeof t[0]; i++) {
        float hub[3], base[3];
        beam_acc_sensor_to_hub(t[i].s, hub);
        beam_acc_hub_to_base(hub, t[i].pan_deg * BEAM_DEG, base);
        double eh = 0, eb = 0;
        for (int k = 0; k < 3; k++) {
            eh = fmax(eh, fabs(hub[k] - t[i].hub[k]));
            eb = fmax(eb, fabs(base[k] - t[i].base[k]));
        }
        snprintf(what, sizeof what, "axes: %s, hub error (g)", t[i].what);
        check(what, eh, 1e-6);
        snprintf(what, sizeof what, "axes: %s, base error (g)", t[i].what);
        check(what, eb, 1e-6);
    }
    /* the mapping is a rotation, not a mirror: x cross y = z */
    const float ex[3] = {1, 0, 0}, ey[3] = {0, 1, 0}, ez[3] = {0, 0, 1};
    float hx[3], hy[3], hz[3];
    beam_acc_sensor_to_hub(ex, hx);
    beam_acc_sensor_to_hub(ey, hy);
    beam_acc_sensor_to_hub(ez, hz);
    const double det = hx[0] * (hy[1] * hz[2] - hy[2] * hz[1]) - hx[1] * (hy[0] * hz[2] - hy[2] * hz[0]) +
                       hx[2] * (hy[0] * hz[1] - hy[1] * hz[0]);
    check("axes: sensor -> hub is a rotation (|det - 1|)", fabs(det - 1.0), 1e-6);
}

int main(void)
{
    printf("beam accelerometer test\n");
    axis_mapping();
    run_part(BEAM_ACCEL_ID_MSK, "MSKSEMI 0x11", 0.002);
    run_part(BEAM_ACCEL_ID_LIS2DH, "LIS2DH12 0x33", 0.002);
    run_part(BEAM_ACCEL_ID_LIS2DW, "LIS2DW12 0x44", 0.002);

    fake_t f;
    beam_accel_t a;
    const beam_accel_bus_t bus = {fake_read, fake_write, &f};
    float g[3];

    /* MSKSEMI register values after init, against the datasheet's register description */
    fake_init(&f, BEAM_ACCEL_ID_MSK);
    beam_accel_init(&a, &bus);
    check("MSKSEMI: CTRL_REG1 != 0x57 (100 Hz, normal, XYZ)", f.reg[0x20] != 0x57, 0);
    check("MSKSEMI: CTRL_REG4 != 0x80 (BDU, +-2 g)", f.reg[0x23] != 0x80, 0);
    check("MSKSEMI: CTRL_REG0 mode bits not cleared", f.reg[0x1F] & 0x73, 0);
    check("MSKSEMI: CTRL_REG0 undocumented bits changed", (f.reg[0x1F] & 0x8C) != 0x0C, 0);
    check("MSKSEMI: kind", a.kind != BEAM_ACCEL_MSK_LIS2DW12_MS, 0);
    /* the datasheet's worked example: OUT_X_H 0x40, OUT_X_L 0x00 = 1.0 g at +-2 g */
    f.g[0] = 1.0f; f.g[1] = -0.5f; f.g[2] = 0;
    beam_accel_read(&a, g);
    check("MSKSEMI: 0x4000 -> 1.0 g, 0xE000 -> -0.5 g (error, g)", fabs(g[0] - 1.0) + fabs(g[1] + 0.5), 1e-6);

    /* unknown ID, dead bus, read before init */
    fake_init(&f, 0x5A);
    check("unknown ID 0x5A accepted", beam_accel_init(&a, &bus) ? 1 : 0, 0);
    check("unknown ID: registers written", f.writes, 0);
    check("unknown ID: who_am_i not reported", a.who_am_i != 0x5A, 0);
    check("unknown ID: read succeeds", beam_accel_read(&a, g) ? 1 : 0, 0);
    fake_init(&f, BEAM_ACCEL_ID_MSK);
    f.dead = true;
    check("dead bus accepted", beam_accel_init(&a, &bus) ? 1 : 0, 0);
    f.dead = false;
    check("part answers on a later attempt: init fails", beam_accel_init(&a, &bus) ? 0 : 1, 0);
    f.dead = true;
    check("bus error during read not reported", beam_accel_read(&a, g) ? 1 : 0, 0);

    printf(fails ? "FAILED (%d)\n" : "all ok\n", fails);
    return fails != 0;
}

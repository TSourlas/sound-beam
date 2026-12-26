#include "beam_accel.h"

#define REG_WHO_AM_I   0x0F
#define REG_OUT_X_L    0x28
#define ADDR_AUTO_INC  0x80   /* LIS2DH family: bit 7 of the sub-address enables address increment */

/* LIS2DH-style map (MSKSEMI LIS2DW12TR-MS and ST LIS2DH12) */
#define DH_CTRL_REG0   0x1F   /* MSKSEMI only: - OSR2 OSR1 OSR0 - - DLPF1 HR */
#define DH_CTRL_REG1   0x20   /* ODR3..0 LPen Zen Yen Xen */
#define DH_CTRL_REG2   0x21   /* high-pass filter */
#define DH_CTRL_REG3   0x22   /* INT1 routing */
#define DH_CTRL_REG4   0x23   /* BDU BLE FS1 FS0 (HR | DLPF0) ST1 ST0 SIM */
#define DH_ODR_100HZ_XYZ 0x57 /* ODR 0101 = 100 Hz, LPen 0, X/Y/Z on (same code on both parts) */
#define DH_BDU         0x80
#define DH_HR          0x08   /* ST LIS2DH12: high-resolution (12-bit) */
#define MSK_REG0_MODE_MASK 0x73  /* OSR[2:0], DLPF[1], HR */

/* ST LIS2DW12 map */
#define DW_CTRL1       0x20
#define DW_CTRL2       0x21
#define DW_CTRL6       0x25

static bool rd1(beam_accel_t *a, uint8_t reg, uint8_t *v) { return a->bus.read(a->bus.ctx, reg, v, 1); }

/* write, then read back: catches a part that acknowledges but is not what its ID says */
static bool wr_check(beam_accel_t *a, uint8_t reg, uint8_t val)
{
    uint8_t back = 0;
    return a->bus.write(a->bus.ctx, reg, val) && rd1(a, reg, &back) && back == val;
}

static bool init_msk(beam_accel_t *a)
{
    /* Normal mode (HR = 0, LPen = 0): 12-bit, 16 uA typ at 100 Hz. No output decimation (OSR = 000)
     * and no digital low-pass (DLPF = 00): the gravity filter in beam_motion.c does the smoothing.
     * CTRL_REG0 has undocumented bits and no documented reset value, so only the mode bits are cleared. */
    uint8_t r0;
    if (!rd1(a, DH_CTRL_REG0, &r0)) return false;
    if ((r0 & MSK_REG0_MODE_MASK) && !a->bus.write(a->bus.ctx, DH_CTRL_REG0, r0 & (uint8_t)~MSK_REG0_MODE_MASK))
        return false;
    if (!wr_check(a, DH_CTRL_REG2, 0x00) ||          /* high-pass off: we need the DC (gravity) value */
        !wr_check(a, DH_CTRL_REG3, 0x00) ||          /* nothing on INT1 (ACC_INT is not used) */
        !wr_check(a, DH_CTRL_REG4, DH_BDU) ||        /* BDU, little-endian, +-2 g, no self-test */
        !wr_check(a, DH_CTRL_REG1, DH_ODR_100HZ_XYZ))
        return false;
    a->out_reg = REG_OUT_X_L | ADDR_AUTO_INC;
    a->g_per_lsb = 1.0f / 16384.0f;   /* 12-bit left-justified, 1024 counts/g: 0x4000 = 1.0 g (datasheet 12.13) */
    return true;
}

static bool init_lis2dh(beam_accel_t *a)
{
    if (!wr_check(a, DH_CTRL_REG2, 0x00) || !wr_check(a, DH_CTRL_REG3, 0x00) ||
        !wr_check(a, DH_CTRL_REG4, DH_BDU | DH_HR) ||   /* +-2 g, high-resolution */
        !wr_check(a, DH_CTRL_REG1, DH_ODR_100HZ_XYZ))
        return false;
    a->out_reg = REG_OUT_X_L | ADDR_AUTO_INC;
    a->g_per_lsb = 1.0f / 16000.0f;   /* 12-bit left-justified, 1 mg/digit */
    return true;
}

static bool init_lis2dw(beam_accel_t *a)
{
    if (!wr_check(a, DW_CTRL2, 0x0C) ||   /* BDU | IF_ADD_INC */
        !wr_check(a, DW_CTRL1, 0x54) ||   /* 100 Hz, high-performance */
        !wr_check(a, DW_CTRL6, 0x04))     /* +-2 g, LOW_NOISE */
        return false;
    a->out_reg = REG_OUT_X_L;         /* increments by IF_ADD_INC; no 0x80 bit */
    a->g_per_lsb = 1.0f / 16384.0f;   /* 14-bit left-justified, 0.244 mg/LSB */
    return true;
}

bool beam_accel_init(beam_accel_t *a, const beam_accel_bus_t *bus)
{
    a->bus = *bus;
    a->kind = BEAM_ACCEL_NONE;
    a->who_am_i = 0;
    a->out_reg = 0;
    a->g_per_lsb = 0.0f;

    uint8_t id = 0;
    if (!rd1(a, REG_WHO_AM_I, &id)) return false;
    a->who_am_i = id;

    beam_accel_kind_t kind;
    bool ok;
    switch (id) {
    case BEAM_ACCEL_ID_MSK:    kind = BEAM_ACCEL_MSK_LIS2DW12_MS; ok = init_msk(a); break;
    case BEAM_ACCEL_ID_LIS2DH: kind = BEAM_ACCEL_ST_LIS2DH12;     ok = init_lis2dh(a); break;
    case BEAM_ACCEL_ID_LIS2DW: kind = BEAM_ACCEL_ST_LIS2DW12;     ok = init_lis2dw(a); break;
    default: return false;
    }
    if (ok) a->kind = kind;
    return ok;
}

bool beam_accel_read(beam_accel_t *a, float g[3])
{
    uint8_t b[6];
    if (a->kind == BEAM_ACCEL_NONE) return false;
    if (!a->bus.read(a->bus.ctx, a->out_reg, b, sizeof b)) return false;
    for (int i = 0; i < 3; i++)
        g[i] = (float)(int16_t)(uint16_t)(b[2 * i] | (b[2 * i + 1] << 8)) * a->g_per_lsb;
    return true;
}

const char *beam_accel_name(beam_accel_kind_t kind)
{
    switch (kind) {
    case BEAM_ACCEL_MSK_LIS2DW12_MS: return "MSKSEMI LIS2DW12TR-MS";
    case BEAM_ACCEL_ST_LIS2DH12:     return "ST LIS2DH12";
    case BEAM_ACCEL_ST_LIS2DW12:     return "ST LIS2DW12";
    default:                         return "none";
    }
}

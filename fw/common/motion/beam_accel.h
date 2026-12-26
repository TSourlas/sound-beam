/* Yoke accelerometer driver (portable: the bus is two callbacks, so it also runs in the host tests).
 *
 * The part is identified by WHO_AM_I (0x0F) and one of three register maps is used:
 *   0x11  MSKSEMI LIS2DW12TR-MS (the part on YOKE, fab stock C50385411). Despite the name it is NOT register
 *         compatible with ST's LIS2DW12: it has an LIS2DH-style map (CTRL_REG0..6 at 0x1F..0x25, 12-bit
 *         left-justified output at 0x28..0x2D, bit 7 of the sub-address = auto-increment).
 *   0x33  ST LIS2DH12 (same map family, 12-bit in high-resolution mode).
 *   0x44  ST LIS2DW12 (own map: CTRL1/CTRL2/CTRL6, 14-bit, auto-increment by CTRL2.IF_ADD_INC).
 * All three are set to 100 Hz, +-2 g, block data update, no interrupts, and read by polling.
 */
#ifndef BEAM_ACCEL_H
#define BEAM_ACCEL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BEAM_ACCEL_I2C_ADDR   0x19   /* SDO/SA0 tied to +3V3 on YOKE (all three parts answer here) */

#define BEAM_ACCEL_ID_MSK     0x11   /* MSKSEMI LIS2DW12TR-MS */
#define BEAM_ACCEL_ID_LIS2DH  0x33   /* ST LIS2DH12 */
#define BEAM_ACCEL_ID_LIS2DW  0x44   /* ST LIS2DW12 */

typedef enum {
    BEAM_ACCEL_NONE = 0,
    BEAM_ACCEL_MSK_LIS2DW12_MS,
    BEAM_ACCEL_ST_LIS2DH12,
    BEAM_ACCEL_ST_LIS2DW12,
} beam_accel_kind_t;

/* Register access. `reg` is the 7-bit register address exactly as passed by the driver (it already
 * carries the auto-increment bit where the part needs one): send it, then read/write n bytes.
 * Return true when every byte was acknowledged. */
typedef struct {
    bool (*read)(void *ctx, uint8_t reg, uint8_t *buf, size_t n);
    bool (*write)(void *ctx, uint8_t reg, uint8_t val);
    void *ctx;
} beam_accel_bus_t;

typedef struct {
    beam_accel_bus_t bus;
    beam_accel_kind_t kind;
    uint8_t who_am_i;        /* last value read from 0x0F (0 if the bus did not answer) */
    uint8_t out_reg;         /* sub-address used for the 6-byte output read */
    float g_per_lsb;         /* scale of the 16-bit left-justified sample */
} beam_accel_t;

/* Probe WHO_AM_I and configure the part. False if the bus fails, the ID is unknown or a register
 * does not read back as written; a->kind is then BEAM_ACCEL_NONE and a->who_am_i shows what answered. */
bool beam_accel_init(beam_accel_t *a, const beam_accel_bus_t *bus);

/* One sample in g, in the sensor's own axes (X, Y, Z). False on a bus error or before a successful init. */
bool beam_accel_read(beam_accel_t *a, float g[3]);

const char *beam_accel_name(beam_accel_kind_t kind);

#endif

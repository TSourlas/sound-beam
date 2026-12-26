/*
 * Axis frame of the two gimbal axes and of the YOKE accelerometer. Portable C, host tested
 * (fw/host_test/test_axis.c, test_accel.c).
 *
 * Aiming frame (beam_motion.c), fixed to the base: x forward, y to the unit's left, z up.
 *   pan  > 0: the head turns to its left (counter-clockwise seen from above)
 *   tilt > 0: the head looks up
 * Both TLE5012B read their magnet through the board, from behind. Their raw angle grows when the
 * field turns counter-clockwise seen from the top of the package (datasheet fig. 2-2), and in both
 * joints the sensor turns with the moving part while the magnet stays with the fixed one:
 *   pan : YOKE parts-up, package top faces up. Yoke turns left (CCW from above) -> the field turns
 *         clockwise in the package's view -> raw angle falls.            mech_sign = -1
 *   tilt: TILTENC in hub_left, parts toward the head interior, package top faces the unit's right
 *         (+x of the hub). Looking up is CCW seen from the right -> raw angle falls.  mech_sign = -1
 * These are only the defaults. The first-run aim calibration measures the sign on the built unit.
 *
 *   axis angle   = mech_sign * wrap(raw - mech_zero)
 *   commutation  = raw angle with foc.dir / foc.zero_elec (unchanged)
 *   Vq           = mech_sign * foc.dir * (controller output)
 * A positive Vq turns the rotor towards a growing electrical angle, which is raw * foc.dir. The
 * controller's output is a torque demand towards a growing axis angle, so it needs both signs.
 */
#ifndef BEAM_AXIS_H
#define BEAM_AXIS_H

#include <stdbool.h>
#include <stdint.h>

#include "beam_foc.h"
#include "beam_motion.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Soft limits in the aiming frame (after mech_sign), degrees. Tilt: -95 looks down, +65 looks up. */
#define BEAM_PAN_LIM_DEG 170.0f
#define BEAM_TILT_MIN_DEG (-95.0f)
#define BEAM_TILT_MAX_DEG 65.0f

#define BEAM_PAN_MECH_SIGN_DEFAULT (-1)
#define BEAM_TILT_MECH_SIGN_DEFAULT (-1)

typedef struct {
    beam_foc_cfg_t foc;        /* electrical alignment (motor calibration) */
    float mech_zero;           /* raw encoder angle (rad) with the head straight ahead and level */
    int8_t mech_sign;          /* +1 / -1: axis angle = mech_sign * wrap(raw - mech_zero) */
    bool calibrated;           /* foc is valid */
    bool mech_calibrated;      /* mech_zero and mech_sign come from the aim calibration */
    uint8_t rsvd;
} beam_axis_cal_t;

/* Axis angle (rad, -pi..pi) in the aiming frame for a raw encoder angle. */
float beam_axis_pos(const beam_axis_cal_t *c, float enc);
/* Vq for a controller output u (V, positive = towards a growing axis angle). */
float beam_axis_vq(const beam_axis_cal_t *c, float u);

/* One control step of an axis: raw encoder angle in, three PWM duties out. Returns the axis angle.
 * *settled is the trajectory's settled flag, *vq the applied q voltage. A stalled axis gets 0 V. */
float beam_axis_step(const beam_axis_cal_t *c, beam_traj_t *traj, beam_axis_ctl_t *ctl, float goal, float enc,
                     float vbus, float dt, float duty[3], bool *settled, float *vq);

/* Aim calibration, sign step. enc_zero was read with the head straight ahead and level, enc_moved
 * after the person turned the head towards POSITIVE (pan: to its left, tilt: up). */
enum {
    BEAM_AXIS_MOVE_OK = 0,
    BEAM_AXIS_MOVE_TOO_SMALL = -1,   /* under 10 deg: cannot tell the direction from noise or a nudge */
    BEAM_AXIS_MOVE_TOO_LARGE = -2,   /* over 120 deg: could be the short way round the other side */
};
int beam_axis_sign_from_move(float enc_zero, float enc_moved, int *sign);

/* ------------------------------------------------------------------ YOKE accelerometer
 * U2 (MSKSEMI LIS2DW12TR-MS) on the parts-up YOKE board at 0 deg. Sensor +X points to the unit's
 * left, +Y to its rear, +Z up (datasheet page 3 and the footprint). */
/* Sensor axes -> hub axes (X to the right arm, Y forward, Z up): {-1, -1, +1}, no swap. */
extern const float BEAM_ACC_AXIS_SIGN[3];
void beam_acc_sensor_to_hub(const float s[3], float hub[3]);
/* Hub axes on the yoke at pan angle `pan` -> aiming frame of the base (x forward, y left, z up). */
void beam_acc_hub_to_base(const float hub[3], float pan, float base[3]);

#ifdef __cplusplus
}
#endif
#endif

/* Voltage-mode FOC for the gimbal motors (SimpleFOC-style), portable C. */
#ifndef BEAM_FOC_H
#define BEAM_FOC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int pole_pairs;          /* GM3506: 11 */
    int dir;                 /* +1 / -1: encoder vs electrical direction (from calibration) */
    float zero_elec;         /* electrical angle at encoder zero (rad, from calibration) */
} beam_foc_cfg_t;

/* Electrical angle (rad, 0..2pi) for a mechanical encoder angle (rad). */
float beam_foc_elec_angle(const beam_foc_cfg_t *c, float mech_rad);

/* Inverse Park + midpoint-clamp SVPWM. vq/vd in volts, vbus in volts.
 * Writes duty[3] in 0..1 (centre-aligned PWM compare = duty * TOP). */
void beam_foc_svpwm(float vq, float vd, float elec, float vbus, float duty[3]);

/* Calibration helper: given the encoder angles measured while a fixed voltage vector is
 * stepped through electrical angles 0, pi/2, ..., (n steps forward then back), return the
 * direction and zero offset. mech[i] are the settled readings for elec[i]. */
int beam_foc_calibrate(const float *elec, const float *mech, int n, int pole_pairs, beam_foc_cfg_t *out);

#ifdef __cplusplus
}
#endif
#endif

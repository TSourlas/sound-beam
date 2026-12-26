/* Gimbal motors: 2 x GM3506 on DRV8876 half-bridges, voltage-mode FOC at 5 kHz on core 0. */
#ifndef MOTORS_H
#define MOTORS_H
#include <stdbool.h>
#include <stdint.h>
#include "beam_axis.h"
#include "beam_foc.h"
#include "beam_motion.h"

enum { AX_PAN = 0, AX_TILT = 1 };

/* Stored per axis: electrical alignment (foc, calibrated) and the axis frame (mech_zero, mech_sign,
 * mech_calibrated). See beam_axis.h for the sign rules. */
typedef beam_axis_cal_t motor_cal_t;

typedef struct {
    float pos[2];              /* axis angles (rad), aiming frame: mech_sign * wrap(raw - mech_zero) */
    float enc_raw[2];          /* last good raw encoder angles (rad) */
    bool enc_ok[2];            /* the last encoder read passed its CRC and status check */
    float vel[2];
    float vq[2];
    bool settled[2];
    bool stalled[2];
    uint32_t enc_err[2];
    uint32_t isr_cycles;       /* last ISR duration */
} motor_state_t;

extern volatile motor_state_t g_mot;

void motors_init(const motor_cal_t cal[2]);
void motors_enable(bool on);              /* DRV8876 nSLEEP + FOC loop running */
void motors_set_goal(float pan, float tilt);
void motors_set_quiet(bool night);        /* slower limits + lower Vq cap */
/* Blocking per-axis electrical alignment (setup page / first boot): steps the voltage vector
 * through 2 electrical turns each way and fits direction and zero. */
int motors_calibrate_axis(int ax, motor_cal_t *out);
/* Aim calibration: raw encoder angle now (false if the last read failed), and the new axis frame.
 * motors_set_mech is for a stopped loop (motors_enable(false)); the head does not move. */
bool motors_raw_angle(int ax, float *rad);
void motors_set_mech(int ax, float mech_zero, int mech_sign);
float motors_vbus(void);
void motors_set_vbus(float v);
#endif

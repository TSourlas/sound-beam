/*
 * Beam motion: jerk-limited trajectory, axis position controller (voltage mode), aiming
 * (camera bearing -> pan/tilt with mount handling, ear offset, deadband, cable-wrap limits),
 * stall detection and mount detection. Portable C; angles in radians unless noted.
 */
#ifndef BEAM_MOTION_H
#define BEAM_MOTION_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BEAM_DEG (0.017453292519943f)

/* ------------------------------------------------------------------ trajectory */
typedef struct {
    float v_max, a_max, j_max;      /* rad/s, rad/s^2, rad/s^3 */
    float p, v, a;                  /* state */
    float pmin, pmax;               /* hard limits of this axis */
} beam_traj_t;

void beam_traj_init(beam_traj_t *t, float p0, float v_max, float a_max, float j_max, float pmin, float pmax);
/* Advance one step of dt towards target (clamped to the limits). Returns true when settled. */
bool beam_traj_step(beam_traj_t *t, float target, float dt);

/* ------------------------------------------------------------------ axis controller */
typedef struct {
    float kp_pos;                   /* (rad/s) per rad */
    float kp_vel, ki_vel;           /* V per (rad/s), V per rad */
    float k_emf;                    /* V per (rad/s): back-EMF feed-forward */
    float k_acc;                    /* V per (rad/s^2): inertia feed-forward */
    float vq_max;                   /* V (quiet / thermal limit) */
    float vel_tf;                   /* velocity filter time constant (s) */
    /* state */
    float vel_est, last_meas, integ;
    bool primed;
    /* stall detection */
    float stall_err, stall_time, stall_timer;
    bool stalled;
} beam_axis_ctl_t;

void beam_axis_ctl_init(beam_axis_ctl_t *c);
/* Returns Vq for the measured angle, given the trajectory set-point. */
float beam_axis_ctl_step(beam_axis_ctl_t *c, const beam_traj_t *ref, float meas, float dt);

/* ------------------------------------------------------------------ mount / gravity */
typedef enum { MOUNT_UPRIGHT = 0, MOUNT_INVERTED = 1, MOUNT_SIDEWAYS = 2 } beam_mount_det_t;
typedef struct {
    float g[3];                     /* low-passed gravity in the base frame (unit vector, points down) */
    float tau;
    beam_mount_det_t mount;
    bool valid;
} beam_gravity_t;

void beam_gravity_init(beam_gravity_t *g);
/* acc in g units in the base frame (accelerometer axes already rotated to the base frame) */
void beam_gravity_update(beam_gravity_t *g, const float acc[3], float dt);

/* ------------------------------------------------------------------ aiming */
typedef struct {
    float deadband;                 /* rad, hold when the new aim is within this of the goal */
    float debounce_s;               /* how long a target must sit outside the deadband */
    float ear_drop_m;               /* ear point below the face centre (m), ~0.06 */
    float user_az, user_el;         /* user aim offset (rad) */
    float pan_lim, tilt_min, tilt_max;
    /* state */
    float goal_pan, goal_tilt;
    float out_timer;
    bool holding;
} beam_aim_t;

void beam_aim_init(beam_aim_t *a);

/* Camera-frame bearing (az +left, el +up, rad) seen with the head at (pan, tilt) -> base-frame
 * pan/tilt that points the boresight at it. */
void beam_aim_bearing_to_pantilt(float pan, float tilt, float az, float el, float *pan_o, float *tilt_o);

/* Full aim update: owner bearing (camera frame, measured with the head at pan_cap/tilt_cap at
 * capture time), distance (m, <= 0 unknown), gravity (for the ear offset direction).
 * Applies ear offset, user offset, limits, deadband. Returns true if the goal changed. */
bool beam_aim_update(beam_aim_t *a, float pan_cap, float tilt_cap, float az, float el, float dist_m,
                     const beam_gravity_t *g, float dt);

#ifdef __cplusplus
}
#endif
#endif

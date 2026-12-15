/**
 * @file    pos_control.h
 * @brief   Horizontal Position & Velocity Controller (Loiter / POS_HOLD @ 50Hz).
 * @details Cascaded P-PID architecture in Earth NED frame:
 *            - Outer P loop: Horizontal position error (N, E) -> Velocity setpoint (Vx_sp, Vy_sp)
 *            - Inner PID loop: Velocity error -> Desired NED acceleration -> Body tilt (Roll, Pitch)
 *          When pilot sticks are deflected outside deadband, commands body-frame velocity directly
 *          and unlocks position hold until sticks return to center.
 */

#ifndef POS_CONTROL_H
#define POS_CONTROL_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  /* Tuning Gains */
  float p_pos;               /* Position P gain [1/s] (default: 0.8) */
  float p_vel;               /* Velocity P gain [(m/s^2)/(m/s)] (default: 1.6) */
  float i_vel;               /* Velocity I gain [(m/s^2)/m] (default: 0.35) */
  float d_vel;               /* Velocity D gain [(m/s^2)/(m/s^2)] (default: 0.08) */

  /* Kinematic & Safety Limits */
  float max_vel_xy;          /* Max horizontal velocity [m/s] (default: 2.5) */
  float max_tilt_rad;        /* Max tilt angle [rad] (default: 20 deg = 0.349066 rad) */
  float deadband;            /* Stick deadband around center (default: 0.08) */
  float integ_max;           /* Max velocity integrator [m/s^2] (default: 2.0) */

  /* Internal States */
  float target_x;            /* Locked North target [m] */
  float target_y;            /* Locked East target [m] */
  bool  pos_locked;          /* True when holding locked horizontal position */
  float integrator[2];       /* Velocity PID integrators [North, East] */
  float prev_vel_err[2];     /* Previous velocity errors [North, East] */
  float d_lpf[2];            /* Filtered derivative terms [North, East] */

  /* Diagnostics */
  float last_vx_sp;          /* Last North velocity setpoint [m/s] */
  float last_vy_sp;          /* Last East velocity setpoint [m/s] */
  float last_roll_sp_rad;    /* Last commanded roll angle [rad] */
  float last_pitch_sp_rad;   /* Last commanded pitch angle [rad] */
} pos_controller_t;

void pos_control_init(pos_controller_t *ctrl);

void pos_control_set_gains(pos_controller_t *ctrl,
                           float p_pos, float p_vel, float i_vel, float d_vel);

void pos_control_reset(pos_controller_t *ctrl, float current_x, float current_y);

void pos_control_update(pos_controller_t *ctrl,
                        float stick_roll, float stick_pitch,
                        float pos_x, float pos_y,
                        float vel_x, float vel_y,
                        float yaw_rad, bool in_air, float dt,
                        float *out_roll_rad, float *out_pitch_rad);

#ifdef __cplusplus
}
#endif

#endif /* POS_CONTROL_H */

/**
 * @file    pos_control.c
 * @brief   Horizontal Position & Velocity Controller Implementation (@ 50Hz).
 */

#include "pos_control.h"
#include "attitude_control.h"
#include <math.h>
#include <string.h>

#define POS_GRAVITY_MSS       9.80665f
#define POS_D_LPF_TAU_S       0.04f
#define POS_DEFAULT_MAX_TILT  0.349066f /* 20.0 degrees */

static float clampf_pos(float v, float lo, float hi) {
  if (!isfinite(v)) return lo;
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static float rescale_stick(float stick, float deadband) {
  float a = fabsf(stick);
  if (a <= deadband) {
    return 0.0f;
  }
  float norm = (a - deadband) / (1.0f - deadband);
  if (norm > 1.0f) norm = 1.0f;
  return (stick >= 0.0f) ? norm : -norm;
}

void pos_control_init(pos_controller_t *ctrl) {
  if (ctrl == NULL) return;
  memset(ctrl, 0, sizeof(*ctrl));

  ctrl->p_pos        = 0.80f;
  ctrl->p_vel        = 1.60f;
  ctrl->i_vel        = 0.35f;
  ctrl->d_vel        = 0.08f;
  ctrl->max_vel_xy   = 2.50f;
  ctrl->max_tilt_rad = POS_DEFAULT_MAX_TILT;
  ctrl->deadband     = 0.08f;
  ctrl->integ_max    = 2.00f;
}

void pos_control_set_gains(pos_controller_t *ctrl,
                           float p_pos, float p_vel, float i_vel, float d_vel) {
  if (ctrl == NULL) return;
  ctrl->p_pos = clampf_pos(p_pos, 0.05f, 5.0f);
  ctrl->p_vel = clampf_pos(p_vel, 0.10f, 10.0f);
  ctrl->i_vel = clampf_pos(i_vel, 0.00f, 5.0f);
  ctrl->d_vel = clampf_pos(d_vel, 0.00f, 2.0f);
}

void pos_control_reset(pos_controller_t *ctrl, float current_x, float current_y) {
  if (ctrl == NULL) return;
  ctrl->target_x = isfinite(current_x) ? current_x : 0.0f;
  ctrl->target_y = isfinite(current_y) ? current_y : 0.0f;
  ctrl->pos_locked = false;
  ctrl->integrator[0] = 0.0f;
  ctrl->integrator[1] = 0.0f;
  ctrl->prev_vel_err[0] = 0.0f;
  ctrl->prev_vel_err[1] = 0.0f;
  ctrl->d_lpf[0] = 0.0f;
  ctrl->d_lpf[1] = 0.0f;
  ctrl->last_vx_sp = 0.0f;
  ctrl->last_vy_sp = 0.0f;
  ctrl->last_roll_sp_rad = 0.0f;
  ctrl->last_pitch_sp_rad = 0.0f;
}

void pos_control_update(pos_controller_t *ctrl,
                        float stick_roll, float stick_pitch,
                        float pos_x, float pos_y,
                        float vel_x, float vel_y,
                        float yaw_rad, bool in_air, float dt,
                        float *out_roll_rad, float *out_pitch_rad) {
  if (ctrl == NULL || out_roll_rad == NULL || out_pitch_rad == NULL) {
    return;
  }

  if (!in_air || dt <= 1e-4f || dt > 0.25f ||
      !isfinite(pos_x) || !isfinite(pos_y) ||
      !isfinite(vel_x) || !isfinite(vel_y) || !isfinite(yaw_rad)) {
    pos_control_reset(ctrl, pos_x, pos_y);
    *out_roll_rad  = 0.0f;
    *out_pitch_rad = 0.0f;
    return;
  }

  float cos_y = cosf(yaw_rad);
  float sin_y = sinf(yaw_rad);

  bool sticks_centered = (fabsf(stick_roll) < ctrl->deadband &&
                          fabsf(stick_pitch) < ctrl->deadband);

  float vx_sp = 0.0f;
  float vy_sp = 0.0f;

  if (sticks_centered) {
    if (!ctrl->pos_locked) {
      ctrl->target_x = pos_x;
      ctrl->target_y = pos_y;
      ctrl->pos_locked = true;
    }
    vx_sp = ctrl->p_pos * (ctrl->target_x - pos_x);
    vy_sp = ctrl->p_pos * (ctrl->target_y - pos_y);
  } else {
    ctrl->pos_locked = false;
    ctrl->target_x = pos_x;
    ctrl->target_y = pos_y;

    float v_body_x = rescale_stick(stick_pitch, ctrl->deadband) * ctrl->max_vel_xy;
    float v_body_y = rescale_stick(stick_roll,  ctrl->deadband) * ctrl->max_vel_xy;

    vx_sp = v_body_x * cos_y - v_body_y * sin_y;
    vy_sp = v_body_x * sin_y + v_body_y * cos_y;
  }

  /* Clamp horizontal velocity setpoint norm to max_vel_xy */
  float v_norm = sqrtf(vx_sp * vx_sp + vy_sp * vy_sp);
  if (v_norm > ctrl->max_vel_xy && v_norm > 1e-4f) {
    float scale = ctrl->max_vel_xy / v_norm;
    vx_sp *= scale;
    vy_sp *= scale;
  }

  ctrl->last_vx_sp = vx_sp;
  ctrl->last_vy_sp = vy_sp;

  /* Inner Velocity PID in NED (0 = North, 1 = East) */
  float vel_sp[2]   = { vx_sp, vy_sp };
  float vel_meas[2] = { vel_x, vel_y };
  float accel_ned[2] = { 0.0f, 0.0f };
  float alpha = dt / (POS_D_LPF_TAU_S + dt);

  for (int axis = 0; axis < 2; axis++) {
    float err = vel_sp[axis] - vel_meas[axis];
    float d_raw = (err - ctrl->prev_vel_err[axis]) / dt;
    ctrl->prev_vel_err[axis] = err;
    ctrl->d_lpf[axis] += alpha * (d_raw - ctrl->d_lpf[axis]);

    ctrl->integrator[axis] = clampf_pos(ctrl->integrator[axis] + err * ctrl->i_vel * dt,
                                        -ctrl->integ_max, ctrl->integ_max);

    accel_ned[axis] = ctrl->p_vel * err +
                      ctrl->integrator[axis] +
                      ctrl->d_vel * ctrl->d_lpf[axis];
  }

  /* Rotate NED acceleration to Body FRD frame */
  float ax_body =  accel_ned[0] * cos_y + accel_ned[1] * sin_y;
  float ay_body = -accel_ned[0] * sin_y + accel_ned[1] * cos_y;

  /* Convert horizontal acceleration to Roll/Pitch tilt angles */
  float roll_sp  =  atan2f(ay_body, POS_GRAVITY_MSS);
  float pitch_sp = -atan2f(ax_body, POS_GRAVITY_MSS);

  attitude_control_clamp_tilt(&roll_sp, &pitch_sp, ctrl->max_tilt_rad);

  ctrl->last_roll_sp_rad  = roll_sp;
  ctrl->last_pitch_sp_rad = pitch_sp;

  *out_roll_rad  = roll_sp;
  *out_pitch_rad = pitch_sp;
}

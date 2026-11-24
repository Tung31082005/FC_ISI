/**
 * @file    rate_control.c
 * @brief   Angular Rate Controller Implementation @ 1000Hz.
 * @details Conforms to PX4 Autopilot (`mc_rate_control`).
 */

#include "rate_control.h"

void rate_control_init(rate_controller_t *ctrl) {
  if (ctrl == NULL) {
    return;
  }

  /* Roll rate controller: Kp=0.20, Ki=0.80, Kd=0.003, Kff=0.0, clamp=[-1.0, 1.0], integ=[-0.4, 0.4], d_lp=30Hz */
  pid_init(&ctrl->pid_roll,
           0.20f, 0.80f, 0.003f, 0.0f,
           -1.0f, 1.0f,
           0.40f, 30.0f);

  /* Pitch rate controller: Symmetric with Roll */
  pid_init(&ctrl->pid_pitch,
           0.20f, 0.80f, 0.003f, 0.0f,
           -1.0f, 1.0f,
           0.40f, 30.0f);

  /* Yaw rate controller: Propeller counter-torque reaction (Higher Kp, Kd=0 to avoid motor singing) */
  pid_init(&ctrl->pid_yaw,
           0.30f, 0.80f, 0.000f, 0.0f,
           -1.0f, 1.0f,
           0.40f, 0.0f);

  ctrl->torque_sp[0] = 0.0f;
  ctrl->torque_sp[1] = 0.0f;
  ctrl->torque_sp[2] = 0.0f;
  ctrl->in_air = false;
  ctrl->update_count = 0;
}

void rate_control_reset(rate_controller_t *ctrl) {
  if (ctrl == NULL) {
    return;
  }
  pid_reset(&ctrl->pid_roll);
  pid_reset(&ctrl->pid_pitch);
  pid_reset(&ctrl->pid_yaw);

  ctrl->torque_sp[0] = 0.0f;
  ctrl->torque_sp[1] = 0.0f;
  ctrl->torque_sp[2] = 0.0f;
  ctrl->in_air = false;
}

void rate_control_set_gains(rate_controller_t *ctrl, uint8_t axis,
                            float kp, float ki, float kd, float kff) {
  if (ctrl == NULL) {
    return;
  }
  switch (axis) {
    case 0: /* Roll */
      pid_set_gains(&ctrl->pid_roll, kp, ki, kd, kff);
      break;
    case 1: /* Pitch */
      pid_set_gains(&ctrl->pid_pitch, kp, ki, kd, kff);
      break;
    case 2: /* Yaw */
      pid_set_gains(&ctrl->pid_yaw, kp, ki, kd, kff);
      break;
    default:
      break;
  }
}

void rate_control_update(rate_controller_t *ctrl,
                         const float rate_sp[3],
                         const float rate_meas[3],
                         float dt,
                         bool in_air,
                         float torque_out[3]) {
  if (ctrl == NULL || rate_sp == NULL || rate_meas == NULL || dt <= 1e-6f) {
    return;
  }

  ctrl->in_air = in_air;

  /* If on ground (throttle < 10% or disarmed), freeze and clear integrators */
  if (!in_air) {
    ctrl->pid_roll.integrator = 0.0f;
    ctrl->pid_pitch.integrator = 0.0f;
    ctrl->pid_yaw.integrator = 0.0f;
  }

  /* Compute 3-axis independent torque demands */
  float u_roll = pid_update(&ctrl->pid_roll, rate_sp[0], rate_meas[0], dt);
  float u_pitch = pid_update(&ctrl->pid_pitch, rate_sp[1], rate_meas[1], dt);
  float u_yaw = pid_update(&ctrl->pid_yaw, rate_sp[2], rate_meas[2], dt);

  /* Final safety enforcement: zero integrators on ground */
  if (!in_air) {
    ctrl->pid_roll.integrator = 0.0f;
    ctrl->pid_pitch.integrator = 0.0f;
    ctrl->pid_yaw.integrator = 0.0f;
  }

  ctrl->torque_sp[0] = u_roll;
  ctrl->torque_sp[1] = u_pitch;
  ctrl->torque_sp[2] = u_yaw;
  ctrl->update_count++;

  if (torque_out != NULL) {
    torque_out[0] = u_roll;
    torque_out[1] = u_pitch;
    torque_out[2] = u_yaw;
  }
}

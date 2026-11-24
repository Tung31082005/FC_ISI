/**
 * @file    attitude_control.c
 * @brief   Outer-Loop Angle / Attitude Controller Implementation (@ 250Hz).
 * @details Implements Quaternion error kinematics and Square Root controller
 *          directly cross-referenced against PX4 mc_att_control.
 */

#include "attitude_control.h"
#include <math.h>

void attitude_control_init(attitude_controller_t *ctrl) {
  if (ctrl == NULL) {
    return;
  }

  /* Default gains optimized for 5" / 450 Quadrotor */
  ctrl->p_roll        = 6.5f;
  ctrl->p_pitch       = 6.5f;
  ctrl->p_yaw         = 3.5f;

  ctrl->max_accel_rp  = 20.0f; /* rad/s^2 */
  ctrl->max_accel_yaw = 10.0f; /* rad/s^2 */

  ctrl->max_rate_rp   = 4.0f;  /* rad/s (~230 deg/s) */
  ctrl->max_rate_yaw  = 3.0f;  /* rad/s (~170 deg/s) */

  ctrl->max_tilt_rad  = 45.0f * DEG_TO_RAD_F; /* 0.785398 rad */

  ctrl->last_rate_sp[0] = 0.0f;
  ctrl->last_rate_sp[1] = 0.0f;
  ctrl->last_rate_sp[2] = 0.0f;

  ctrl->last_rot_err[0] = 0.0f;
  ctrl->last_rot_err[1] = 0.0f;
  ctrl->last_rot_err[2] = 0.0f;
}

float attitude_control_sqrt_p(float error, float p_gain, float max_accel) {
  if (p_gain <= 0.0f || max_accel <= 0.0f) {
    return 0.0f;
  }

  /* Linear to square root transition threshold */
  float e_thresh = max_accel / (p_gain * p_gain);
  float abs_err = fabsf(error);

  if (abs_err <= e_thresh) {
    /* Linear region */
    return p_gain * error;
  } else {
    /* Square root region (Kinematic parabolic deceleration stopping curve) */
    float sign = (error > 0.0f) ? 1.0f : -1.0f;
    float radicand = 2.0f * max_accel * abs_err - max_accel * e_thresh;
    if (radicand < 0.0f) {
      radicand = 0.0f;
    }
    return sign * sqrtf(radicand);
  }
}

void attitude_control_clamp_tilt(float *roll_sp, float *pitch_sp, float max_tilt_rad) {
  if (roll_sp == NULL || pitch_sp == NULL || max_tilt_rad <= 0.0f) {
    return;
  }

  float r = *roll_sp;
  float p = *pitch_sp;
  float tilt_sq = r * r + p * p;

  if (tilt_sq > max_tilt_rad * max_tilt_rad && tilt_sq > 1e-9f) {
    float tilt = sqrtf(tilt_sq);
    float scale = max_tilt_rad / tilt;
    *roll_sp = r * scale;
    *pitch_sp = p * scale;
  }
}

void attitude_control_update(attitude_controller_t *ctrl,
                             const quaternion_t *q_current,
                             const quaternion_t *q_target,
                             float rate_sp[3]) {
  if (ctrl == NULL || rate_sp == NULL) {
    return;
  }

  /* Zero out defaults */
  rate_sp[0] = 0.0f;
  rate_sp[1] = 0.0f;
  rate_sp[2] = 0.0f;

  if (q_current == NULL || q_target == NULL) {
    return;
  }

  /* Sanity checks: Verify valid quaternions */
  if (!quat_is_valid(q_current) || !quat_is_valid(q_target)) {
    return;
  }

  /* Normalize copies */
  quaternion_t qc = *q_current;
  quaternion_t qt = *q_target;
  quat_normalize(&qc);
  quat_normalize(&qt);

  /* Compute Quaternion Error in Body Frame: q_err = q_curr^-1 * q_target */
  quaternion_t qc_conj;
  quat_conjugate(&qc_conj, &qc);

  quaternion_t q_err;
  quat_multiply(&q_err, &qc_conj, &qt);

  /* Shortest path convention: If real part is negative, invert quaternion.
   * This guarantees rotation angle <= 180 deg and prevents 360 deg spin-around. */
  if (q_err.q0 < 0.0f) {
    q_err.q0 = -q_err.q0;
    q_err.q1 = -q_err.q1;
    q_err.q2 = -q_err.q2;
    q_err.q3 = -q_err.q3;
  }

  /* Rotation vector error representation (small-angle approximation for SO(3)):
   * e_rot = 2 * [q_err.x, q_err.y, q_err.z] */
  float e_roll  = 2.0f * q_err.q1;
  float e_pitch = 2.0f * q_err.q2;
  float e_yaw   = 2.0f * q_err.q3;

  /* Save diagnostic error vector */
  ctrl->last_rot_err[0] = e_roll;
  ctrl->last_rot_err[1] = e_pitch;
  ctrl->last_rot_err[2] = e_yaw;

  /* Square Root Controller per axis */
  float p_cmd = attitude_control_sqrt_p(e_roll, ctrl->p_roll, ctrl->max_accel_rp);
  float q_cmd = attitude_control_sqrt_p(e_pitch, ctrl->p_pitch, ctrl->max_accel_rp);
  float r_cmd = attitude_control_sqrt_p(e_yaw, ctrl->p_yaw, ctrl->max_accel_yaw);

  /* Rate Saturation Clamping */
  p_cmd = constrain_float(p_cmd, -ctrl->max_rate_rp, ctrl->max_rate_rp);
  q_cmd = constrain_float(q_cmd, -ctrl->max_rate_rp, ctrl->max_rate_rp);
  r_cmd = constrain_float(r_cmd, -ctrl->max_rate_yaw, ctrl->max_rate_yaw);

  /* Assign outputs */
  rate_sp[0] = p_cmd;
  rate_sp[1] = q_cmd;
  rate_sp[2] = r_cmd;

  ctrl->last_rate_sp[0] = p_cmd;
  ctrl->last_rate_sp[1] = q_cmd;
  ctrl->last_rate_sp[2] = r_cmd;
}

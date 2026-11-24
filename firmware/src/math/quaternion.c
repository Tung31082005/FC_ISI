/**
 * @file    quaternion.c
 * @brief   Implementation of Hamilton Quaternion operations for aerospace attitude.
 */

#include "quaternion.h"
#include <string.h>

void quat_init(quaternion_t *q, float q0, float q1, float q2, float q3) {
  q->q0 = q0;
  q->q1 = q1;
  q->q2 = q2;
  q->q3 = q3;
}

void quat_identity(quaternion_t *q) {
  q->q0 = 1.0f;
  q->q1 = 0.0f;
  q->q2 = 0.0f;
  q->q3 = 0.0f;
}

bool quat_is_valid(const quaternion_t *q) {
  if (q == NULL) {
    return false;
  }
  if (isnan(q->q0) || isnan(q->q1) || isnan(q->q2) || isnan(q->q3)) {
    return false;
  }
  if (isinf(q->q0) || isinf(q->q1) || isinf(q->q2) || isinf(q->q3)) {
    return false;
  }
  float n_sq = quat_norm_sq(q);
  if (n_sq < 1e-8f || n_sq > 100.0f) {
    return false;
  }
  return true;
}

bool quat_recover_if_invalid(quaternion_t *q, const quaternion_t *last_valid) {
  if (quat_is_valid(q)) {
    return true;
  }

  if (last_valid != NULL && quat_is_valid(last_valid)) {
    *q = *last_valid;
    quat_normalize(q);
  } else {
    quat_identity(q);
  }
  return false;
}

float quat_norm(const quaternion_t *q) {
  return sqrtf(quat_norm_sq(q));
}

void quat_normalize(quaternion_t *q) {
  float n_sq = quat_norm_sq(q);
  if (n_sq < 1e-12f) {
    quat_identity(q);
    return;
  }
  float inv_n = 1.0f / sqrtf(n_sq);
  q->q0 *= inv_n;
  q->q1 *= inv_n;
  q->q2 *= inv_n;
  q->q3 *= inv_n;
}

void quat_multiply(quaternion_t *out, const quaternion_t *qa, const quaternion_t *qb) {
  /* Temporary variables to safely support in-place multiplication (out == qa or out == qb) */
  float a0 = qa->q0, a1 = qa->q1, a2 = qa->q2, a3 = qa->q3;
  float b0 = qb->q0, b1 = qb->q1, b2 = qb->q2, b3 = qb->q3;

  out->q0 = a0 * b0 - a1 * b1 - a2 * b2 - a3 * b3;
  out->q1 = a0 * b1 + a1 * b0 + a2 * b3 - a3 * b2;
  out->q2 = a0 * b2 - a1 * b3 + a2 * b0 + a3 * b1;
  out->q3 = a0 * b3 + a1 * b2 - a2 * b1 + a3 * b0;
}

void quat_conjugate(quaternion_t *out, const quaternion_t *q) {
  out->q0 = q->q0;
  out->q1 = -q->q1;
  out->q2 = -q->q2;
  out->q3 = -q->q3;
}

void quat_to_euler(const quaternion_t *q, float *roll, float *pitch, float *yaw) {
  /* Roll (x-axis rotation) */
  float sinr_cosp = 2.0f * (q->q0 * q->q1 + q->q2 * q->q3);
  float cosr_cosp = 1.0f - 2.0f * (q->q1 * q->q1 + q->q2 * q->q2);
  float r = atan2f(sinr_cosp, cosr_cosp);

  /* Pitch (y-axis rotation) - Clamped strictly to [-1.0f, +1.0f] to prevent Gimbal Lock NaN */
  float sinp = 2.0f * (q->q0 * q->q2 - q->q3 * q->q1);
  float p;
  if (fabsf(sinp) >= 1.0f) {
    p = copysignf(M_HALFPI_F, sinp); /* Gimbal lock singularity at +/-90 degrees */
  } else {
    p = asinf(sinp);
  }

  /* Yaw (z-axis rotation) */
  float siny_cosp = 2.0f * (q->q0 * q->q3 + q->q1 * q->q2);
  float cosy_cosp = 1.0f - 2.0f * (q->q2 * q->q2 + q->q3 * q->q3);
  float y = atan2f(siny_cosp, cosy_cosp);

  if (roll != NULL) {
    *roll = r;
  }
  if (pitch != NULL) {
    *pitch = p;
  }
  if (yaw != NULL) {
    *yaw = y;
  }
}

void quat_from_euler(quaternion_t *q, float roll, float pitch, float yaw) {
  float half_roll  = roll * 0.5f;
  float half_pitch = pitch * 0.5f;
  float half_yaw   = yaw * 0.5f;

  float cr = cosf(half_roll);
  float sr = sinf(half_roll);
  float cp = cosf(half_pitch);
  float sp = sinf(half_pitch);
  float cy = cosf(half_yaw);
  float sy = sinf(half_yaw);

  q->q0 = cr * cp * cy + sr * sp * sy;
  q->q1 = sr * cp * cy - cr * sp * sy;
  q->q2 = cr * sp * cy + sr * cp * sy;
  q->q3 = cr * cp * sy - sr * sp * cy;

  quat_normalize(q);
}

void quat_from_dcm(quaternion_t *q, const float R[3][3]) {
  float tr = R[0][0] + R[1][1] + R[2][2];
  if (tr > 0.0f) {
    float s = sqrtf(tr + 1.0f) * 2.0f; /* s = 4 * q0 */
    float inv_s = 1.0f / s;
    q->q0 = 0.25f * s;
    q->q1 = (R[2][1] - R[1][2]) * inv_s;
    q->q2 = (R[0][2] - R[2][0]) * inv_s;
    q->q3 = (R[1][0] - R[0][1]) * inv_s;
  } else if ((R[0][0] > R[1][1]) && (R[0][0] > R[2][2])) {
    float s = sqrtf(1.0f + R[0][0] - R[1][1] - R[2][2]) * 2.0f; /* s = 4 * q1 */
    float inv_s = 1.0f / s;
    q->q0 = (R[2][1] - R[1][2]) * inv_s;
    q->q1 = 0.25f * s;
    q->q2 = (R[0][1] + R[1][0]) * inv_s;
    q->q3 = (R[0][2] + R[2][0]) * inv_s;
  } else if (R[1][1] > R[2][2]) {
    float s = sqrtf(1.0f + R[1][1] - R[0][0] - R[2][2]) * 2.0f; /* s = 4 * q2 */
    float inv_s = 1.0f / s;
    q->q0 = (R[0][2] - R[2][0]) * inv_s;
    q->q1 = (R[0][1] + R[1][0]) * inv_s;
    q->q2 = 0.25f * s;
    q->q3 = (R[1][2] + R[2][1]) * inv_s;
  } else {
    float s = sqrtf(1.0f + R[2][2] - R[0][0] - R[1][1]) * 2.0f; /* s = 4 * q3 */
    float inv_s = 1.0f / s;
    q->q0 = (R[1][0] - R[0][1]) * inv_s;
    q->q1 = (R[0][2] + R[2][0]) * inv_s;
    q->q2 = (R[1][2] + R[2][1]) * inv_s;
    q->q3 = 0.25f * s;
  }
  quat_normalize(q);
}

void quat_to_dcm(const quaternion_t *q, float R[3][3]) {
  float q0q0 = q->q0 * q->q0;
  float q1q1 = q->q1 * q->q1;
  float q2q2 = q->q2 * q->q2;
  float q3q3 = q->q3 * q->q3;

  float q0q1 = q->q0 * q->q1;
  float q0q2 = q->q0 * q->q2;
  float q0q3 = q->q0 * q->q3;
  float q1q2 = q->q1 * q->q2;
  float q1q3 = q->q1 * q->q3;
  float q2q3 = q->q2 * q->q3;

  /* Row 0 */
  R[0][0] = q0q0 + q1q1 - q2q2 - q3q3;
  R[0][1] = 2.0f * (q1q2 - q0q3);
  R[0][2] = 2.0f * (q1q3 + q0q2);

  /* Row 1 */
  R[1][0] = 2.0f * (q1q2 + q0q3);
  R[1][1] = q0q0 - q1q1 + q2q2 - q3q3;
  R[1][2] = 2.0f * (q2q3 - q0q1);

  /* Row 2 */
  R[2][0] = 2.0f * (q1q3 - q0q2);
  R[2][1] = 2.0f * (q2q3 + q0q1);
  R[2][2] = q0q0 - q1q1 - q2q2 + q3q3;
}

void quat_rotate_vector_to_earth(const quaternion_t *q, const float v_body[3], float v_earth[3]) {
  float R[3][3];
  quat_to_dcm(q, R);

  v_earth[0] = R[0][0] * v_body[0] + R[0][1] * v_body[1] + R[0][2] * v_body[2];
  v_earth[1] = R[1][0] * v_body[0] + R[1][1] * v_body[1] + R[1][2] * v_body[2];
  v_earth[2] = R[2][0] * v_body[0] + R[2][1] * v_body[1] + R[2][2] * v_body[2];
}

void quat_rotate_vector_to_body(const quaternion_t *q, const float v_earth[3], float v_body[3]) {
  float R[3][3];
  quat_to_dcm(q, R);

  /* Multiply by R^T (Transpose of R) */
  v_body[0] = R[0][0] * v_earth[0] + R[1][0] * v_earth[1] + R[2][0] * v_earth[2];
  v_body[1] = R[0][1] * v_earth[0] + R[1][1] * v_earth[1] + R[2][1] * v_earth[2];
  v_body[2] = R[0][2] * v_earth[0] + R[1][2] * v_earth[1] + R[2][2] * v_earth[2];
}

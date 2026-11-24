/**
 * @file    quaternion.h
 * @brief   Hamilton Quaternion mathematics library for 3D spatial rotation.
 * @details Conforms to aviation NED (North-East-Down) Earth Frame and
 *          FRD (Front-Right-Down) Body Frame standards.
 *          Optimized for ARM Cortex-M4F Single-Precision Hardware FPU.
 */

#ifndef QUATERNION_H
#define QUATERNION_H

#include <stdint.h>
#include <stdbool.h>
#include "fast_math.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 4D Hamilton Quaternion struct [q0, q1, q2, q3]^T
 *        q0 is the scalar real part (w).
 *        q1, q2, q3 are the vector imaginary parts (x, y, z).
 */
typedef struct {
  float q0; /**< Scalar real part (w) */
  float q1; /**< Imaginary i part (x) */
  float q2; /**< Imaginary j part (y) */
  float q3; /**< Imaginary k part (z) */
} quaternion_t;

/**
 * @brief 3D Euler angles representation in aerospace sequence (Z-Y-X Tait-Bryan).
 */
typedef struct {
  float roll;  /**< Roll angle phi in radians [-PI, +PI] around X_body (Front) */
  float pitch; /**< Pitch angle theta in radians [-PI/2, +PI/2] around Y_body (Right) */
  float yaw;   /**< Yaw/Heading angle psi in radians [-PI, +PI] around Z_body (Down) */
} euler_angles_t;

/**
 * @brief Initialize a quaternion with explicit components.
 */
void quat_init(quaternion_t *q, float q0, float q1, float q2, float q3);

/**
 * @brief Set quaternion to identity rotation (zero rotation: q = [1, 0, 0, 0]^T).
 */
void quat_identity(quaternion_t *q);

/**
 * @brief  Verify numerical validity of a quaternion.
 * @return true if all components are finite and norm is non-zero, false if NaN/Inf.
 */
bool quat_is_valid(const quaternion_t *q);

/**
 * @brief  Sanity recovery: if q is corrupted (NaN, Inf, 0-norm), restore from last_valid.
 *         If last_valid is also NULL or corrupted, reset to identity.
 * @return true if q was already valid, false if recovery was triggered.
 */
bool quat_recover_if_invalid(quaternion_t *q, const quaternion_t *last_valid);

/**
 * @brief Calculate the squared norm of a quaternion: q0^2 + q1^2 + q2^2 + q3^2.
 */
static inline float quat_norm_sq(const quaternion_t *q) {
  return q->q0 * q->q0 + q->q1 * q->q1 + q->q2 * q->q2 + q->q3 * q->q3;
}

/**
 * @brief Calculate the Euclidean norm (magnitude) of a quaternion.
 */
float quat_norm(const quaternion_t *q);

/**
 * @brief Normalize a quaternion to unit length: q <- q / ||q||.
 *        Guarantees protection against division by zero.
 */
void quat_normalize(quaternion_t *q);

/**
 * @brief Quaternion Hamilton product: out = qa (x) qb.
 *        Represents sequential rotation: first qb, then qa.
 * @param[out] out Resulting quaternion (safe to alias qa or qb).
 * @param[in]  qa  First quaternion.
 * @param[in]  qb  Second quaternion.
 */
void quat_multiply(quaternion_t *out, const quaternion_t *qa, const quaternion_t *qb);

/**
 * @brief Compute the conjugate of a unit quaternion: q* = [q0, -q1, -q2, -q3]^T.
 *        For unit quaternions, conjugate equals inverse.
 */
void quat_conjugate(quaternion_t *out, const quaternion_t *q);

/**
 * @brief Extract Euler angles (Roll, Pitch, Yaw) from unit quaternion.
 * @param[in]  q     Input unit quaternion (Body to Earth).
 * @param[out] roll  Roll angle phi in radians [-PI, +PI].
 * @param[out] pitch Pitch angle theta in radians [-PI/2, +PI/2].
 * @param[out] yaw   Yaw angle psi in radians [-PI, +PI].
 */
void quat_to_euler(const quaternion_t *q, float *roll, float *pitch, float *yaw);

/**
 * @brief Construct a unit quaternion from Euler angles (Roll, Pitch, Yaw).
 *        Sequence: Yaw (Z) -> Pitch (Y) -> Roll (X).
 */
void quat_from_euler(quaternion_t *q, float roll, float pitch, float yaw);

/**
 * @brief Construct a unit quaternion from Direction Cosine Matrix (DCM).
 *        Uses Shepperd's algorithm to avoid numerical division by zero.
 * @param[out] q Resulting unit quaternion.
 * @param[in]  R 3x3 rotation matrix (row-major: R[row][col], Body to NED).
 */
void quat_from_dcm(quaternion_t *q, const float R[3][3]);

/**
 * @brief Construct Direction Cosine Matrix (DCM) from unit quaternion.
 *        Transforms vectors from Body FRD frame to Earth NED frame: v_ned = R * v_body.
 * @param[in]  q Input unit quaternion.
 * @param[out] R 3x3 rotation matrix (row-major: R[row][col]).
 */
void quat_to_dcm(const quaternion_t *q, float R[3][3]);

/**
 * @brief Rotate a 3D vector from Body Frame (FRD) to Earth Frame (NED):
 *        v_earth = R(q) * v_body.
 */
void quat_rotate_vector_to_earth(const quaternion_t *q, const float v_body[3], float v_earth[3]);

/**
 * @brief Rotate a 3D vector from Earth Frame (NED) to Body Frame (FRD):
 *        v_body = R^T(q) * v_earth.
 */
void quat_rotate_vector_to_body(const quaternion_t *q, const float v_earth[3], float v_body[3]);

#ifdef __cplusplus
}
#endif

#endif /* QUATERNION_H */

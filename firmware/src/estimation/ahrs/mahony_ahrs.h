/**
 * @file    mahony_ahrs.h
 * @brief   Mahony SO(3) Attitude & Heading Reference System (AHRS) @ 1000Hz.
 * @details Conforms to aviation NED (North-East-Down) Earth Frame and
 *          FRD (Front-Right-Down) Body Frame standards.
 *          Cross-referenced with PX4 Autopilot attitude_estimator_q.
 *          Features Dual-Stage Soft Accel Gating, Bias Learning Clamping,
 *          Lock-Free Atomic Seqlock, and Hardware FPU optimization.
 */

#ifndef MAHONY_AHRS_H
#define MAHONY_AHRS_H

#include <stdint.h>
#include <stdbool.h>
#include "quaternion.h"
#include "fast_math.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief AHRS State output structure (Atomic snapshot via Seqlock).
 */
typedef struct {
  quaternion_t   q;              /**< Attitude quaternion [q0, q1, q2, q3] (Body to NED) */
  euler_angles_t euler;          /**< Tait-Bryan Euler angles in radians (Roll, Pitch, Yaw) */
  float          roll_deg;       /**< Roll angle in degrees [-180, +180] */
  float          pitch_deg;      /**< Pitch angle in degrees [-90, +90] */
  float          yaw_deg;        /**< Yaw heading in degrees [-180, +180] */
  float          rates_body[3];  /**< Angular velocity in rad/s (p, q, r in Body FRD) */
  float          rates_deg[3];   /**< Angular velocity in deg/s */
  float          gyro_bias[3];   /**< Estimated static/dynamic gyro bias in rad/s */
  float          accel_weight;   /**< Instantaneous soft accel gate weight w_a in [0, 1] */
  uint32_t       timestamp_us;   /**< Microsecond timestamp (hrt_micros) */
  uint32_t       update_count;   /**< Total updates processed */
  bool           converged;      /**< True when initial alignment completed */
  bool           anomaly_detected;/**< True if sensor clipping / magnitude anomaly */
} ahrs_state_t;

/**
 * @brief Configuration parameters for Mahony AHRS filter.
 */
typedef struct {
  float kp;                    /**< Proportional feedback gain (default: 0.4f) */
  float ki;                    /**< Integral feedback gain for bias learning (default: 0.02f) */
  float bias_max_rads;         /**< Maximum gyro bias clamp (default: 0.035 rad/s ~ 2 deg/s) */
  float rate_gate_limit_rads;  /**< Angular rate threshold for bias learning (0.175 rad/s ~ 10 deg/s) */
  float accel_gate_norm;       /**< Normalized gravity deviation window (default: 0.12f ~ 12%) */
  float kp_mag;                /**< Proportional feedback gain for magnetometer (default: 0.20f) */
  float ki_mag;                /**< Integral feedback gain for mag bias learning (default: 0.01f) */
  float mag_nominal_gauss;     /**< Nominal Earth magnetic field magnitude (default: 0.44f Gauss) */
  float mag_gate_norm;         /**< Normalized magnetic field anomaly window (default: 0.35f ~ 35%) */
} ahrs_config_t;

/**
 * @brief Initializes the Mahony AHRS module with default parameters.
 * @param config Pointer to custom configuration (NULL for default).
 */
void mahony_ahrs_init(const ahrs_config_t *config);

/**
 * @brief Resets the AHRS attitude state to level (q = [1, 0, 0, 0]).
 */
void mahony_ahrs_reset(void);

/**
 * @brief Initializes attitude directly from accelerometer vector (Coarse Leveling).
 * @param ax Specific force X in m/s^2.
 * @param ay Specific force Y in m/s^2.
 * @param az Specific force Z in m/s^2.
 * @param initial_yaw_rad Initial heading in radians (e.g. from compass).
 */
void mahony_ahrs_init_from_accel(float ax, float ay, float az, float initial_yaw_rad);

/**
 * @brief Initializes attitude directly from Accelerometer and Magnetometer vectors
 *        using Direct DCM TRIAD Alignment. Completely Gimbal-Lock immune.
 * @param ax, ay, az Specific force in m/s^2 (Body FRD).
 * @param mx, my, mz Magnetometer vector in Gauss or uT (Body FRD).
 * @return true if alignment succeeded, false if degenerate vectors (fallback to accel-only).
 */
bool mahony_ahrs_init_from_accel_mag(float ax, float ay, float az,
                                    float mx, float my, float mz);

/**
 * @brief Primary 1000Hz AHRS estimation update step.
 * @param gx, gy, gz Gyroscope angular rate in rad/s (Body FRD).
 * @param ax, ay, az Accelerometer specific force in m/s^2 (Body FRD).
 * @param dt Measured sampling period in seconds (from hrt_micros).
 */
void mahony_ahrs_update_imu(float gx, float gy, float gz,
                            float ax, float ay, float az,
                            float dt);

/**
 * @brief Update Heading-Only correction and Mag Anomaly Rejection from 3D Magnetometer (10-50Hz).
 * @details Conforms to PX4 attitude_estimator_q protocol:
 *          1. Validates field strength ||m|| against nominal Earth field (auto-gates distortion).
 *          2. Rotates normalized mag to Earth NED, projects horizontal component to maintain dip.
 *          3. Computes 3D error vector and projects solely onto Body Vertical Axis (v_up).
 *          4. Stores projected error and weight for Zero-Order Hold (ZOH) across 1000Hz IMU steps.
 * @param mx, my, mz Magnetometer field vector in Gauss or uT (Body FRD).
 * @return true if measurement was accepted, false if rejected as anomaly.
 */
bool mahony_ahrs_update_mag(float mx, float my, float mz);

/**
 * @brief Optional Yaw correction from external heading angle (fallback).
 * @param mag_heading_rad Compass heading in radians [-PI, +PI].
 * @param mag_weight Weight in [0, 1] (typically 0.1f).
 * @param dt Sampling period in seconds.
 */
void mahony_ahrs_update_yaw(float mag_heading_rad, float mag_weight, float dt);

/**
 * @brief Non-blocking, lock-free atomic snapshot read of AHRS state.
 * @param[out] out Destination struct to copy snapshot into.
 * @return true if read was consistent, false if torn read (rare, re-try).
 */
bool mahony_ahrs_get_state(ahrs_state_t *out);

/**
 * @brief Update runtime tuning parameters.
 * @param kp Proportional feedback gain.
 * @param ki Integral feedback gain.
 */
void mahony_ahrs_set_tuning(float kp, float ki);

#ifdef __cplusplus
}
#endif

#endif /* MAHONY_AHRS_H */

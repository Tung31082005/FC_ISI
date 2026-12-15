/**
 * @file    altitude_kf.h
 * @brief   3-State Complementary Inertial Altitude & Vertical Velocity Estimator.
 * @details Conforms to aviation NED (North-East-Down) Earth Frame standards:
 *          - z is positive DOWN (z > 0 below origin, z < 0 in flight).
 *          - Vertical velocity: v_z > 0 downwards, v_climb = -v_z > 0 upwards.
 *          - Height above home datum: h = -z.
 *          Cross-referenced with PX4 position_estimator_inav and ArduPilot AP_InertialNav.
 *          Features 1000Hz IMU Inertial Prediction, 50Hz Barometer Correction,
 *          One-Sided Ground Effect Deadzone, and Lock-Free Atomic Seqlock.
 */

#ifndef ALTITUDE_KF_H
#define ALTITUDE_KF_H

#include <stdint.h>
#include <stdbool.h>
#include "quaternion.h"
#include "fast_math.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Altitude Estimator State snapshot structure (Atomic via Seqlock).
 */
typedef struct {
  float    z;                 /**< Estimated altitude in NED frame (meters, positive DOWN) */
  float    height_m;          /**< Height above reference home (meters, positive UP) */
  float    vz;                /**< Estimated vertical velocity in NED frame (m/s, positive DOWN) */
  float    climb_rate_ms;     /**< Climb rate (m/s, positive UP) */
  float    accel_z_ned;       /**< Estimated Earth vertical acceleration with gravity removed (m/s^2) */
  float    accel_bias;        /**< Estimated Z-axis accelerometer bias (m/s^2) */
  float    baro_innov;        /**< Last measurement innovation / residual (meters) */
  uint32_t timestamp_us;      /**< Microsecond timestamp of last update */
  uint32_t update_count;      /**< Total 1000Hz prediction cycles processed */
  bool     home_set;          /**< True if home reference altitude has been set */
  bool     ground_effect;     /**< True if one-sided ground effect deadzone is active */
  bool     healthy;           /**< True if state is numerically valid */
} altitude_state_t;

/**
 * @brief Configuration parameters for 3-State Complementary Altitude Filter.
 */
typedef struct {
  float omega_0;              /**< Natural frequency pole placement (default: 1.5 rad/s) */
  float baro_gate_m;          /**< Innovation threshold to reject baro spikes (default: 4.0 m) */
  float deadzone_ge_m;        /**< One-sided ground effect deadzone clamp (default: 0.30 m) */
  float bias_limit_mss;       /**< Maximum accelerometer bias clamp (default: 2.0 m/s^2) */
} altitude_config_t;

/**
 * @brief Initializes the Altitude Estimator module with specified configuration.
 * @param config Pointer to custom configuration (NULL for standard defaults).
 */
void altitude_kf_init(const altitude_config_t *config);

/**
 * @brief Resets all states (z=0, vz=0, a_bias=0) and clears home reference.
 */
void altitude_kf_reset(void);

/**
 * @brief Sets the reference home datum altitude (typically called at boot or arming).
 * @param home_alt_m Absolute barometric altitude in meters.
 */
void altitude_kf_set_home(float home_alt_m);

/**
 * @brief 1000Hz IMU Inertial Prediction Step.
 * @details Projects specific force into Earth NED frame, removes gravity (g = 9.80665 m/s^2),
 *          applies learned bias compensation, and updates position and velocity.
 * @param ax, ay, az Specific force measured by IMU in Body FRD (m/s^2).
 * @param q Current attitude quaternion (Body-to-NED rotation).
 * @param dt Sampling period in seconds (from hrt_micros).
 */
void altitude_kf_predict_imu(float ax, float ay, float az,
                             const quaternion_t *q,
                             float dt);

/**
 * @brief 50Hz Barometer Correction Step.
 * @details Computes innovation against current predicted altitude, applies ground-effect
 *          suppression if descending near ground, and updates [z, vz, a_bias] states.
 * @param baro_alt_m Raw/filtered physical altitude from MS5611 (meters).
 * @param dt Sampling period of barometer in seconds (typically ~0.02s).
 * @param in_ground_effect True if landing descent conditions are active.
 */
void altitude_kf_update_baro(float baro_alt_m, float dt, bool in_ground_effect);

/**
 * @brief Optical Flow Sonar Altitude Correction Step (~16.7Hz).
 * @details Fuses tilt-compensated ultrasonic ground distance directly into [z, vz, a_bias].
 * @param sonar_height_m Tilt-compensated height above ground (meters, positive UP).
 * @param dt Measured sonar update period in seconds.
 */
void altitude_kf_update_sonar(float sonar_height_m, float dt);

/**
 * @brief Slowly tracks ground barometric datum to zero altitude while disarmed.
 */
void altitude_kf_track_ground(float baro_alt_m, float dt);

/**
 * @brief Lock-free atomic snapshot read of the altitude state via Seqlock.
 * @param[out] out Destination struct to copy snapshot into.
 * @return true if read was consistent, false if torn read (rare, retry).
 */
bool altitude_kf_get_state(altitude_state_t *out);

#ifdef __cplusplus
}
#endif

#endif /* ALTITUDE_KF_H */

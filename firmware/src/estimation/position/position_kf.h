/**
 * @file    position_kf.h
 * @brief   Horizontal Position & Velocity State Estimator (6-State Complementary Filter).
 * @details Conforms to aviation NED (North-East-Down) Flat Earth and WGS-84 standards.
 *          Cross-referenced with PX4 Autopilot position_estimator_inav and ArduPilot AP_InertialNav.
 *
 * Architecture:
 *   - States: [x, y, vx, vy, a_bias_x, a_bias_y] in Earth NED local tangent plane.
 *   - Predict @ 1000Hz (Fast IMU integration with hardware FPU).
 *   - Update @ 5Hz (GPS position and Doppler velocity from UBX-NAV-PVT).
 *   - Delay Compensation: 250ms circular ring buffer matching GPS transport lag.
 *   - Innovation Gating (5.0m threshold) & GPS Timeout Failsafe (3.0s).
 *   - Lock-free atomic Seqlock snapshot for thread-safe telemetry & GCS consumption.
 */

#ifndef POSITION_KF_H
#define POSITION_KF_H

#include <stdint.h>
#include <stdbool.h>
#include "quaternion.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Circular Ring Buffer historical sample for GPS delay compensation.
 */
typedef struct {
  uint32_t timestamp_us;  /**< Microsecond timestamp of sample */
  float    x;             /**< North position in meters */
  float    y;             /**< East position in meters */
  float    vx;            /**< North velocity in m/s */
  float    vy;            /**< East velocity in m/s */
} pos_history_sample_t;

#define POS_HISTORY_SIZE  32U /**< 32 samples @ 50Hz = 640ms buffer depth */

/**
 * @brief Complete Horizontal Position & Velocity State Output (Atomic Snapshot).
 */
typedef struct {
  /* Position & Velocity in Local Flat Earth NED (Meters & m/s) */
  float    x;                   /**< North position relative to Home (meters) */
  float    y;                   /**< East position relative to Home (meters) */
  float    vx;                  /**< North ground velocity (m/s) */
  float    vy;                  /**< East ground velocity (m/s) */
  float    ground_speed_m_s;    /**< 2D horizontal ground speed sqrt(vx^2 + vy^2) */
  float    course_over_ground_deg; /**< Direction of motion in degrees [0, 360) */

  /* Acceleration & Biases */
  float    ax_earth;            /**< Tilt-compensated horizontal acceleration North (m/s^2) */
  float    ay_earth;            /**< Tilt-compensated horizontal acceleration East (m/s^2) */
  float    a_bias_x;            /**< Estimated accelerometer bias North (m/s^2) */
  float    a_bias_y;            /**< Estimated accelerometer bias East (m/s^2) */

  /* Home Reference Coordinates (int32_t raw deg * 1e7) */
  int32_t  home_lat_raw;        /**< Origin Latitude (deg * 1e7) */
  int32_t  home_lon_raw;        /**< Origin Longitude (deg * 1e7) */
  bool     home_set;            /**< True when home origin has been locked */

  /* Innovation & Safety Status */
  float    innov_pos[2];        /**< Position innovations [North, East] in meters */
  float    innov_vel[2];        /**< Velocity innovations [North, East] in m/s */
  uint32_t last_gps_time_us;    /**< Microsecond timestamp of last valid GPS update */
  uint32_t last_flow_time_us;   /**< Microsecond timestamp of last valid Optical Flow update */
  uint32_t update_count;        /**< Total predict steps processed */
  bool     gps_lost;            /**< True if GPS data timed out (> 3.0s) */
  bool     flow_active;         /**< True if Optical Flow updated within 1.5s */
  bool     local_pos_valid;     /**< True if GPS is healthy OR Optical Flow is active */
  bool     innov_rejected;      /**< True if last GPS frame exceeded 5.0m gate */
  bool     healthy;             /**< True if filter states are stable and valid */
} position_state_t;

/**
 * @brief Filter tuning parameters.
 */
typedef struct {
  float omega_pos;              /**< Position filter natural frequency (default: 0.8 rad/s) */
  float omega_vel;              /**< Velocity filter natural frequency (default: 2.0 rad/s) */
  float delay_ms;               /**< GPS transport delay compensation (default: 150.0 ms) */
  float gate_pos_m;             /**< Innovation rejection gate for position (default: 5.0 m) */
  float gate_vel_m_s;           /**< Innovation rejection gate for velocity (default: 2.5 m/s) */
  uint32_t timeout_us;          /**< GPS signal loss timeout (default: 3000000 us = 3.0s) */
} position_config_t;

/**
 * @brief Initializes the Horizontal Position Kalman Filter with default configuration.
 * @param cfg Pointer to custom tuning configuration (NULL for default parameters).
 */
void position_kf_init(const position_config_t *cfg);

/**
 * @brief Locks the Home Origin coordinates and resets local NED coordinates to (0, 0).
 * @param home_lat_raw Latitude in deg * 1e7.
 * @param home_lon_raw Longitude in deg * 1e7.
 */
void position_kf_set_home(int32_t home_lat_raw, int32_t home_lon_raw);

/**
 * @brief Resets filter states to zero (preserves Home coordinates if already set).
 */
void position_kf_reset(void);

/**
 * @brief High-rate prediction step @ 1000Hz (Executed inside FastSensorThread).
 * @param ax Specific force X in Body FRD (m/s^2).
 * @param ay Specific force Y in Body FRD (m/s^2).
 * @param az Specific force Z in Body FRD (m/s^2).
 * @param q Current attitude quaternion from Mahony AHRS (Body to NED).
 * @param dt Sampling period in seconds (from hrt_micros).
 */
void position_kf_predict_imu(float ax, float ay, float az,
                             const quaternion_t *q, float dt);

/**
 * @brief Low-rate correction step @ 5Hz (Executed inside GPS_Thread).
 * @details Performs delay-compensated innovation computation using the circular history buffer.
 * @param lat_raw Geodetic latitude from GPS (deg * 1e7).
 * @param lon_raw Geodetic longitude from GPS (deg * 1e7).
 * @param vel_n_m_s Doppler North velocity from UBX-NAV-PVT (m/s).
 * @param vel_e_m_s Doppler East velocity from UBX-NAV-PVT (m/s).
 * @param hacc_m Horizontal position accuracy estimate (meters).
 * @param sacc_m_s Speed accuracy estimate (m/s).
 * @param dt_gps Measured GPS sampling period in seconds.
 * @return true if measurement was accepted, false if rejected (gate violation or quality check).
 */
bool position_kf_update_gps(int32_t lat_raw, int32_t lon_raw,
                            float vel_n_m_s, float vel_e_m_s,
                            float hacc_m, float sacc_m_s,
                            float dt_gps);

/**
 * @brief Low-rate optical flow velocity correction step (typically ~16.7 Hz).
 * @param vx_ned   Optical flow velocity North in NED frame (m/s).
 * @param vy_ned   Optical flow velocity East in NED frame (m/s).
 * @param quality  PX4FLOW quality metric (0..255).
 * @param dt_flow  Measured optical flow update period (seconds).
 * @return true if accepted, false if rejected by quality/innovation gate.
 */
bool position_kf_update_optical_flow(float vx_ned, float vy_ned,
                                     uint8_t quality, float dt_flow);

/**
 * @brief Pre-learn horizontal accelerometer bias while disarmed and stationary.
 * @param dt Update period in seconds (typically 0.02s at 50Hz).
 */
void position_kf_track_bias_stationary(float dt);

/**
 * @brief Non-blocking, lock-free atomic snapshot read of position filter state.
 * @param[out] out Destination struct to copy snapshot into.
 * @return true if read was consistent, false if torn read (retry immediately).
 */
bool position_kf_get_state(position_state_t *out);

/**
 * @brief Utility function to convert raw geodetic coordinates to local NED meters.
 * @param lat_raw Geodetic latitude (deg * 1e7).
 * @param lon_raw Geodetic longitude (deg * 1e7).
 * @param home_lat_raw Home latitude (deg * 1e7).
 * @param home_lon_raw Home longitude (deg * 1e7).
 * @param[out] x_north Pointer to store calculated North distance (meters).
 * @param[out] y_east Pointer to store calculated East distance (meters).
 */
void position_geodetic_to_ned(int32_t lat_raw, int32_t lon_raw,
                              int32_t home_lat_raw, int32_t home_lon_raw,
                              float *x_north, float *y_east);

#ifdef __cplusplus
}
#endif

#endif /* POSITION_KF_H */

/**
 * @file    mavlink_telem.h
 * @brief   MAVLink v2 Telemetry & Hot-Tuning Subsystem over TELEM1 (USART2) for ESP32S Bridge.
 *
 * Streams real-time flight telemetry (Attitude, Attitude Target/RC Setpoints, Raw IMU,
 * Baro/HUD, RC Channels, System Status) to ESP32S DroneBridge over USART2 (PD5 TX / PD6 RX)
 * and processes bidirectional MAVLink v2 parameter hot-tuning (PARAM_SET / PARAM_REQUEST_LIST),
 * RC overrides, and commands.
 */

#ifndef MAVLINK_TELEM_H
#define MAVLINK_TELEM_H

#include "ch.h"
#include "hal.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Default TELEM1 baudrate matching ESP32_DRONE_BRIGDE (db_parameters.h) & HARDWARE.md. */
#define TELEM1_BAUDRATE             57600U

/** @brief MAVLink system and component IDs for Pixhawk autopilot. */
#define MAV_SYS_ID                  1U
#define MAV_COMP_ID_AUTOPILOT1      1U

/**
 * @brief   Snapshot of flight controller state streamed to ESP32S over TELEM1.
 */
typedef struct {
  uint32_t time_boot_ms;        /**< System uptime in milliseconds */
  /* Actual estimated attitude (Euler angles & angular rates) */
  float    roll_rad;            /**< Roll angle [rad] (-pi..pi) */
  float    pitch_rad;           /**< Pitch angle [rad] (-pi/2..pi/2) */
  float    yaw_rad;             /**< Yaw angle [rad] (-pi..pi) */
  float    rollspeed_rad_s;     /**< Roll angular rate [rad/s] */
  float    pitchspeed_rad_s;    /**< Pitch angular rate [rad/s] */
  float    yawspeed_rad_s;      /**< Yaw angular rate [rad/s] */
  /* Target attitude & rates commanded by RC */
  float    target_roll_rad;     /**< Target Roll angle from RC [rad] */
  float    target_pitch_rad;    /**< Target Pitch angle from RC [rad] */
  float    target_yaw_rad;      /**< Target Yaw angle from RC [rad] */
  float    target_roll_rate;    /**< Target Roll rate [rad/s] */
  float    target_pitch_rate;   /**< Target Pitch rate [rad/s] */
  float    target_yaw_rate;     /**< Target Yaw rate [rad/s] */
  float    throttle_norm;       /**< Normalized throttle [0.0 .. 1.0] */
  /* Raw/scaled IMU & environmental sensors */
  float    accel_m_s2[3];       /**< Accelerometer X, Y, Z [m/s^2] */
  float    gyro_rad_s[3];       /**< Gyroscope X, Y, Z [rad/s] */
  float    mag_gauss[3];        /**< Magnetometer X, Y, Z [Gauss] */
  float    imu_temp_c;          /**< IMU temperature [degC] */
  float    pressure_hpa;        /**< Barometric pressure [hPa] */
  float    altitude_m;          /**< Barometric altitude [m] */
  float    baro_temp_c;         /**< Barometer temperature [degC] */
  float    climb_rate_m_s;      /**< Vertical climb rate [m/s] */
  /* RC & System Status */
  uint16_t rc_chan[8];          /**< RC channels 1..8 [us] (1000..2000) */
  uint8_t  rc_rssi;             /**< RC RSSI (0..100, 255=unknown) */
  uint16_t battery_mv;          /**< Battery voltage [mV] */
  bool     armed;               /**< True if motors are armed */
  bool     imu_healthy;         /**< True if primary IMU is healthy */
  bool     baro_healthy;        /**< True if barometer is healthy */
  bool     mag_healthy;         /**< True if magnetometer is healthy */
  /* Extended state (flight controller, battery, outputs) */
  uint8_t  flight_mode;         /**< flight_mode_t (0=STABILIZE, 1=ALT_HOLD, 2=ACRO) -> HEARTBEAT custom_mode */
  bool     in_air;              /**< True when the flight controller considers the vehicle airborne */
  bool     rc_active;           /**< True when a real RC receiver link is present */
  int16_t  battery_current_ca;  /**< Battery current [cA] (-1 = unknown) */
  int8_t   battery_remaining;   /**< Battery remaining [%] (-1 = unknown) */
  uint16_t motor_pwm[4];        /**< Commanded motor outputs M1..M4 [us] */
  float    hover_thrust;        /**< Current hover throttle estimate [0..1] */
} telem_state_t;

/**
 * @brief   Diagnostic counters for TELEM1 MAVLink link health.
 */
typedef struct {
  uint32_t tx_packets;          /**< Total MAVLink packets transmitted */
  uint32_t rx_packets;          /**< Total valid MAVLink packets received */
  uint32_t rx_crc_errors;       /**< Received packets failing CRC16 check */
  uint32_t param_updates;       /**< Total hot-tuned parameter updates */
  uint32_t tx_dropped;          /**< Frames skipped because the UART TX queue was full (never truncated) */
  bool     rc_override_active;  /**< True if RC override from ESP32S is active */
} telem_stats_t;

/**
 * @brief   Initializes USART2 (TELEM1) at TELEM1_BAUDRATE (57600) and internal state.
 */
void mavlink_telem_init(void);

/**
 * @brief   Spawns the autonomous 50 Hz TelemetryThread for TX/RX on TELEM1.
 */
void mavlink_telem_start_thread(void);

/**
 * @brief   Updates the thread-safe telemetry state snapshot from the main/sensor loop.
 * @param[in] state  Pointer to the latest sensor and setpoint state.
 */
void mavlink_telem_update_state(const telem_state_t *state);

/**
 * @brief   Retrieves the current RC setpoints (including any active GCS/ESP32S override).
 * @param[out] roll_rad       Target roll angle [rad].
 * @param[out] pitch_rad      Target pitch angle [rad].
 * @param[out] yaw_rad        Target yaw angle [rad].
 * @param[out] throttle_norm  Normalized throttle [0.0 .. 1.0].
 * @param[out] rc_raw         Optional array of 8 raw RC PWM channels [us] (may be NULL).
 */
void mavlink_telem_get_rc_setpoints(float *roll_rad, float *pitch_rad, float *yaw_rad,
                                    float *throttle_norm, uint16_t rc_raw[8]);

/**
 * @brief   Returns true if the vehicle is currently armed via MAVLink command.
 * @return  Armed state.
 */
bool mavlink_telem_is_armed(void);

/**
 * @brief   Returns and clears the set of parameters changed by MAVLink PARAM_SET.
 * @details Bit N set = param_id_t N was modified. The main loop applies the side
 *          effects (cli_apply_param) in its own thread so the flight controller
 *          state is never touched from the telemetry thread.
 */
uint64_t mavlink_telem_take_param_changes(void);

/**
 * @brief   Returns true (once) if a MAVLink DISARM command was received.
 */
bool mavlink_telem_take_disarm_request(void);

/**
 * @brief   Retrieves an atomic snapshot of TELEM1 link diagnostics.
 * @param[out] out_stats  Pointer to destination stats structure.
 */
void mavlink_telem_get_stats(telem_stats_t *out_stats);

#ifdef __cplusplus
}
#endif

#endif /* MAVLINK_TELEM_H */

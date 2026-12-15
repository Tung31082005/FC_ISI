/**
 * @file    flight_controller.h
 * @brief   Master Flight Controller Closed-Loop Pipeline Header.
 * @details Coordinates all Layer 4 flight control subsystems:
 *            - Altitude Controller (@ 50Hz)
 *            - Attitude Controller (@ 50Hz - 250Hz)
 *            - Rate Controller (@ 1000Hz)
 *            - Quad-X Motor Mixer & Dynamic Desaturation (@ 1000Hz)
 *          Directly outputs PWM pulses to AUX OUT 1-4 (PE14, PE13, PE11, PE9).
 *          Target MCU: STM32F427VIT6 @ 168MHz FPU (ChibiOS RTOS).
 *          Cross-referenced: PX4 mc_att_control & mc_pos_control.
 */

#ifndef FLIGHT_CONTROLLER_H
#define FLIGHT_CONTROLLER_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "pid.h"
#include "rate_control.h"
#include "attitude_control.h"
#include "mixer.h"
#include "alt_control.h"
#include "pos_control.h"
#include "rc_input.h"
#include "mahony_ahrs.h"
#include "estimation/altitude/altitude_kf.h"
#include "estimation/position/position_kf.h"
#include "land_detector.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Primary Flight Modes.
 */
typedef enum {
  FLIGHT_MODE_STABILIZE = 0, /**< Angle / Level Mode (Roll/Pitch self-leveling, direct manual throttle) */
  FLIGHT_MODE_ALT_HOLD  = 1, /**< Altitude Hold Mode (Roll/Pitch self-leveling, automatic height hold) */
  FLIGHT_MODE_ACRO      = 2, /**< Acro / Rate Mode (Pure angular velocity control) */
  FLIGHT_MODE_POS_HOLD  = 3  /**< Position Hold / Loiter Mode (Altitude Hold + Horizontal Position Hold) */
} flight_mode_t;

/**
 * @brief Master Flight Controller Status & Diagnostics Snapshot.
 */
typedef struct {
  flight_mode_t mode;               /**< Current active flight mode */
  bool          is_armed;           /**< True if motors are armed and active */
  bool          in_air;             /**< True if aircraft has taken off */
  float         target_roll_deg;    /**< Desired roll angle in degrees */
  float         target_pitch_deg;   /**< Desired pitch angle in degrees */
  float         target_yaw_deg;     /**< Desired yaw heading in degrees */
  float         target_rate_sp[3];  /**< Demanded angular velocity [p, q, r] in rad/s */
  float         target_thrust;      /**< Demanded collective thrust [0.0, 1.0] */
  float         torque_demand[3];   /**< Demanded control torques [roll, pitch, yaw] in [-1.0, 1.0] */
  uint16_t      motor_pwm[4];       /**< Commanded motor PWM pulses [M1, M2, M3, M4] in us */
} flight_controller_status_t;

/**
 * @brief Initialize Master Flight Controller and all underlying subsystems.
 */
void flight_controller_init(void);

/**
 * @brief Sync Attitude & Rate PID gains from FRAM param_mgr into active controllers.
 */
void flight_controller_sync_params(void);

/**
 * @brief Reset internal controller states (integral terms, targets).
 */
void flight_controller_reset(void);

/**
 * @brief Execute Outer-Loop Control Pipeline (@ 50Hz).
 * @details Reads pilot sticks, selects flight mode, computes target attitude quaternion,
 *          runs Angle P-controller and Altitude Hold controller, and updates target rates/thrust.
 * @param[in] rc      Pointer to fresh RC input snapshot from PX4IO.
 * @param[in] ahrs    Pointer to current Mahony AHRS state (attitude quaternion & Euler).
 * @param[in] alt     Pointer to current Altitude Kalman Filter state.
 * @param[in] armed   Current flight safety arming state from safety supervisor.
 * @param[in] dt      Loop period in seconds (typically 0.02s for 50Hz).
 */
void flight_controller_update_outer_loop(const rc_input_data_t *rc,
                                        const ahrs_state_t *ahrs,
                                        const altitude_state_t *alt,
                                        const position_state_t *pos,
                                        bool armed,
                                        float dt);

/**
 * @brief Execute Fast Inner-Loop Control Pipeline (@ 1000Hz).
 * @details Runs inside FastSensorThread synchronous with MPU-6000 IMU DRDY interrupt.
 *          Executes Rate PID (@ 1000Hz) -> Quad-X Mixer -> Updates hardware PWM on AUX 1-4.
 *          Execution budget: < 1500 cycles (< 9 us @ 168MHz FPU).
 * @param[in]  gyro_rad_s  Filtered 3-axis angular rates [p, q, r] in rad/s.
 * @param[out] motor_pwm   Optional 4-element array receiving commanded PWM pulses in us.
 */
void flight_controller_update_fast_loop(const float gyro_rad_s[3], uint16_t motor_pwm[4]);

/**
 * @brief Retrieve thread-safe diagnostic snapshot of the flight controller.
 * @param[out] out Pointer to destination status structure.
 */
void flight_controller_get_status(flight_controller_status_t *out);
flight_mode_t flight_controller_get_mode(void);

/**
 * @brief Enable/disable disarmed bench override for ESC calibration and AUX motor testing.
 * @details Prevents the 1000Hz fast loop from overwriting AUX 1-4 back to 900us while disarmed.
 *          Automatically cleared as soon as the aircraft is armed.
 */
void flight_controller_set_bench_override(bool active);

/**
 * @brief Set flight mode override (e.g. from CLI or GCS command).
 * @param[in] mode Requested flight mode.
 */
void flight_controller_set_mode(flight_mode_t mode);

/**
 * @brief Get human-readable name of flight mode.
 * @param[in] mode Flight mode enum.
 * @return String representation ("STABILIZE", "ALT_HOLD", "ACRO").
 */
const char *flight_controller_get_mode_name(flight_mode_t mode);

/**
 * @brief Returns true when the 50Hz Land Detector confirms the aircraft is on the ground.
 */
bool flight_controller_is_landed(void);

/**
 * @brief Returns current 3-state Land Detector phase.
 */
land_state_t flight_controller_get_land_state(void);

#ifdef __cplusplus
}
#endif

#endif /* FLIGHT_CONTROLLER_H */

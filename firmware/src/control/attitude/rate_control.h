/**
 * @file    rate_control.h
 * @brief   Angular Rate Controller @ 1000Hz (Inner Loop).
 * @details Conforms to PX4 Autopilot (`mc_rate_control`) and ArduPilot (`AC_AttitudeControl`).
 *          Manages 3 independent PID instances for Roll, Pitch, and Yaw.
 *          Features:
 *            - Ground handling / AirMode integrator freeze logic
 *            - PT1 D-term lowpass filtering on Roll/Pitch
 *            - Zero-Kd configuration for Yaw anti-torque stability
 *            - Strict output torque clamping to [-1.0, +1.0]
 */

#ifndef RATE_CONTROL_H
#define RATE_CONTROL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "pid.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 3-Axis Angular Rate Controller State Structure.
 */
typedef struct {
  pid_controller_t pid_roll;    /**< Roll rate PID controller */
  pid_controller_t pid_pitch;   /**< Pitch rate PID controller */
  pid_controller_t pid_yaw;     /**< Yaw rate PID controller */

  float torque_sp[3];           /**< Output torque demand [Roll, Pitch, Yaw] in [-1.0, +1.0] */
  bool  in_air;                 /**< Flight state: True when flying, False when on ground */
  uint32_t update_count;        /**< Total 1000Hz execution steps */
} rate_controller_t;

/**
 * @brief  Initializes the 3-axis rate controller with aerodynamic default parameters.
 * @param  ctrl Pointer to rate controller structure.
 */
void rate_control_init(rate_controller_t *ctrl);

/**
 * @brief  Resets all internal integrators and D-filter states to zero.
 */
void rate_control_reset(rate_controller_t *ctrl);

/**
 * @brief  Updates tuning gains for a specific axis (0: Roll, 1: Pitch, 2: Yaw).
 */
void rate_control_set_gains(rate_controller_t *ctrl, uint8_t axis,
                            float kp, float ki, float kd, float kff);

/**
 * @brief  Executes one 1000Hz rate control step.
 * @param  ctrl Pointer to rate controller structure.
 * @param  rate_sp Target angular velocity in rad/s [Roll, Pitch, Yaw].
 * @param  rate_meas Measured angular velocity in rad/s from gyro/AHRS [Roll, Pitch, Yaw].
 * @param  dt Sample time in seconds (from hrt_micros).
 * @param  in_air True if armed and throttle >= 10%; False if on ground (freezes integrators).
 * @param[out] torque_out Array of 3 floats receiving normalized torque in [-1.0, +1.0].
 */
void rate_control_update(rate_controller_t *ctrl,
                         const float rate_sp[3],
                         const float rate_meas[3],
                         float dt,
                         bool in_air,
                         float torque_out[3]);

#ifdef __cplusplus
}
#endif

#endif /* RATE_CONTROL_H */

/**
 * @file    attitude_control.h
 * @brief   Outer-Loop Angle / Attitude Controller (@ 250Hz).
 * @details Converts desired orientation quaternion into 3-axis angular rate setpoints [p, q, r]
 *          using Quaternion Error kinematics and PX4/ArduPilot Square Root Controller.
 *          Gimbal-lock immune, shortest-path guaranteed, and tilt angle bounded.
 *          Target MCU: STM32F427VIT6 @ 168MHz FPU (ChibiOS RTOS).
 */

#ifndef ATTITUDE_CONTROL_H
#define ATTITUDE_CONTROL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "quaternion.h"
#include "fast_math.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Attitude Controller configuration and state struct.
 */
typedef struct {
  /* Axis Proportional Gains (s^-1) */
  float p_roll;        /**< Roll attitude P gain (default: 6.5 s^-1) */
  float p_pitch;       /**< Pitch attitude P gain (default: 6.5 s^-1) */
  float p_yaw;         /**< Yaw attitude P gain (default: 3.5 s^-1) */

  /* Maximum Angular Accelerations for Square Root Profile (rad/s^2) */
  float max_accel_rp;  /**< Max Roll/Pitch angular accel (default: 20.0 rad/s^2) */
  float max_accel_yaw; /**< Max Yaw angular accel (default: 10.0 rad/s^2) */

  /* Rate Saturation Limits (rad/s) */
  float max_rate_rp;   /**< Max Roll/Pitch angular rate (default: 4.0 rad/s ~ 230 deg/s) */
  float max_rate_yaw;  /**< Max Yaw angular rate (default: 3.0 rad/s ~ 170 deg/s) */

  /* Tilt Angle Constraint (radians) */
  float max_tilt_rad;  /**< Max allowed tilt angle (default: 45 deg = 0.785398 rad) */

  /* Diagnostic Outputs */
  float last_rate_sp[3]; /**< Last generated rate setpoints [p, q, r] in rad/s */
  float last_rot_err[3]; /**< Last rotation vector error [e_roll, e_pitch, e_yaw] in rad */
} attitude_controller_t;

/**
 * @brief Initialize Attitude Controller with default aviation parameters.
 * @param[out] ctrl Pointer to controller structure.
 */
void attitude_control_init(attitude_controller_t *ctrl);

/**
 * @brief Pure Square Root Controller for angular velocity demand.
 * @details Follows the parabolic deceleration stopping profile:
 *          For |e| <= e_thresh: rate = P * e
 *          For |e| >  e_thresh: rate = sgn(e) * sqrt(2 * a_max * |e| - a_max * e_thresh)
 *          where e_thresh = a_max / P^2.
 * @param[in] error     Angular error in radians.
 * @param[in] p_gain    Proportional gain (s^-1).
 * @param[in] max_accel Maximum allowed angular acceleration (rad/s^2).
 * @return Commanded angular velocity in rad/s.
 */
float attitude_control_sqrt_p(float error, float p_gain, float max_accel);

/**
 * @brief Clamp commanded roll and pitch angles such that total tilt <= max_tilt_rad.
 * @details Preserves vector direction (aspect ratio) of roll and pitch command.
 * @param[in,out] roll_sp      Roll angle setpoint in radians.
 * @param[in,out] pitch_sp     Pitch angle setpoint in radians.
 * @param[in]     max_tilt_rad Maximum allowable tilt angle in radians.
 */
void attitude_control_clamp_tilt(float *roll_sp, float *pitch_sp, float max_tilt_rad);

/**
 * @brief Run one step of the Attitude Controller (@ 250Hz).
 * @param[in,out] ctrl      Attitude controller instance.
 * @param[in]     q_current Current estimated attitude quaternion (Body to Earth).
 * @param[in]     q_target  Target desired attitude quaternion (Body to Earth).
 * @param[out]    rate_sp   Generated rate setpoints [p_sp, q_sp, r_sp] in rad/s (Body Frame).
 */
void attitude_control_update(attitude_controller_t *ctrl,
                             const quaternion_t *q_current,
                             const quaternion_t *q_target,
                             float rate_sp[3]);

#ifdef __cplusplus
}
#endif

#endif /* ATTITUDE_CONTROL_H */

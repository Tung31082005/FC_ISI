/**
 * @file    alt_control.h
 * @brief   Altitude Hold Controller Header (@ 50Hz).
 * @details Implements outer-loop vertical position and velocity control for multirotors.
 *          Cascaded structure: Outer P (Height -> Vz_sp) + Inner PID (Vz -> Accel -> Thrust)
 *          Features:
 *            - Throttle stick deadband around 0.50 (+/- 0.10) with automatic altitude locking.
 *            - Asymmetric velocity saturation (+2.5 m/s climb, -1.5 m/s descent VRS protection).
 *            - Gravity & hover throttle feedforward (T_hover ~ 0.45).
 *            - Aerodynamic tilt angle compensation: T_eff = T / max(cos(tilt), cos(45 deg)).
 *            - Ground handling & zero-integrator anti-windup safety.
 *          Target MCU: STM32F427VIT6 @ 168MHz FPU (ChibiOS RTOS).
 *          Cross-referenced: PX4 mc_pos_control & ArduPilot AC_PosControl.
 */

#ifndef ALT_CONTROL_H
#define ALT_CONTROL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "fast_math.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief PX4-style Takeoff & Land Detector state machine for Altitude Hold.
 */
typedef enum {
  ALT_STATE_GROUNDED = 0,   /**< Landed/Idle on ground (spool-up only, no hover feedforward) */
  ALT_STATE_TAKING_OFF = 1, /**< Triggered above 62.5% throttle; ramping smoothly to liftoff */
  ALT_STATE_IN_AIR = 2      /**< Airborne; full cascaded altitude-hold PID active */
} alt_takeoff_state_t;

/**
 * @brief Altitude Hold Controller configuration and state struct.
 */
typedef struct {
  /* Tuning Gains */
  float p_pos;           /**< Outer loop position P gain in s^-1 (default: 1.0) */
  float p_vel;           /**< Inner loop velocity P gain (default: 1.5) */
  float i_vel;           /**< Inner loop velocity I gain (default: 0.4) */
  float d_vel;           /**< Inner loop velocity D gain (default: 0.05) */
  float t_hover;         /**< Hover throttle feedforward in [0.15, 0.8] (MPC_THR_HOVER, learned in flight) */
  bool  hover_learn;     /**< True: slowly migrate the velocity integrator into t_hover while holding */

  /* Kinematic Constraints */
  float max_climb_ms;    /**< Maximum climb rate in m/s (default: +2.5 m/s) */
  float max_descend_ms;  /**< Maximum descent rate in m/s (default: -1.5 m/s) */
  float deadband;        /**< Throttle stick deadband around 0.50 (default: 0.10) */
  float thrust_min;      /**< Minimum thrust limit (default: 0.05) */
  float thrust_max;      /**< Maximum thrust limit (default: 0.95) */
  float integ_max;       /**< Integrator limit in m/s^2 of vertical acceleration (default: 6.0) */

  /* Internal States */
  float target_height_m; /**< Target height in meters */
  bool  height_locked;   /**< True when holding a fixed altitude */
  float integrator;      /**< Velocity PID integrator state */
  float prev_vel_error;  /**< Velocity error from previous cycle */
  float d_lpf;           /**< Filtered derivative term */
  bool  in_air;          /**< True if aircraft is airborne */

  /* PX4 Takeoff & Land Detector States */
  alt_takeoff_state_t takeoff_state;   /**< Current takeoff state machine phase */
  float               takeoff_ramp;    /**< Liftoff thrust ramp [0.0, 1.0] */
  float               takeoff_origin_m;/**< Altitude when takeoff was triggered */
  float               land_detect_timer_s; /**< Sustained low-throttle + zero-vz timer */

  /* Diagnostics */
  float last_thrust_eff; /**< Last collective thrust output in [0.0, 1.0] */
  float last_vz_sp;      /**< Last commanded climb rate in m/s */
} altitude_controller_t;

/**
 * @brief Initialize the Altitude Hold Controller with default aviation parameters.
 * @param[out] ctrl Pointer to altitude controller structure.
 */
void altitude_control_init(altitude_controller_t *ctrl);

/**
 * @brief Reset controller state and set initial target altitude.
 * @param[in,out] ctrl              Altitude controller instance.
 * @param[in]     current_height_m  Current estimated altitude in meters.
 */
void altitude_control_reset(altitude_controller_t *ctrl, float current_height_m);

/**
 * @brief Run one iteration of the Altitude Hold Controller (@ 50Hz).
 * @param[in,out] ctrl                  Altitude controller instance.
 * @param[in]     stick_throttle        Normalized throttle stick [0.0, 1.0] (0.50 = center).
 * @param[in]     current_height_m      Estimated altitude (positive UP) in meters.
 * @param[in]     current_climb_rate_ms Estimated vertical velocity (positive UP) in m/s.
 * @param[in]     tilt_cos              Cosine of body tilt angle: R33 = cos(roll)*cos(pitch).
 * @param[in]     in_air                True if drone is airborne (armed and throttle active).
 * @param[in]     dt                    Time step in seconds (typically 0.02s for 50Hz).
 * @return Effective collective thrust in [0.0, 1.0] ready for Quad-X motor mixer.
 */
float altitude_control_update(altitude_controller_t *ctrl,
                              float stick_throttle,
                              float current_height_m,
                              float current_climb_rate_ms,
                              float tilt_cos,
                              bool in_air,
                              float dt);

/**
 * @brief Handle mode transition into ALT_HOLD (supports seamless mid-air handoff).
 */
void altitude_control_notify_mode_entry(altitude_controller_t *ctrl,
                                        float current_height_m,
                                        bool already_airborne);

/**
 * @brief Returns true when ALT_HOLD state machine is airborne (TAKING_OFF or IN_AIR).
 */
bool altitude_control_is_airborne(const altitude_controller_t *ctrl);

/**
 * @brief   Updates the vertical PID gains (PX4 MPC_Z_P, MPC_Z_VEL_P/I/D units).
 */
void altitude_control_set_gains(altitude_controller_t *ctrl, float p_pos,
                                float p_vel, float i_vel, float d_vel);

/**
 * @brief   Sets the hover throttle feedforward (clamped to [0.15, 0.80]).
 */
void altitude_control_set_hover(altitude_controller_t *ctrl, float t_hover, bool learn);

/**
 * @brief   Returns the current (possibly learned) hover throttle.
 */
float altitude_control_get_hover(const altitude_controller_t *ctrl);

/**
 * @brief PX4-style Altitude Hold update with 62.5% takeoff trigger & land detector.
 */
float altitude_control_update_px4(altitude_controller_t *ctrl,
                                  float stick_throttle,
                                  float current_height_m,
                                  float current_climb_rate_ms,
                                  float tilt_cos,
                                  bool armed,
                                  float dt);

/**
 * @brief Autonomous descent controller for Indoor Failsafe Auto-Land (@ 50Hz).
 * @param[in,out] ctrl                  Altitude controller instance.
 * @param[in]     target_vz_ms          Commanded descent rate in m/s (e.g. -0.50f).
 * @param[in]     current_climb_rate_ms Current vertical velocity (positive UP) in m/s.
 * @param[in]     tilt_cos              Cosine of body tilt angle.
 * @param[in]     dt                    Time step in seconds (typically 0.02s).
 * @return Collective thrust in [0.0, 1.0].
 */
float altitude_control_update_autoland(altitude_controller_t *ctrl,
                                       float target_vz_ms,
                                       float current_climb_rate_ms,
                                       float tilt_cos,
                                       float dt);

/**
 * @brief Gently bleed velocity integrator during suspected ground contact to prevent bounce.
 */
void altitude_control_bleed_integrator(altitude_controller_t *ctrl, float dt);

#ifdef __cplusplus
}
#endif

#endif /* ALT_CONTROL_H */

/**
 * @file    pid.h
 * @brief   Advanced Aviation PID Controller with Anti-Windup Clamping,
 *          Derivative on Measurement, PT1 D-Term Filtering, and Feed-Forward.
 * @details Conforms to PX4 Autopilot (`PID.cpp`) and ArduPilot (`AC_PID.cpp`).
 *          Optimized for ARM Cortex-M4 Hardware FPU single-precision arithmetic.
 */

#ifndef PID_H
#define PID_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Aviation PID Controller State Structure.
 */
typedef struct {
  /* Tuning Gains */
  float kp;                   /**< Proportional gain */
  float ki;                   /**< Integral gain */
  float kd;                   /**< Derivative gain */
  float kff;                  /**< Feed-forward gain */

  /* Output & Integrator Saturation Limits */
  float out_min;              /**< Minimum allowable total output */
  float out_max;              /**< Maximum allowable total output */
  float integ_min;            /**< Minimum allowable integrator state */
  float integ_max;            /**< Maximum allowable integrator state */

  /* Filtering */
  float d_cutoff_hz;          /**< Cutoff frequency for PT1 D-term lowpass filter */

  /* Dynamic States */
  float integrator;           /**< Accumulated integrator state */
  float last_measurement;     /**< Previous plant measurement for D on Measurement */
  float last_d;               /**< Previous filtered D-term value */
  bool  initialized;          /**< True after first measurement sample has been latched */
  bool  saturated;            /**< True if output is currently clipped to out_min/max */
} pid_controller_t;

/**
 * @brief  Initializes the PID controller with default/given limits and zeroes internal states.
 * @param  pid Pointer to controller structure.
 * @param  kp Proportional gain.
 * @param  ki Integral gain.
 * @param  kd Derivative gain.
 * @param  kff Feed-forward gain.
 * @param  out_min Minimum total output limit.
 * @param  out_max Maximum total output limit.
 * @param  integ_limit Maximum absolute integrator clamp (integ_min = -integ_limit, integ_max = +integ_limit).
 * @param  d_cutoff_hz D-term lowpass filter cutoff frequency in Hz (e.g. 30.0 Hz).
 */
void pid_init(pid_controller_t *pid,
              float kp, float ki, float kd, float kff,
              float out_min, float out_max,
              float integ_limit, float d_cutoff_hz);

/**
 * @brief  Updates PID tuning gains at runtime.
 */
void pid_set_gains(pid_controller_t *pid, float kp, float ki, float kd, float kff);

/**
 * @brief  Resets internal integrator and D-filter history to zero.
 */
void pid_reset(pid_controller_t *pid);

/**
 * @brief  Executes one PID control step.
 * @details Implements Anti-Windup Conditional Integration (Clamping) and Derivative on Measurement.
 * @param  pid Pointer to controller structure.
 * @param  setpoint Target command (e.g. desired angular rate in rad/s).
 * @param  measurement Measured state from sensors/AHRS (e.g. gyro rate in rad/s).
 * @param  dt Sample time interval in seconds (from hrt_micros).
 * @return Saturated control output within [out_min, out_max].
 */
float pid_update(pid_controller_t *pid, float setpoint, float measurement, float dt);

#ifdef __cplusplus
}
#endif

#endif /* PID_H */

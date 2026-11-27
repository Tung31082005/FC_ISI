/**
 * @file    pid.c
 * @brief   Advanced Aviation PID Controller Implementation.
 * @details Conforms to PX4 Autopilot (`PID.cpp`) and ArduPilot (`AC_PID.cpp`).
 *          Features:
 *            1. Derivative on Measurement (-d(meas)/dt) to eliminate Setpoint Kick.
 *            2. PT1 Lowpass filter for derivative term to suppress gyro noise.
 *            3. Anti-Windup Conditional Integration (Clamping) to eliminate overshoot.
 *            4. Feed-forward control for zero-lag response.
 */

#include "pid.h"
#include <math.h>

#define TWO_PI_F 6.28318530718f

void pid_init(pid_controller_t *pid,
              float kp, float ki, float kd, float kff,
              float out_min, float out_max,
              float integ_limit, float d_cutoff_hz) {
  if (pid == NULL) {
    return;
  }

  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;
  pid->kff = kff;

  pid->out_min = out_min;
  pid->out_max = out_max;

  pid->integ_max = fabsf(integ_limit);
  pid->integ_min = -pid->integ_max;

  pid->d_cutoff_hz = d_cutoff_hz;

  pid_reset(pid);
}

void pid_set_gains(pid_controller_t *pid, float kp, float ki, float kd, float kff) {
  if (pid == NULL) {
    return;
  }
  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;
  pid->kff = kff;
}

void pid_reset(pid_controller_t *pid) {
  if (pid == NULL) {
    return;
  }
  pid->integrator = 0.0f;
  pid->last_measurement = 0.0f;
  pid->last_d = 0.0f;
  pid->initialized = false;
  pid->saturated = false;
}

float pid_update(pid_controller_t *pid, float setpoint, float measurement, float dt) {
  if (pid == NULL || !isfinite(dt) || dt <= 1e-6f) {
    return 0.0f;
  }
  if (!isfinite(setpoint) || !isfinite(measurement)) {
    pid->integrator = 0.0f;
    pid->last_d = 0.0f;
    pid->initialized = false;
    pid->saturated = false;
    return 0.0f;
  }

  float error = setpoint - measurement;

  /* First iteration initialization */
  if (!pid->initialized) {
    pid->last_measurement = measurement;
    pid->last_d = 0.0f;
    pid->initialized = true;
  }

  /* 1. Proportional Term */
  float p_term = pid->kp * error;

  /* 2. Feed-Forward Term */
  float ff_term = pid->kff * setpoint;

  /* 3. Derivative Term on Measurement (Kick Rejection) */
  float d_raw = -(measurement - pid->last_measurement) / dt;
  pid->last_measurement = measurement;

  /* PT1 Lowpass filter for D-term */
  float d_filtered = d_raw;
  if (pid->d_cutoff_hz > 0.0f) {
    float rc = 1.0f / (TWO_PI_F * pid->d_cutoff_hz);
    float alpha = dt / (rc + dt);
    d_filtered = pid->last_d + alpha * (d_raw - pid->last_d);
    pid->last_d = d_filtered;
  }
  float d_term = pid->kd * d_filtered;

  /* 4. Anti-Windup Conditional Integration (Clamping) */
  float tentative_out = p_term + pid->integrator + d_term + ff_term;
  bool allow_integration = true;

  if (tentative_out >= pid->out_max && error > 0.0f) {
    allow_integration = false;
  } else if (tentative_out <= pid->out_min && error < 0.0f) {
    allow_integration = false;
  }

  if (allow_integration) {
    pid->integrator += pid->ki * error * dt;
    /* Clamp integrator to boundary */
    if (pid->integrator > pid->integ_max) {
      pid->integrator = pid->integ_max;
    } else if (pid->integrator < pid->integ_min) {
      pid->integrator = pid->integ_min;
    }
  }

  /* 5. Total Output & Saturation Limiting */
  float output = p_term + pid->integrator + d_term + ff_term;
  if (!isfinite(output) || !isfinite(pid->integrator) || !isfinite(pid->last_d)) {
    pid->integrator = 0.0f;
    pid->last_d = 0.0f;
    pid->initialized = false;
    pid->saturated = false;
    return 0.0f;
  }
  if (output >= pid->out_max) {
    output = pid->out_max;
    pid->saturated = true;
  } else if (output <= pid->out_min) {
    output = pid->out_min;
    pid->saturated = true;
  } else {
    pid->saturated = false;
  }

  return output;
}

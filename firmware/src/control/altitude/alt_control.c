/**
 * @file    alt_control.c
 * @brief   Altitude Hold Controller Implementation (@ 50Hz).
 * @details Implements outer-loop vertical position and velocity control for multirotors.
 *          Target MCU: STM32F427VIT6 @ 168MHz FPU (ChibiOS RTOS).
 */

#include "alt_control.h"
#include <math.h>

#define CONST_GRAVITY_MSS       9.80665f
#define COS_45_DEG              0.70710678f
#define D_LPF_CUTOFF_HZ         10.0f
#define TAKEOFF_THROTTLE_THRESH 0.625f
#define TAKEOFF_ABORT_THRESH    0.15f
#define TAKEOFF_RAMP_TIME_S     0.60f
#define LAND_THROTTLE_THRESH    0.15f
#define LAND_VEL_THRESH_MS      0.20f
#define LAND_CONFIRM_TIME_S     1.00f
#define SPOOL_UP_MAX_THRUST     0.10f
#define HOVER_MIN               0.15f
#define HOVER_MAX               0.80f
#define HOVER_LEARN_RATE        0.40f   /* 1/s: fraction of integrator migrated to t_hover per second */

static float clamp_hover(float h) {
  if (!isfinite(h)) return 0.45f;
  if (h < HOVER_MIN) return HOVER_MIN;
  if (h > HOVER_MAX) return HOVER_MAX;
  return h;
}

void altitude_control_set_gains(altitude_controller_t *ctrl, float p_pos,
                                float p_vel, float i_vel, float d_vel) {
  if (ctrl == NULL) return;
  if (isfinite(p_pos) && p_pos > 0.0f) ctrl->p_pos = p_pos;
  if (isfinite(p_vel) && p_vel > 0.0f) ctrl->p_vel = p_vel;
  if (isfinite(i_vel) && i_vel >= 0.0f) ctrl->i_vel = i_vel;
  if (isfinite(d_vel) && d_vel >= 0.0f) ctrl->d_vel = d_vel;
}

void altitude_control_set_hover(altitude_controller_t *ctrl, float t_hover, bool learn) {
  if (ctrl == NULL) return;
  ctrl->t_hover = clamp_hover(t_hover);
  ctrl->hover_learn = learn;
}

float altitude_control_get_hover(const altitude_controller_t *ctrl) {
  return (ctrl != NULL) ? ctrl->t_hover : 0.45f;
}

void altitude_control_init(altitude_controller_t *ctrl) {
  if (ctrl == NULL) return;

  /* Tuning Gains (PX4 defaults: MPC_Z_P=1.0, MPC_Z_VEL_P_ACC=4.0, MPC_Z_VEL_I_ACC=2.0) */
  ctrl->p_pos          = 1.0f;
  ctrl->p_vel          = 4.0f;
  ctrl->i_vel          = 2.0f;
  ctrl->d_vel          = 0.0f;
  ctrl->t_hover        = 0.45f;
  ctrl->hover_learn    = true;

  /* Constraints */
  ctrl->max_climb_ms   = 2.5f;
  ctrl->max_descend_ms = 1.5f;
  ctrl->deadband       = 0.10f;
  ctrl->thrust_min     = 0.05f;
  ctrl->thrust_max     = 0.95f;
  /*
   * The integrator lives in vertical-acceleration units (m/s^2). The old 0.30 m/s^2
   * clamp could only add 0.30 * 0.45 / 9.81 = 1.4 % throttle, so any airframe whose
   * real hover throttle differed from 45 % sank (or climbed) forever in ALT_HOLD.
   */
  ctrl->integ_max      = 6.0f;

  /* States */
  ctrl->target_height_m = 0.0f;
  ctrl->height_locked   = true;
  ctrl->integrator      = 0.0f;
  ctrl->prev_vel_error  = 0.0f;
  ctrl->d_lpf           = 0.0f;
  ctrl->in_air          = false;

  ctrl->takeoff_state       = ALT_STATE_GROUNDED;
  ctrl->takeoff_ramp        = 0.0f;
  ctrl->takeoff_origin_m    = 0.0f;
  ctrl->land_detect_timer_s = 0.0f;

  ctrl->last_thrust_eff = 0.0f;
  ctrl->last_vz_sp      = 0.0f;
}

void altitude_control_reset(altitude_controller_t *ctrl, float current_height_m) {
  if (ctrl == NULL) return;

  ctrl->target_height_m     = current_height_m;
  ctrl->height_locked       = true;
  ctrl->integrator          = 0.0f;
  ctrl->prev_vel_error      = 0.0f;
  ctrl->d_lpf               = 0.0f;
  ctrl->in_air              = false;
  ctrl->takeoff_state       = ALT_STATE_GROUNDED;
  ctrl->takeoff_ramp        = 0.0f;
  ctrl->takeoff_origin_m    = current_height_m;
  ctrl->land_detect_timer_s = 0.0f;
  ctrl->last_thrust_eff     = 0.0f;
  ctrl->last_vz_sp          = 0.0f;
}

void altitude_control_notify_mode_entry(altitude_controller_t *ctrl,
                                        float current_height_m,
                                        bool already_airborne) {
  if (ctrl == NULL) return;
  if (already_airborne) {
    ctrl->target_height_m     = current_height_m;
    ctrl->height_locked       = true;
    ctrl->integrator          = 0.0f;
    ctrl->prev_vel_error      = 0.0f;
    ctrl->d_lpf               = 0.0f;
    ctrl->in_air              = true;
    ctrl->takeoff_state       = ALT_STATE_IN_AIR;
    ctrl->takeoff_ramp        = 1.0f;
    ctrl->takeoff_origin_m    = current_height_m;
    ctrl->land_detect_timer_s = 0.0f;
  } else {
    altitude_control_reset(ctrl, current_height_m);
  }
}

bool altitude_control_is_airborne(const altitude_controller_t *ctrl) {
  if (ctrl == NULL) return false;
  return ctrl->takeoff_state != ALT_STATE_GROUNDED;
}

static float run_velocity_loop(altitude_controller_t *ctrl,
                               float vz_sp,
                               float current_climb_rate_ms,
                               float tilt_cos,
                               bool allow_hover_learn,
                               float dt) {
  ctrl->last_vz_sp = vz_sp;

  /*
   * Inner Loop: Velocity PID -> Vertical Acceleration Setpoint
   */
  float vel_error = vz_sp - current_climb_rate_ms;
  float p_term = ctrl->p_vel * vel_error;

  if (ctrl->in_air) {
    ctrl->integrator += ctrl->i_vel * vel_error * dt;
    if (ctrl->integrator > ctrl->integ_max) {
      ctrl->integrator = ctrl->integ_max;
    } else if (ctrl->integrator < -ctrl->integ_max) {
      ctrl->integrator = -ctrl->integ_max;
    }
  } else {
    ctrl->integrator = 0.0f;
  }

  float d_raw = ctrl->d_vel * (vel_error - ctrl->prev_vel_error) / dt;
  float alpha = dt / (dt + (1.0f / (M_TWOPI_F * D_LPF_CUTOFF_HZ)));
  ctrl->d_lpf += alpha * (d_raw - ctrl->d_lpf);
  ctrl->prev_vel_error = vel_error;

  if (allow_hover_learn && ctrl->in_air && ctrl->hover_learn &&
      ctrl->height_locked && fabsf(vel_error) < 0.5f) {
    float thrust_from_integ = ctrl->integrator * (ctrl->t_hover / CONST_GRAVITY_MSS);
    float delta = HOVER_LEARN_RATE * dt * thrust_from_integ;
    float new_hover = clamp_hover(ctrl->t_hover + delta);
    delta = new_hover - ctrl->t_hover;
    ctrl->t_hover = new_hover;
    ctrl->integrator -= delta * (CONST_GRAVITY_MSS / ctrl->t_hover);
  }

  float az_sp = p_term + ctrl->integrator + ctrl->d_lpf;
  float delta_thrust = az_sp * (ctrl->t_hover / CONST_GRAVITY_MSS);
  float thrust_raw = ctrl->t_hover + delta_thrust;

  if (thrust_raw < ctrl->thrust_min) {
    thrust_raw = ctrl->thrust_min;
  } else if (thrust_raw > ctrl->thrust_max) {
    thrust_raw = ctrl->thrust_max;
  }

  float tilt_cos_clamped = tilt_cos;
  if (tilt_cos_clamped < COS_45_DEG) {
    tilt_cos_clamped = COS_45_DEG;
  } else if (tilt_cos_clamped > 1.0f) {
    tilt_cos_clamped = 1.0f;
  }

  float thrust_eff = thrust_raw / tilt_cos_clamped;

  if (!isfinite(thrust_eff) || !isfinite(ctrl->integrator) || !isfinite(ctrl->d_lpf)) {
    ctrl->integrator = 0.0f;
    ctrl->prev_vel_error = 0.0f;
    ctrl->d_lpf = 0.0f;
    ctrl->last_thrust_eff = 0.0f;
    return 0.0f;
  }

  if (thrust_eff < 0.0f) {
    thrust_eff = 0.0f;
  } else if (thrust_eff > 1.0f) {
    thrust_eff = 1.0f;
  }

  ctrl->last_thrust_eff = thrust_eff;
  return thrust_eff;
}

float altitude_control_update(altitude_controller_t *ctrl,
                              float stick_throttle,
                              float current_height_m,
                              float current_climb_rate_ms,
                              float tilt_cos,
                              bool in_air,
                              float dt) {
  if (ctrl == NULL) return 0.0f;

  if (!isfinite(stick_throttle) || !isfinite(current_height_m) ||
      !isfinite(current_climb_rate_ms) || !isfinite(tilt_cos)) {
    ctrl->integrator = 0.0f;
    ctrl->prev_vel_error = 0.0f;
    ctrl->d_lpf = 0.0f;
    ctrl->last_thrust_eff = 0.0f;
    ctrl->last_vz_sp = 0.0f;
    return 0.0f;
  }

  ctrl->in_air = in_air;

  /* Guard against non-positive dt */
  if (!isfinite(dt) || dt <= 1e-5f) {
    dt = 0.02f;
  }

  /*
   * 1. Ground Handling & Disarm Safety:
   * If on ground or throttle is very low, zero out integrator to prevent windup.
   */
  if (!ctrl->in_air) {
    ctrl->integrator = 0.0f;
    ctrl->prev_vel_error = 0.0f;
    ctrl->d_lpf = 0.0f;
    ctrl->target_height_m = current_height_m;
    ctrl->height_locked = true;

    if (stick_throttle < 0.10f) {
      ctrl->last_thrust_eff = 0.0f;
      ctrl->last_vz_sp = 0.0f;
      return 0.0f;
    }
  }

  /*
   * 2. Throttle Stick Deadband & Target Altitude Management (PX4 standard)
   */
  float stick_err = stick_throttle - 0.50f;
  float vz_sp = 0.0f;

  if (fabsf(stick_err) <= ctrl->deadband) {
    /* Inside deadband: Lock altitude */
    if (!ctrl->height_locked) {
      ctrl->target_height_m = current_height_m;
      ctrl->height_locked = true;
    }

    /* Position P loop: Height error -> Vz setpoint */
    float pos_error = ctrl->target_height_m - current_height_m;
    vz_sp = ctrl->p_pos * pos_error;

    /* Clamp commanded climb rate */
    if (vz_sp > ctrl->max_climb_ms) {
      vz_sp = ctrl->max_climb_ms;
    } else if (vz_sp < -ctrl->max_descend_ms) {
      vz_sp = -ctrl->max_descend_ms;
    }
  } else {
    /* Outside deadband: Pilot is actively commanding climb or descent */
    ctrl->height_locked = false;

    if (stick_err > ctrl->deadband) {
      /* Climb command: Scale [deadband, 0.50] -> [0.0, max_climb] */
      float scale = (stick_err - ctrl->deadband) / (0.50f - ctrl->deadband);
      vz_sp = scale * ctrl->max_climb_ms;
    } else {
      /* Descent command: Scale [-deadband, -0.50] -> [0.0, -max_descend] */
      float scale = (-stick_err - ctrl->deadband) / (0.50f - ctrl->deadband);
      vz_sp = -scale * ctrl->max_descend_ms;
    }

    /* Smoothly slew target height with current position */
    ctrl->target_height_m = current_height_m;
  }

  return run_velocity_loop(ctrl, vz_sp, current_climb_rate_ms, tilt_cos, true, dt);
}

float altitude_control_update_autoland(altitude_controller_t *ctrl,
                                       float target_vz_ms,
                                       float current_climb_rate_ms,
                                       float tilt_cos,
                                       float dt) {
  if (ctrl == NULL) return 0.0f;
  if (!isfinite(target_vz_ms) || !isfinite(current_climb_rate_ms) || !isfinite(tilt_cos)) {
    return 0.0f;
  }
  if (!isfinite(dt) || dt <= 1e-5f) {
    dt = 0.02f;
  }
  ctrl->in_air = true;
  ctrl->takeoff_state = ALT_STATE_IN_AIR;
  ctrl->height_locked = false;
  return run_velocity_loop(ctrl, target_vz_ms, current_climb_rate_ms, tilt_cos, false, dt);
}

void altitude_control_bleed_integrator(altitude_controller_t *ctrl, float dt) {
  if (ctrl == NULL || dt <= 0.0f) return;
  if (ctrl->integrator > 0.0f) {
    float bleed = dt * 4.0f;
    if (bleed > 0.5f) bleed = 0.5f;
    ctrl->integrator *= (1.0f - bleed);
  }
}

float altitude_control_update_px4(altitude_controller_t *ctrl,
                                  float stick_throttle,
                                  float current_height_m,
                                  float current_climb_rate_ms,
                                  float tilt_cos,
                                  bool armed,
                                  float dt) {
  if (ctrl == NULL) return 0.0f;

  if (!isfinite(dt) || dt <= 1e-5f) {
    dt = 0.02f;
  }

  if (!armed || !isfinite(stick_throttle) || !isfinite(current_height_m) ||
      !isfinite(current_climb_rate_ms) || !isfinite(tilt_cos)) {
    altitude_control_reset(ctrl, isfinite(current_height_m) ? current_height_m : 0.0f);
    return 0.0f;
  }

  if (ctrl->takeoff_state == ALT_STATE_GROUNDED) {
    ctrl->integrator = 0.0f;
    ctrl->prev_vel_error = 0.0f;
    ctrl->d_lpf = 0.0f;
    ctrl->target_height_m = current_height_m;
    ctrl->height_locked = true;
    ctrl->in_air = false;
    ctrl->land_detect_timer_s = 0.0f;

    if (stick_throttle > TAKEOFF_THROTTLE_THRESH) {
      ctrl->takeoff_state = ALT_STATE_TAKING_OFF;
      ctrl->takeoff_ramp = 0.0f;
      ctrl->takeoff_origin_m = current_height_m;
    } else if (stick_throttle < 0.05f) {
      ctrl->last_vz_sp = 0.0f;
      ctrl->last_thrust_eff = 0.0f;
      return 0.0f;
    } else {
      float spool = ((stick_throttle - 0.05f) / (TAKEOFF_THROTTLE_THRESH - 0.05f)) * SPOOL_UP_MAX_THRUST;
      if (spool > SPOOL_UP_MAX_THRUST) spool = SPOOL_UP_MAX_THRUST;
      ctrl->last_vz_sp = 0.0f;
      ctrl->last_thrust_eff = spool;
      return spool;
    }
  }

  if (ctrl->takeoff_state == ALT_STATE_TAKING_OFF) {
    if (stick_throttle < TAKEOFF_ABORT_THRESH) {
      altitude_control_reset(ctrl, current_height_m);
      return 0.0f;
    }

    ctrl->takeoff_ramp += dt / TAKEOFF_RAMP_TIME_S;
    if (ctrl->takeoff_ramp > 1.0f) {
      ctrl->takeoff_ramp = 1.0f;
    }

    float pid_thrust = altitude_control_update(ctrl,
                                               stick_throttle,
                                               current_height_m,
                                               current_climb_rate_ms,
                                               tilt_cos,
                                               (ctrl->takeoff_ramp >= 0.80f),
                                               dt);
    float thrust_out = SPOOL_UP_MAX_THRUST * (1.0f - ctrl->takeoff_ramp) + pid_thrust * ctrl->takeoff_ramp;
    ctrl->in_air = true;
    ctrl->last_thrust_eff = thrust_out;

    if (ctrl->takeoff_ramp >= 1.0f &&
        (current_climb_rate_ms > 0.15f || (current_height_m - ctrl->takeoff_origin_m) > 0.20f)) {
      ctrl->takeoff_state = ALT_STATE_IN_AIR;
    }
    return thrust_out;
  }

  /* ALT_STATE_IN_AIR */
  if (stick_throttle < LAND_THROTTLE_THRESH && fabsf(current_climb_rate_ms) < LAND_VEL_THRESH_MS) {
    ctrl->land_detect_timer_s += dt;
    if (ctrl->land_detect_timer_s >= LAND_CONFIRM_TIME_S) {
      altitude_control_reset(ctrl, current_height_m);
      return 0.0f;
    }
  } else {
    ctrl->land_detect_timer_s = 0.0f;
  }

  return altitude_control_update(ctrl,
                                 stick_throttle,
                                 current_height_m,
                                 current_climb_rate_ms,
                                 tilt_cos,
                                 true,
                                 dt);
}

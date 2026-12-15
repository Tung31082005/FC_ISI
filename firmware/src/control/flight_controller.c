/**
 * @file    flight_controller.c
 * @brief   Master Flight Controller Closed-Loop Pipeline Implementation.
 * @details Coordinates all Layer 4 flight control subsystems:
 *            - Altitude Controller (@ 50Hz)
 *            - Attitude Controller (@ 50Hz - 250Hz)
 *            - Rate Controller (@ 1000Hz)
 *            - Quad-X Motor Mixer & Dynamic Desaturation (@ 1000Hz)
 *          Directly outputs PWM pulses to AUX OUT 1-4 (PE14, PE13, PE11, PE9).
 *          Target MCU: STM32F427VIT6 @ 168MHz FPU (ChibiOS RTOS).
 */

#include "flight_controller.h"
#include "ch.h"
#include "hrt.h"
#include "pwm_aux.h"
#include "fast_math.h"
#include "param_mgr.h"
#include "safety.h"
#include <string.h>
#include <math.h>

#define MAX_TILT_ANGLE_RAD        0.610865f   /* 35.0 degrees maximum tilt in angle mode */
#define MAX_YAW_RATE_RAD_S        3.1415926f  /* 180.0 deg/s max manual yaw rate */
#define MAX_ACRO_RATE_RAD_S       4.0f        /* ~230 deg/s max roll/pitch rate in acro */
#define IN_AIR_MIN_THRUST         0.15f       /* Throttle threshold to declare airborne */
#define IN_AIR_MIN_HEIGHT_M       0.30f       /* Altitude threshold to declare airborne */

/*
 * Double-buffered / Seqlock shared state between 50Hz Outer Loop and 1000Hz Fast Loop
 */
typedef struct {
  float target_rate_sp[3];
  float target_thrust;
  bool  is_armed;
  bool  in_air;
} fast_cmd_t;

static volatile bool bench_override = false;

void flight_controller_set_bench_override(bool active) {
  bench_override = active;
}
static fast_cmd_t        shared_cmd;

/* Subsystem instances */
static altitude_controller_t alt_ctrl;
static pos_controller_t      pos_ctrl;
static attitude_controller_t att_ctrl;
static rate_controller_t     rate_ctrl;
static mixer_quad_t          mixer;
static land_detector_t       land_det;
static volatile bool         cached_landed = true;
static bool                  prev_autoland = false;

/* Master state */
static flight_mode_t               active_mode = FLIGHT_MODE_STABILIZE;
static flight_mode_t               prev_mode   = FLIGHT_MODE_STABILIZE;
static flight_mode_t               flt_mode_slots[3] = {
  FLIGHT_MODE_STABILIZE,
  FLIGHT_MODE_ALT_HOLD,
  FLIGHT_MODE_ACRO
};

static flight_mode_t decode_flt_mode_param(float val) {
  int idx = (int)lroundf(val);
  if (idx == 1) return FLIGHT_MODE_ALT_HOLD;
  if (idx == 2) return FLIGHT_MODE_ACRO;
  if (idx == 3) return FLIGHT_MODE_POS_HOLD;
  return FLIGHT_MODE_STABILIZE;
}
static flight_controller_status_t  diag_status;
static float                       target_yaw_rad = 0.0f;
static bool                        yaw_locked = false;
static bool                        yaw_sp_valid = false;

/* Hover throttle estimate shared by STABILIZE (throttle curve) and ALT_HOLD (feedforward) */
static float                       hover_est = 0.45f;
static float                       hover_param_synced = -1.0f;
static bool                        hover_learn_en = true;
static bool                        thr_curve_hover = true;
static float                       board_trim_roll_rad = 0.0f;
static float                       board_trim_pitch_rad = 0.0f;
static bool                        was_armed = false;
static bool                        hover_dirty = false;

#define HOVER_LPF_TAU_S           3.0f   /* STABILIZE hover estimator time constant */
#define HOVER_LEARN_MAX_TILT_COS  0.966f /* only learn when tilt < 15 deg */
#define HOVER_LEARN_MAX_VZ        0.30f  /* only learn when |climb rate| < 0.3 m/s */

static float clampf_local(float v, float lo, float hi) {
  if (!isfinite(v)) return lo;
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/*
 * PX4 MPC_THR_CURVE = 0 ("rescale to hover thrust"): stick 50 % -> hover thrust,
 * so the pilot does not need to hunt for the hover point in STABILIZE and the
 * stick is already centred when switching to ALT_HOLD.
 */
static float apply_throttle_curve(float stick) {
  stick = clampf_local(stick, 0.0f, 1.0f);
  if (!thr_curve_hover) {
    return stick;
  }
  float h = clampf_local(hover_est, 0.15f, 0.80f);
  if (stick <= 0.5f) {
    return stick * 2.0f * h;
  }
  return h + (stick - 0.5f) * 2.0f * (1.0f - h);
}

void flight_controller_sync_params(void) {
  float rr_p = param_get(PARAM_MC_ROLLRATE_P);
  float rr_i = param_get(PARAM_MC_ROLLRATE_I);
  float rr_d = param_get(PARAM_MC_ROLLRATE_D);

  float pr_p = param_get(PARAM_MC_PITCHRATE_P);
  float pr_i = param_get(PARAM_MC_PITCHRATE_I);
  float pr_d = param_get(PARAM_MC_PITCHRATE_D);

  float yr_p = param_get(PARAM_MC_YAWRATE_P);
  float yr_i = param_get(PARAM_MC_YAWRATE_I);
  float yr_d = param_get(PARAM_MC_YAWRATE_D);

  float r_p  = param_get(PARAM_MC_ROLL_P);
  float p_p  = param_get(PARAM_MC_PITCH_P);
  float y_p  = param_get(PARAM_MC_YAW_P);
  float max_ang = param_get(PARAM_MC_MAX_ANGLE_DEG) * DEG_TO_RAD_F;
  float hover_p = param_get(PARAM_MPC_THR_HOVER);
  bool  learn   = (param_get(PARAM_MPC_HOVER_LEARN) >= 0.5f);
  bool  curve   = (param_get(PARAM_MPC_THR_CURVE) < 0.5f);
  float z_p     = param_get(PARAM_MPC_Z_P);
  float zv_p    = param_get(PARAM_MPC_Z_VEL_P);
  float zv_i    = param_get(PARAM_MPC_Z_VEL_I);
  float zv_d    = param_get(PARAM_MPC_Z_VEL_D);
  float trim_r  = param_get(PARAM_SENS_BOARD_X_OFF) * DEG_TO_RAD_F;
  float trim_p  = param_get(PARAM_SENS_BOARD_Y_OFF) * DEG_TO_RAD_F;
  flight_mode_t m1 = decode_flt_mode_param(param_get(PARAM_FLT_MODE1));
  flight_mode_t m2 = decode_flt_mode_param(param_get(PARAM_FLT_MODE2));
  flight_mode_t m3 = decode_flt_mode_param(param_get(PARAM_FLT_MODE3));

  chSysLock();
  rate_control_set_gains(&rate_ctrl, 0, rr_p, rr_i, rr_d, 0.0f);
  rate_control_set_gains(&rate_ctrl, 1, pr_p, pr_i, pr_d, 0.0f);
  rate_control_set_gains(&rate_ctrl, 2, yr_p, yr_i, yr_d, 0.0f);
  att_ctrl.p_roll  = r_p;
  att_ctrl.p_pitch = p_p;
  att_ctrl.p_yaw   = y_p;
  att_ctrl.max_tilt_rad = max_ang;
  flt_mode_slots[0] = m1;
  flt_mode_slots[1] = m2;
  flt_mode_slots[2] = m3;
  chSysUnlock();

  /* Outer-loop-only state (same thread as flight_controller_update_outer_loop) */
  altitude_control_set_gains(&alt_ctrl, z_p, zv_p, zv_i, zv_d);
  pos_control_set_gains(&pos_ctrl,
                        param_get(PARAM_MPC_XY_P),
                        param_get(PARAM_MPC_XY_VEL_P),
                        param_get(PARAM_MPC_XY_VEL_I),
                        param_get(PARAM_MPC_XY_VEL_D));
  hover_learn_en = learn;
  thr_curve_hover = curve;
  board_trim_roll_rad = trim_r;
  board_trim_pitch_rad = trim_p;
  /* Only re-seed the hover estimate when MPC_THR_HOVER itself was changed,
   * so hot-tuning a PID gain mid-flight does not throw away the learned value. */
  if (fabsf(hover_p - hover_param_synced) > 1e-4f) {
    hover_param_synced = hover_p;
    hover_est = clampf_local(hover_p, 0.15f, 0.80f);
    altitude_control_set_hover(&alt_ctrl, hover_est, learn);
  } else {
    altitude_control_set_hover(&alt_ctrl, altitude_control_get_hover(&alt_ctrl), learn);
  }
}

void flight_controller_init(void) {
  altitude_control_init(&alt_ctrl);
  pos_control_init(&pos_ctrl);
  hover_param_synced = -1.0f;
  was_armed = false;
  hover_dirty = false;
  attitude_control_init(&att_ctrl);
  rate_control_init(&rate_ctrl);
  mixer_init(&mixer);
  land_detector_init(&land_det);
  cached_landed = true;
  prev_autoland = false;
  flight_controller_sync_params();

  active_mode = FLIGHT_MODE_STABILIZE;
  prev_mode   = FLIGHT_MODE_STABILIZE;
  target_yaw_rad = 0.0f;
  yaw_locked = false;
  yaw_sp_valid = false;

  memset(&shared_cmd, 0, sizeof(shared_cmd));
  memset(&diag_status, 0, sizeof(diag_status));

  /* Ensure AUX 1-4 start in disarmed safe state */
  for (uint8_t i = 1; i <= 4; i++) {
    pwm_aux_set_pulse(i, PWM_PULSE_DISARMED);
  }
}

void flight_controller_reset(void) {
  altitude_control_reset(&alt_ctrl, 0.0f);
  pos_control_reset(&pos_ctrl, 0.0f, 0.0f);
  rate_control_reset(&rate_ctrl);
  target_yaw_rad = 0.0f;
  yaw_locked = false;
  yaw_sp_valid = false;

  chSysLock();
  shared_cmd.target_rate_sp[0] = 0.0f;
  shared_cmd.target_rate_sp[1] = 0.0f;
  shared_cmd.target_rate_sp[2] = 0.0f;
  shared_cmd.target_thrust     = 0.0f;
  shared_cmd.is_armed          = false;
  shared_cmd.in_air            = false;
  chSysUnlock();
}

void flight_controller_update_outer_loop(const rc_input_data_t *rc,
                                        const ahrs_state_t *ahrs,
                                        const altitude_state_t *alt,
                                        const position_state_t *pos,
                                        bool armed,
                                        float dt) {
  if (dt <= 1e-5f) {
    dt = 0.02f;
  }

  /* 1. Mode Selection from RC Mode Switch (3 programmable PX4-style slots) */
  if (rc != NULL && rc->active) {
    if (rc->mode_switch == RC_SWITCH_LOW) {
      active_mode = flt_mode_slots[0];
    } else if (rc->mode_switch == RC_SWITCH_MID) {
      active_mode = flt_mode_slots[1];
    } else {
      active_mode = flt_mode_slots[2];
    }
  }

  /* 2. In-Air Detection for Ground Spool-Up & Anti-Windup Protection */
  float current_height_m = (alt != NULL) ? alt->height_m : 0.0f;
  float current_climb_ms = (alt != NULL) ? alt->climb_rate_ms : 0.0f;
  float current_throttle = (rc != NULL && rc->active) ? rc->throttle : 0.0f;

  /* Seamless mid-air handoff when entering ALT_HOLD or POS_HOLD from STABILIZE/ACRO */
  bool is_alt_mode  = (active_mode == FLIGHT_MODE_ALT_HOLD || active_mode == FLIGHT_MODE_POS_HOLD);
  bool was_alt_mode = (prev_mode == FLIGHT_MODE_ALT_HOLD   || prev_mode == FLIGHT_MODE_POS_HOLD);
  if (is_alt_mode && !was_alt_mode) {
    bool mid_air_entry = armed && (current_throttle > 0.25f);
    /* Seed ALT_HOLD feedforward with the hover thrust learned while flying STABILIZE */
    altitude_control_set_hover(&alt_ctrl, hover_est, hover_learn_en);
    altitude_control_notify_mode_entry(&alt_ctrl, current_height_m, mid_air_entry);
  } else if (!is_alt_mode && was_alt_mode) {
    /* Leaving ALT_HOLD/POS_HOLD: keep what the altitude controller learned */
    hover_est = altitude_control_get_hover(&alt_ctrl);
  }
  if (active_mode == FLIGHT_MODE_POS_HOLD && prev_mode != FLIGHT_MODE_POS_HOLD) {
    pos_control_reset(&pos_ctrl, (pos != NULL) ? pos->x : 0.0f, (pos != NULL) ? pos->y : 0.0f);
  }
  prev_mode = active_mode;

  /* Persist learned hover throttle to FRAM once per flight, on disarm (PX4 behaviour) */
  if (was_armed && !armed && hover_dirty && hover_learn_en) {
    float learned = is_alt_mode ? altitude_control_get_hover(&alt_ctrl) : hover_est;
    learned = clampf_local(learned, 0.15f, 0.80f);
    if (fabsf(learned - param_get(PARAM_MPC_THR_HOVER)) > 0.01f) {
      param_set(PARAM_MPC_THR_HOVER, learned);
      hover_param_synced = param_get(PARAM_MPC_THR_HOVER);
      (void)param_save_all();
    }
    hover_dirty = false;
  }
  was_armed = armed;

  /* Never declare in_air from barometer drift alone while throttle stick is at zero */
  bool in_air = armed && (apply_throttle_curve(current_throttle) > IN_AIR_MIN_THRUST);
  if (is_alt_mode) {
    in_air = armed && altitude_control_is_airborne(&alt_ctrl);
  }

  /* 3. Outer Loop Angle / Attitude Generation */
  bool autoland = safety_is_failsafe_landing();
  if (prev_autoland && !autoland && armed && is_alt_mode) {
    altitude_control_notify_mode_entry(&alt_ctrl, current_height_m, true);
  }

  float target_roll_rad = 0.0f;
  float target_pitch_rad = 0.0f;
  float rate_sp[3] = {0.0f, 0.0f, 0.0f};
  float effective_thrust = 0.0f;

  if (!armed || (!autoland && (rc == NULL || !rc->active))) {
    /* Safe zero state when disarmed or signal lost on ground */
    altitude_control_reset(&alt_ctrl, current_height_m);
    pos_control_reset(&pos_ctrl, (pos != NULL) ? pos->x : 0.0f, (pos != NULL) ? pos->y : 0.0f);
    land_detector_reset(&land_det);
    yaw_locked = false;
    yaw_sp_valid = false;
    rate_sp[0] = 0.0f;
    rate_sp[1] = 0.0f;
    rate_sp[2] = 0.0f;
    effective_thrust = 0.0f;
    in_air = false;
  } else if (autoland) {
    pos_control_reset(&pos_ctrl, (pos != NULL) ? pos->x : 0.0f, (pos != NULL) ? pos->y : 0.0f);
    /* Indoor Failsafe Auto-Land: hold level + current yaw, descend smoothly at -0.50 m/s */
    target_roll_rad  = board_trim_roll_rad;
    target_pitch_rad = board_trim_pitch_rad;
    if (ahrs != NULL) {
      if (!yaw_sp_valid) {
        target_yaw_rad = ahrs->euler.yaw;
        yaw_sp_valid = true;
      }
      yaw_locked = true;
      quaternion_t q_sp;
      quat_from_euler(&q_sp, target_roll_rad, target_pitch_rad, target_yaw_rad);
      attitude_control_update(&att_ctrl, &ahrs->q, &q_sp, rate_sp);
    }
    float tilt_cos = 1.0f;
    if (ahrs != NULL) {
      float q1 = ahrs->q.q1;
      float q2 = ahrs->q.q2;
      tilt_cos = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
    }
    if (!prev_autoland && !altitude_control_is_airborne(&alt_ctrl)) {
      altitude_control_set_hover(&alt_ctrl, hover_est, false);
      altitude_control_notify_mode_entry(&alt_ctrl, current_height_m, true);
    }
    effective_thrust = altitude_control_update_autoland(&alt_ctrl, -0.50f, current_climb_ms, tilt_cos, dt);
    if (land_detector_is_maybe_landed(&land_det)) {
      altitude_control_bleed_integrator(&alt_ctrl, dt);
    }
    in_air = armed;
  } else if (active_mode == FLIGHT_MODE_ACRO) {
    pos_control_reset(&pos_ctrl, (pos != NULL) ? pos->x : 0.0f, (pos != NULL) ? pos->y : 0.0f);
    /* Acro Mode: Direct stick to rate mapping */
    yaw_locked = false;
    yaw_sp_valid = false;
    rate_sp[0] = rc->roll * MAX_ACRO_RATE_RAD_S;
    rate_sp[1] = -rc->pitch * MAX_ACRO_RATE_RAD_S;
    rate_sp[2] = rc->yaw * MAX_YAW_RATE_RAD_S;
    effective_thrust = apply_throttle_curve(rc->throttle);
  } else {
    /* Stabilize, Altitude Hold, or Position Hold (Loiter) */
    bool pos_alt_ok = (alt == NULL || alt->height_m >= 0.35f);
    if (active_mode == FLIGHT_MODE_POS_HOLD &&
        pos != NULL && pos->local_pos_valid && in_air && pos_alt_ok && ahrs != NULL) {
      pos_control_update(&pos_ctrl, rc->roll, rc->pitch,
                         pos->x, pos->y, pos->vx, pos->vy,
                         ahrs->euler.yaw, in_air, dt,
                         &target_roll_rad, &target_pitch_rad);
    } else {
      if (active_mode == FLIGHT_MODE_POS_HOLD) {
        pos_control_reset(&pos_ctrl, (pos != NULL) ? pos->x : 0.0f, (pos != NULL) ? pos->y : 0.0f);
      }
      target_roll_rad  = rc->roll * att_ctrl.max_tilt_rad;
      target_pitch_rad = -rc->pitch * att_ctrl.max_tilt_rad;
      attitude_control_clamp_tilt(&target_roll_rad, &target_pitch_rad, att_ctrl.max_tilt_rad);
    }
    /*
     * Level-horizon trim (PX4 SENS_BOARD_X/Y_OFF): if the FC is not mounted perfectly
     * flat, "AHRS level" is not "airframe level" and the drone slides sideways even
     * with centred sticks. Hold the board at the attitude it reads when the frame is level.
     */
    target_roll_rad  += board_trim_roll_rad;
    target_pitch_rad += board_trim_pitch_rad;

    /* Heading Hold Logic: Lock yaw when stick centered, integrate continuously when deflected */
    if (ahrs != NULL) {
      if (fabsf(rc->yaw) > 0.05f) {
        if (!yaw_sp_valid) {
          target_yaw_rad = ahrs->euler.yaw;
          yaw_sp_valid = true;
        }
        yaw_locked = false;
        target_yaw_rad += rc->yaw * MAX_YAW_RATE_RAD_S * dt;
      } else {
        if (!yaw_locked) {
          target_yaw_rad = ahrs->euler.yaw;
          yaw_locked = true;
          yaw_sp_valid = true;
        }
      }

      /* Wrap target yaw to [-pi, +pi] */
      if (target_yaw_rad > (float)M_PI) target_yaw_rad -= (float)(2.0 * M_PI);
      if (target_yaw_rad < -(float)M_PI) target_yaw_rad += (float)(2.0 * M_PI);

      /* Build target attitude quaternion q_sp from Euler (Roll, Pitch, Yaw) */
      quaternion_t q_sp;
      quat_from_euler(&q_sp, target_roll_rad, target_pitch_rad, target_yaw_rad);

      /* Run Attitude Controller Square Root P Loop */
      attitude_control_update(&att_ctrl, &ahrs->q, &q_sp, rate_sp);
    }

    /* Collective Thrust Generation */
    if (is_alt_mode && alt != NULL && ahrs != NULL) {
      /* Altitude Hold Mode: PX4-style 62.5% takeoff trigger + cascaded Z-Velocity & Height PID */
      float q1 = ahrs->q.q1;
      float q2 = ahrs->q.q2;
      float tilt_cos = 1.0f - 2.0f * (q1 * q1 + q2 * q2); /* R33 represents body vertical projection */
      effective_thrust = altitude_control_update_px4(&alt_ctrl, rc->throttle,
                                                     current_height_m, current_climb_ms,
                                                     tilt_cos, armed, dt);
      if (land_detector_is_maybe_landed(&land_det)) {
        altitude_control_bleed_integrator(&alt_ctrl, dt);
      }
      in_air = armed && altitude_control_is_airborne(&alt_ctrl);
      hover_est = altitude_control_get_hover(&alt_ctrl);
      if (in_air) hover_dirty = true;
    } else {
      /* Stabilize Mode: manual throttle, stick centre = hover thrust */
      effective_thrust = apply_throttle_curve(rc->throttle);

      /* Learn hover thrust while the pilot is holding a roughly steady height */
      if (ahrs != NULL && alt != NULL && in_air) {
        float q1 = ahrs->q.q1;
        float q2 = ahrs->q.q2;
        float tilt_cos = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
        if (hover_learn_en && tilt_cos > HOVER_LEARN_MAX_TILT_COS &&
            fabsf(current_climb_ms) < HOVER_LEARN_MAX_VZ &&
            effective_thrust > 0.15f && effective_thrust < 0.85f) {
          float sample = effective_thrust * tilt_cos;
          hover_est += (sample - hover_est) * (dt / (HOVER_LPF_TAU_S + dt));
          hover_est = clampf_local(hover_est, 0.15f, 0.80f);
          hover_dirty = true;
        }
      }
    }
  }

  /* 3b. Update 50Hz Land Detector (with ground-effect bounce rejection) */
  float rx_dps = (ahrs != NULL) ? (ahrs->rates_body[0] * RAD_TO_DEG_F) : 0.0f;
  float ry_dps = (ahrs != NULL) ? (ahrs->rates_body[1] * RAD_TO_DEG_F) : 0.0f;
  float az_earth = (alt != NULL) ? alt->accel_z_ned : 0.0f;
  bool alt_airborne = (is_alt_mode || autoland) &&
                      altitude_control_is_airborne(&alt_ctrl);
  land_detector_update(&land_det, armed, effective_thrust, hover_est,
                       current_climb_ms, az_earth, rx_dps, ry_dps,
                       alt_airborne, dt);
  cached_landed = land_detector_is_landed(&land_det);
  prev_autoland = autoland;

  /* 4. Atomically commit commands to shared fast-loop buffer (chSysLock prevents HIGHPRIO preemption) */
  chSysLock();
  shared_cmd.target_rate_sp[0] = rate_sp[0];
  shared_cmd.target_rate_sp[1] = rate_sp[1];
  shared_cmd.target_rate_sp[2] = rate_sp[2];
  shared_cmd.target_thrust     = effective_thrust;
  shared_cmd.is_armed          = armed;
  shared_cmd.in_air            = in_air;
  chSysUnlock();

  /* 5. Update diagnostic snapshot */
  chSysLock();
  diag_status.mode              = active_mode;
  diag_status.is_armed          = armed;
  diag_status.in_air            = in_air;
  diag_status.target_roll_deg   = target_roll_rad * (180.0f / (float)M_PI);
  diag_status.target_pitch_deg  = target_pitch_rad * (180.0f / (float)M_PI);
  diag_status.target_yaw_deg    = target_yaw_rad * (180.0f / (float)M_PI);
  diag_status.target_rate_sp[0] = rate_sp[0];
  diag_status.target_rate_sp[1] = rate_sp[1];
  diag_status.target_rate_sp[2] = rate_sp[2];
  diag_status.target_thrust     = effective_thrust;
  chSysUnlock();
}

void flight_controller_update_fast_loop(const float gyro_rad_s[3], uint16_t motor_pwm[4]) {
  /*
   * 1. Atomic Read of Outer Loop Commands (Zero spinlock, immune to priority inversion)
   */
  fast_cmd_t cmd;
  chSysLock();
  cmd = shared_cmd;
  chSysUnlock();

  uint16_t pwm_out[4] = {PWM_PULSE_DISARMED, PWM_PULSE_DISARMED, PWM_PULSE_DISARMED, PWM_PULSE_DISARMED};
  float torque[3] = {0.0f, 0.0f, 0.0f};

  if (!cmd.is_armed) {
    /* Disarmed: Enforce strictly 900 us on all 4 motors unless bench override (ESC cal / motor test) is active */
    rate_control_reset(&rate_ctrl);
    if (!bench_override) {
      for (uint8_t i = 1; i <= 4; i++) {
        pwm_aux_set_pulse(i, PWM_PULSE_DISARMED);
      }
    }
  } else if (!cmd.in_air && cmd.target_thrust < 0.05f) {
    /* Armed at 0% throttle on the ground: hold smooth idle (1050us) without fighting desk vibration */
    bench_override = false;
    rate_control_reset(&rate_ctrl);
    for (uint8_t i = 0; i < 4; i++) {
      pwm_out[i] = PWM_PULSE_IDLE;
      pwm_aux_set_pulse(i + 1, PWM_PULSE_IDLE);
    }
  } else {
    bench_override = false;
    static uint32_t last_fast_loop_us = 0;
    uint32_t now_us = hrt_micros();
    float dt_fast = 0.001f;
    if (last_fast_loop_us != 0U) {
      uint32_t elapsed_us = now_us - last_fast_loop_us;
      if (elapsed_us >= 200U && elapsed_us <= 5000U) {
        dt_fast = (float)elapsed_us * 1e-6f;
      }
    }
    last_fast_loop_us = now_us;

    /*
     * 2. Inner Rate Controller (@ 1000Hz): Gyro rate -> Control torques
     */
    rate_control_update(&rate_ctrl, cmd.target_rate_sp, gyro_rad_s, dt_fast, cmd.in_air, torque);

    /*
     * 3. Quad-X Motor Mixer & Dynamic Desaturation (@ 1000Hz)
     */
    mixer_update(&mixer, cmd.target_thrust, torque[0], torque[1], torque[2],
                 cmd.is_armed, cmd.in_air, pwm_out);

    /*
     * 4. Direct Hardware Output to AUX OUT 1-4 (TIM1 @ 400Hz)
     */
    pwm_aux_set_pulse(1, pwm_out[0]);
    pwm_aux_set_pulse(2, pwm_out[1]);
    pwm_aux_set_pulse(3, pwm_out[2]);
    pwm_aux_set_pulse(4, pwm_out[3]);
  }

  /* Copy output if requested */
  if (motor_pwm != NULL) {
    motor_pwm[0] = pwm_out[0];
    motor_pwm[1] = pwm_out[1];
    motor_pwm[2] = pwm_out[2];
    motor_pwm[3] = pwm_out[3];
  }

  /* Cache diagnostics */
  chSysLock();
  diag_status.torque_demand[0] = torque[0];
  diag_status.torque_demand[1] = torque[1];
  diag_status.torque_demand[2] = torque[2];
  diag_status.motor_pwm[0]     = pwm_out[0];
  diag_status.motor_pwm[1]     = pwm_out[1];
  diag_status.motor_pwm[2]     = pwm_out[2];
  diag_status.motor_pwm[3]     = pwm_out[3];
  chSysUnlock();
}

void flight_controller_get_status(flight_controller_status_t *out) {
  if (out != NULL) {
    chSysLock();
    *out = diag_status;
    chSysUnlock();
  }
}

void flight_controller_set_mode(flight_mode_t mode) {
  active_mode = mode;
}

flight_mode_t flight_controller_get_mode(void) {
  return active_mode;
}

const char *flight_controller_get_mode_name(flight_mode_t mode) {
  switch (mode) {
    case FLIGHT_MODE_STABILIZE: return "STABILIZE";
    case FLIGHT_MODE_ALT_HOLD:  return "ALT_HOLD";
    case FLIGHT_MODE_ACRO:      return "ACRO";
    case FLIGHT_MODE_POS_HOLD:  return "POS_HOLD";
    default:                    return "UNKNOWN";
  }
}

bool flight_controller_is_landed(void) {
  return cached_landed;
}

land_state_t flight_controller_get_land_state(void) {
  return land_det.state;
}

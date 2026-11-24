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
#include "pwm_aux.h"
#include "fast_math.h"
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

static volatile uint32_t seqlock = 0;
static fast_cmd_t        shared_cmd;

/* Subsystem instances */
static altitude_controller_t alt_ctrl;
static attitude_controller_t att_ctrl;
static rate_controller_t     rate_ctrl;
static mixer_quad_t          mixer;

/* Master state */
static flight_mode_t               active_mode = FLIGHT_MODE_STABILIZE;
static flight_controller_status_t  diag_status;
static float                       target_yaw_rad = 0.0f;
static bool                        yaw_locked = false;

void flight_controller_init(void) {
  altitude_control_init(&alt_ctrl);
  attitude_control_init(&att_ctrl);
  rate_control_init(&rate_ctrl);
  mixer_init(&mixer);

  active_mode = FLIGHT_MODE_STABILIZE;
  target_yaw_rad = 0.0f;
  yaw_locked = false;

  memset(&shared_cmd, 0, sizeof(shared_cmd));
  memset(&diag_status, 0, sizeof(diag_status));
  seqlock = 0;

  /* Ensure AUX 1-4 start in disarmed safe state */
  for (uint8_t i = 1; i <= 4; i++) {
    pwm_aux_set_pulse(i, PWM_PULSE_DISARMED);
  }
}

void flight_controller_reset(void) {
  altitude_control_reset(&alt_ctrl, 0.0f);
  rate_control_reset(&rate_ctrl);
  target_yaw_rad = 0.0f;
  yaw_locked = false;

  seqlock++;
  shared_cmd.target_rate_sp[0] = 0.0f;
  shared_cmd.target_rate_sp[1] = 0.0f;
  shared_cmd.target_rate_sp[2] = 0.0f;
  shared_cmd.target_thrust     = 0.0f;
  shared_cmd.is_armed          = false;
  shared_cmd.in_air            = false;
  seqlock++;
}

void flight_controller_update_outer_loop(const rc_input_data_t *rc,
                                        const ahrs_state_t *ahrs,
                                        const altitude_state_t *alt,
                                        bool armed,
                                        float dt) {
  if (dt <= 1e-5f) {
    dt = 0.02f;
  }

  /* 1. Mode Selection from RC CH6 (Switch 3-pos) */
  if (rc != NULL && rc->active) {
    if (rc->mode_switch == RC_SWITCH_LOW) {
      active_mode = FLIGHT_MODE_STABILIZE;
    } else if (rc->mode_switch == RC_SWITCH_MID) {
      active_mode = FLIGHT_MODE_ALT_HOLD;
    } else {
      active_mode = FLIGHT_MODE_ACRO;
    }
  }

  /* 2. In-Air Detection for Ground Spool-Up & Anti-Windup Protection */
  float current_height_m = (alt != NULL) ? alt->height_m : 0.0f;
  float current_climb_ms = (alt != NULL) ? alt->climb_rate_ms : 0.0f;
  float current_throttle = (rc != NULL && rc->active) ? rc->throttle : 0.0f;

  bool in_air = armed && (current_throttle > IN_AIR_MIN_THRUST || current_height_m > IN_AIR_MIN_HEIGHT_M);

  /* 3. Outer Loop Angle / Attitude Generation */
  float target_roll_rad = 0.0f;
  float target_pitch_rad = 0.0f;
  float rate_sp[3] = {0.0f, 0.0f, 0.0f};
  float effective_thrust = 0.0f;

  if (!armed || rc == NULL || !rc->active) {
    /* Safe zero state when disarmed or signal lost */
    yaw_locked = false;
    rate_sp[0] = 0.0f;
    rate_sp[1] = 0.0f;
    rate_sp[2] = 0.0f;
    effective_thrust = 0.0f;
    in_air = false;
  } else if (active_mode == FLIGHT_MODE_ACRO) {
    /* Acro Mode: Direct stick to rate mapping */
    yaw_locked = false;
    rate_sp[0] = rc->roll * MAX_ACRO_RATE_RAD_S;
    rate_sp[1] = rc->pitch * MAX_ACRO_RATE_RAD_S;
    rate_sp[2] = rc->yaw * MAX_YAW_RATE_RAD_S;
    effective_thrust = rc->throttle;
  } else {
    /* Stabilize or Altitude Hold: Angle Control Mode */
    target_roll_rad  = rc->roll * MAX_TILT_ANGLE_RAD;
    target_pitch_rad = rc->pitch * MAX_TILT_ANGLE_RAD;

    /* Heading Hold Logic: Lock yaw when stick centered, slew when deflected */
    if (ahrs != NULL) {
      if (fabsf(rc->yaw) > 0.05f) {
        yaw_locked = false;
        target_yaw_rad = ahrs->euler.yaw + rc->yaw * MAX_YAW_RATE_RAD_S * dt;
      } else {
        if (!yaw_locked) {
          target_yaw_rad = ahrs->euler.yaw;
          yaw_locked = true;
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
    if (active_mode == FLIGHT_MODE_ALT_HOLD && alt != NULL && ahrs != NULL) {
      /* Altitude Hold Mode: Run cascaded Z-Velocity & Height PID */
      float q1 = ahrs->q.q1;
      float q2 = ahrs->q.q2;
      float tilt_cos = 1.0f - 2.0f * (q1 * q1 + q2 * q2); /* R33 represents body vertical projection */
      effective_thrust = altitude_control_update(&alt_ctrl, rc->throttle,
                                                 current_height_m, current_climb_ms,
                                                 tilt_cos, in_air, dt);
    } else {
      /* Stabilize Mode: Direct stick throttle */
      effective_thrust = rc->throttle;
    }
  }

  /* 4. Atomically commit commands to shared fast-loop buffer (Seqlock) */
  seqlock++;
  shared_cmd.target_rate_sp[0] = rate_sp[0];
  shared_cmd.target_rate_sp[1] = rate_sp[1];
  shared_cmd.target_rate_sp[2] = rate_sp[2];
  shared_cmd.target_thrust     = effective_thrust;
  shared_cmd.is_armed          = armed;
  shared_cmd.in_air            = in_air;
  seqlock++;

  /* 5. Update diagnostic snapshot */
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
}

void flight_controller_update_fast_loop(const float gyro_rad_s[3], uint16_t motor_pwm[4]) {
  /*
   * 1. Lock-free Atomic Read of Outer Loop Commands (Seqlock reader)
   */
  fast_cmd_t cmd;
  do {
    uint32_t seq = seqlock;
    if (seq & 1U) continue; /* Write in progress, wait */
    cmd = shared_cmd;
    if (seqlock == seq) break; /* Consistent snapshot verified */
  } while (true);

  uint16_t pwm_out[4] = {PWM_PULSE_DISARMED, PWM_PULSE_DISARMED, PWM_PULSE_DISARMED, PWM_PULSE_DISARMED};
  float torque[3] = {0.0f, 0.0f, 0.0f};

  if (!cmd.is_armed) {
    /* Disarmed: Enforce strictly 900 us on all 4 motors */
    rate_control_reset(&rate_ctrl);
    for (uint8_t i = 1; i <= 4; i++) {
      pwm_aux_set_pulse(i, PWM_PULSE_DISARMED);
    }
  } else {
    /*
     * 2. Inner Rate Controller (@ 1000Hz): Gyro rate -> Control torques
     */
    rate_control_update(&rate_ctrl, cmd.target_rate_sp, gyro_rad_s, 0.001f, cmd.in_air, torque);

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
  diag_status.torque_demand[0] = torque[0];
  diag_status.torque_demand[1] = torque[1];
  diag_status.torque_demand[2] = torque[2];
  diag_status.motor_pwm[0]     = pwm_out[0];
  diag_status.motor_pwm[1]     = pwm_out[1];
  diag_status.motor_pwm[2]     = pwm_out[2];
  diag_status.motor_pwm[3]     = pwm_out[3];
}

void flight_controller_get_status(flight_controller_status_t *out) {
  if (out != NULL) {
    *out = diag_status;
  }
}

void flight_controller_set_mode(flight_mode_t mode) {
  active_mode = mode;
}

const char *flight_controller_get_mode_name(flight_mode_t mode) {
  switch (mode) {
    case FLIGHT_MODE_STABILIZE: return "STABILIZE";
    case FLIGHT_MODE_ALT_HOLD:  return "ALT_HOLD";
    case FLIGHT_MODE_ACRO:      return "ACRO";
    default:                    return "UNKNOWN";
  }
}

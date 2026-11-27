/**
 * @file    mixer.c
 * @brief   Quad-X Multirotor Motor Mixer Implementation with Dynamic Desaturation.
 * @details Implements geometry mixing, top-saturation throttle reduction,
 *          AirMode zero-throttle floor boost, and yaw priority demarcation.
 */

#include "mixer.h"
#include "fast_math.h"
#include <math.h>

void mixer_init(mixer_quad_t *mixer) {
  if (mixer == NULL) {
    return;
  }

  mixer->idle_throttle    = 0.05f; /* 5% normalized thrust ~ 1050us */
  mixer->airmode_enabled  = true;  /* AirMode enabled by default */

  mixer->throttle_effective = 0.0f;
  mixer->yaw_scale_applied  = 1.0f;

  for (int i = 0; i < 4; i++) {
    mixer->last_motor_norm[i] = 0.0f;
    mixer->last_pwm[i]        = PWM_PULSE_DISARMED;
  }
}

void mixer_update(mixer_quad_t *mixer,
                  float throttle,
                  float roll,
                  float pitch,
                  float yaw,
                  bool armed,
                  bool in_air,
                  uint16_t pwm_out[4]) {
  if (pwm_out == NULL) {
    return;
  }

  /* Safety Check: If disarmed or non-finite inputs, force all motors to safe 900us immediately */
  if (!armed || !isfinite(throttle) || !isfinite(roll) || !isfinite(pitch) || !isfinite(yaw)) {
    for (int i = 0; i < 4; i++) {
      pwm_out[i] = PWM_PULSE_DISARMED;
      if (mixer != NULL) {
        mixer->last_motor_norm[i] = 0.0f;
        mixer->last_pwm[i]        = PWM_PULSE_DISARMED;
      }
    }
    if (mixer != NULL) {
      mixer->throttle_effective = 0.0f;
      mixer->yaw_scale_applied  = 1.0f;
    }
    return;
  }

  /* 1. Base Geometry for Quad-X Frame (Props-Out / MOT Tab Diagram: M1/M2 CW, M3/M4 CCW):
   * M1: Front Right (CW)  -> -Roll + Pitch - Yaw
   * M2: Rear Left   (CW)  -> +Roll - Pitch - Yaw
   * M3: Front Left  (CCW) -> +Roll + Pitch + Yaw
   * M4: Rear Right  (CCW) -> -Roll - Pitch + Yaw
   */
  float m1 = -roll + pitch - yaw;
  float m2 =  roll - pitch - yaw;
  float m3 =  roll + pitch + yaw;
  float m4 = -roll - pitch + yaw;

  /* 2. Roll/Pitch span check */
  float rp1 = -roll + pitch;
  float rp2 =  roll - pitch;
  float rp3 =  roll + pitch;
  float rp4 = -roll - pitch;

  float rp_max = fmaxf(fmaxf(rp1, rp2), fmaxf(rp3, rp4));
  float rp_min = fminf(fminf(rp1, rp2), fminf(rp3, rp4));
  float rp_span = rp_max - rp_min;

  /* 3. Total span check & Dynamic Yaw Demarcation */
  float tot_max = fmaxf(fmaxf(m1, m2), fmaxf(m3, m4));
  float tot_min = fminf(fminf(m1, m2), fminf(m3, m4));
  float tot_span = tot_max - tot_min;

  float yaw_scale = 1.0f;

  if (tot_span > 1.0f) {
    if (rp_span < 1.0f) {
      /* Yaw takes only the remainder band; Roll/Pitch has 100% priority */
      float available_for_yaw = 1.0f - rp_span;
      float yaw_span = tot_span - rp_span;
      if (yaw_span > 1e-6f) {
        yaw_scale = available_for_yaw / yaw_span;
      } else {
        yaw_scale = 0.0f;
      }
      yaw_scale = constrain_float(yaw_scale, 0.0f, 1.0f);
      yaw *= yaw_scale;

      /* Recompute motor outputs with scaled yaw */
      m1 = -roll + pitch - yaw;
      m2 =  roll - pitch - yaw;
      m3 =  roll + pitch + yaw;
      m4 = -roll - pitch + yaw;

      tot_max = fmaxf(fmaxf(m1, m2), fmaxf(m3, m4));
      tot_min = fminf(fminf(m1, m2), fminf(m3, m4));
    } else {
      /* Even Roll/Pitch exceeds 1.0, suppress yaw entirely and scale roll/pitch */
      yaw_scale = 0.0f;
      yaw = 0.0f;
      float scale = 1.0f / rp_span;
      roll *= scale;
      pitch *= scale;

      m1 = -roll + pitch;
      m2 =  roll - pitch;
      m3 =  roll + pitch;
      m4 = -roll - pitch;

      tot_max = fmaxf(fmaxf(m1, m2), fmaxf(m3, m4));
      tot_min = fminf(fminf(m1, m2), fminf(m3, m4));
    }
  }

  /* 4. Apply Throttle with Dynamic Desaturation */
  float curr_throttle = constrain_float(throttle, 0.0f, 1.0f);
  float idle_floor = (mixer != NULL) ? mixer->idle_throttle : 0.05f;
  bool airmode = (mixer != NULL) ? mixer->airmode_enabled : true;
  float min_allowed = (in_air && airmode) ? idle_floor : 0.0f;

  /* Upper saturation check: throttle reduction to preserve roll/pitch authority */
  if (curr_throttle + tot_max > 1.0f) {
    curr_throttle = 1.0f - tot_max;
  }

  /* Lower saturation check: throttle boost for AirMode idle floor */
  if (curr_throttle + tot_min < min_allowed) {
    curr_throttle = min_allowed - tot_min;
  }

  /* Re-check upper limit after lower boost (hard safety limit) */
  if (curr_throttle + tot_max > 1.0f) {
    curr_throttle = 1.0f - tot_max;
  }

  float u1 = constrain_float(curr_throttle + m1, 0.0f, 1.0f);
  float u2 = constrain_float(curr_throttle + m2, 0.0f, 1.0f);
  float u3 = constrain_float(curr_throttle + m3, 0.0f, 1.0f);
  float u4 = constrain_float(curr_throttle + m4, 0.0f, 1.0f);

  if (!isfinite(u1) || !isfinite(u2) || !isfinite(u3) || !isfinite(u4)) {
    for (int i = 0; i < 4; i++) {
      pwm_out[i] = PWM_PULSE_DISARMED;
      if (mixer != NULL) {
        mixer->last_motor_norm[i] = 0.0f;
        mixer->last_pwm[i]        = PWM_PULSE_DISARMED;
      }
    }
    return;
  }

  /* 5. Convert to Hardware PWM microseconds [1050us, 2000us] */
  float pwm_range = (float)(PWM_PULSE_MAX - PWM_PULSE_IDLE);

  pwm_out[0] = (uint16_t)roundf((float)PWM_PULSE_IDLE + u1 * pwm_range);
  pwm_out[1] = (uint16_t)roundf((float)PWM_PULSE_IDLE + u2 * pwm_range);
  pwm_out[2] = (uint16_t)roundf((float)PWM_PULSE_IDLE + u3 * pwm_range);
  pwm_out[3] = (uint16_t)roundf((float)PWM_PULSE_IDLE + u4 * pwm_range);

  /* Store diagnostics */
  if (mixer != NULL) {
    mixer->throttle_effective = curr_throttle;
    mixer->yaw_scale_applied  = yaw_scale;

    mixer->last_motor_norm[0] = u1;
    mixer->last_motor_norm[1] = u2;
    mixer->last_motor_norm[2] = u3;
    mixer->last_motor_norm[3] = u4;

    mixer->last_pwm[0] = pwm_out[0];
    mixer->last_pwm[1] = pwm_out[1];
    mixer->last_pwm[2] = pwm_out[2];
    mixer->last_pwm[3] = pwm_out[3];
  }
}

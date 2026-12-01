/**
 * @file    safety.c
 * @brief   Flight Safety Supervisor & Arming State Machine implementation.
 *          Layer 5 (System Supervisor / Commander Subsystem).
 */

#include "safety.h"
#include "px4io.h"
#include "pwm_aux.h"
#include "rc_input.h"
#include "mpu6000.h"
#include "battery.h"
#include "rgbled.h"
#include "buzzer.h"
#include "logger.h"
#include "param_mgr.h"
#include "hrt.h"
#include "flight_controller.h"
#include <string.h>
#include <math.h>

#define CRASH_TILT_MAX_DEG          60.0f  /**< Tilt limit: cos(roll)*cos(pitch) */
#define CRASH_RATE_MAX_DEG_S        300.0f /**< Rate threshold: flips above this are intentional */
#define CRASH_DEBOUNCE_THRESHOLD_MS 500U   /**< 500ms continuous violation required */
#define AUTOLAND_TIMEOUT_MS         20000U /**< Max Indoor Auto-Land duration before disarm */
#define RC_RECOVER_HYST_MS          400U   /**< Continuous valid RC required to exit Auto-Land */

static safety_status_t safety_status;
static bool prev_safety_off = false;
static rc_switch_state_t prev_arm_switch = RC_SWITCH_LOW;
static uint32_t arm_start_ms = 0;
static uint32_t autoland_start_ms = 0;
static uint32_t rc_recover_start_ms = 0;
static volatile bool failsafe_autoland_flag = false;
static bool gcs_autoland = false;
static bool gcs_autoland_baseline_valid = false;
static float gcs_autoland_init_thr = 0.0f;
static rc_switch_state_t gcs_autoland_init_mode = RC_SWITCH_LOW;
static mutex_t safety_mutex;
static volatile bool pending_io_arm = false;
static volatile bool pending_io_disarm = false;
static volatile bool pending_io_safety_off = false;

static bool safety_check_prearm(safety_prearm_error_t *error_out) {
  /* 1. Check physical safety switch (unless bypassed by CBRK_IO_SAFETY) */
  bool bypass_safety = (param_get(PARAM_CBRK_IO_SAFETY) == 22027.0f);
  if (!bypass_safety) {
    px4io_status_t io;
    px4io_get_status(&io);
    if (!io.safety_off) {
      if (error_out != NULL) *error_out = PREARM_ERR_SAFETY_LOCKED;
      return false;
    }
  }

  /* 2. Check IMU ready and healthy */
  mpu6000_health_t health;
  mpu6000_get_health(&health);
  if (!health.is_healthy || mpu6000_get_sample_count() == 0) {
    if (error_out != NULL) *error_out = PREARM_ERR_IMU_NOT_READY;
    return false;
  }

  /* 3. Check RC receiver link */
  rc_input_data_t rc;
  rc_input_get_data(&rc);
  if (!rc.active || rc.status != RC_STATUS_OK || rc.failsafe) {
    if (error_out != NULL) *error_out = PREARM_ERR_RC_LOST;
    return false;
  }

  /* 4. Check throttle stick is down (<= 10%) */
  if (rc.throttle > 0.10f) {
    if (error_out != NULL) *error_out = PREARM_ERR_THROTTLE_HIGH;
    return false;
  }

  /* 5. Check battery voltage */
  if (battery_is_critical()) {
    if (error_out != NULL) *error_out = PREARM_ERR_BATTERY_CRITICAL;
    return false;
  }

  if (error_out != NULL) {
    *error_out = PREARM_OK;
  }
  return true;
}

/*
 * Internal unlocked helper functions (Must be called with safety_mutex held)
 */
static bool safety_arm_internal(safety_prearm_error_t *error_out) {
  if (safety_status.is_armed) {
    if (error_out != NULL) *error_out = PREARM_OK;
    return true;
  }

  safety_prearm_error_t err = PREARM_OK;
  if (!safety_check_prearm(&err)) {
    safety_status.last_prearm_error = err;
    buzzer_play_tune(BUZZER_TUNE_ERROR);
    if (error_out != NULL) *error_out = err;
    return false;
  }

  safety_status.is_armed = true;
  safety_status.state = SAFETY_STATE_ARMED;
  safety_status.last_prearm_error = PREARM_OK;
  arm_start_ms = (uint32_t)(hrt_micros() / 1000ULL);

  /* Queue hardware arm outside safety_mutex to avoid HIGHPRIO priority inversion */
  pending_io_arm = true;

  /* Visual and acoustic feedback */
  buzzer_play_tune(BUZZER_TUNE_ARMED);
  rgbled_set_status(RGBLED_STATUS_ARMED);

  logger_log_event("SYSTEM_ARMED");

  if (error_out != NULL) *error_out = PREARM_OK;
  return true;
}

static void safety_disarm_internal(void) {
  if (!safety_status.is_armed) {
    return;
  }

  safety_status.is_armed = false;
  safety_status.failsafe_autoland = false;
  failsafe_autoland_flag = false;
  gcs_autoland = false;
  gcs_autoland_baseline_valid = false;
  autoland_start_ms = 0;
  rc_recover_start_ms = 0;

  /* Disarm FMU AUX hardware outputs immediately (6ns, zero mutex), queue PX4IO disarm */
  pwm_aux_disarm_all();
  pending_io_disarm = true;

  /* Return to READY or SAFE depending on safety button state */
  if (safety_status.safety_switch_off || (param_get(PARAM_CBRK_IO_SAFETY) == 22027.0f)) {
    safety_status.state = SAFETY_STATE_READY;
  } else {
    safety_status.state = SAFETY_STATE_SAFE;
  }

  /* Visual and acoustic feedback */
  buzzer_play_tune(BUZZER_TUNE_DISARMED);
  rgbled_set_status(RGBLED_STATUS_DISARMED);

  logger_log_event("SYSTEM_DISARMED");
}

void safety_init(void) {
  chMtxObjectInit(&safety_mutex);

  memset(&safety_status, 0, sizeof(safety_status));
  safety_status.state = SAFETY_STATE_SAFE;
  safety_status.is_armed = false;
  safety_status.failsafe_autoland = false;
  failsafe_autoland_flag = false;
  gcs_autoland = false;
  gcs_autoland_baseline_valid = false;
  autoland_start_ms = 0;
  rc_recover_start_ms = 0;
  safety_status.safety_switch_off = false;
  safety_status.last_prearm_error = PREARM_OK;

  prev_safety_off = false;
  prev_arm_switch = RC_SWITCH_LOW;
  arm_start_ms = 0;
}

bool safety_arm(safety_prearm_error_t *error_out) {
  chMtxLock(&safety_mutex);
  bool ret = safety_arm_internal(error_out);
  bool do_arm = pending_io_arm;
  pending_io_arm = false;
  chMtxUnlock(&safety_mutex);
  if (do_arm) {
    px4io_arm();
  }
  return ret;
}

void safety_disarm(void) {
  chMtxLock(&safety_mutex);
  safety_disarm_internal();
  bool do_disarm = pending_io_disarm;
  pending_io_disarm = false;
  chMtxUnlock(&safety_mutex);
  if (do_disarm) {
    px4io_disarm();
  }
}

bool safety_force_arm(void) {
  chMtxLock(&safety_mutex);

  safety_status.is_armed = true;
  safety_status.state = SAFETY_STATE_ARMED;
  safety_status.last_prearm_error = PREARM_OK;
  safety_status.safety_switch_off = true;
  arm_start_ms = (uint32_t)(hrt_micros() / 1000ULL);

  buzzer_play_tune(BUZZER_TUNE_ARMED);
  rgbled_set_status(RGBLED_STATUS_ARMED);
  logger_log_event("SYSTEM_FORCE_ARMED");

  chMtxUnlock(&safety_mutex);

  px4io_force_safety_off();
  px4io_arm();
  return true;
}

void safety_update(void) {
  /*
   * 1. Check physical safety switch state from PX4IO
   */
  px4io_status_t io;
  px4io_get_status(&io);

  /*
   * 2. Check RC receiver and Arm switch (CH5)
   */
  rc_input_data_t rc;
  rc_input_get_data(&rc);

  chMtxLock(&safety_mutex);

  bool bypass_safety = (param_get(PARAM_CBRK_IO_SAFETY) == 22027.0f);
  if (bypass_safety) {
    if (!safety_status.safety_switch_off) {
      safety_status.safety_switch_off = true;
      prev_safety_off = true;
      pending_io_safety_off = true;
      if (!safety_status.is_armed && safety_status.state == SAFETY_STATE_SAFE) {
        safety_status.state = SAFETY_STATE_READY;
      }
    }
  } else if (io.online) {
    bool cur_safety_off = io.safety_off;
    if (cur_safety_off != prev_safety_off) {
      prev_safety_off = cur_safety_off;
      safety_status.safety_switch_off = cur_safety_off;

      if (cur_safety_off) {
        /* Physical safety button was pressed and unlocked */
        if (!safety_status.is_armed) {
          safety_status.state = SAFETY_STATE_READY;
          buzzer_play_tune(BUZZER_TUNE_READY);
          rgbled_set_status(RGBLED_STATUS_DISARMED);
          logger_log_event("SAFETY_SWITCH_UNLOCKED");
        }
      } else {
        /* Physical safety button was pressed and locked */
        if (safety_status.is_armed) {
          safety_disarm_internal();
        }
        safety_status.state = SAFETY_STATE_SAFE;
        logger_log_event("SAFETY_SWITCH_LOCKED");
      }
    }
  }

  /* In-flight failsafe check:
   * - On ground (LANDED): disarm immediately.
   * - Airborne (!LANDED): engage Indoor Failsafe Auto-Land instead of cutting motors mid-air!
   *   Recovers if RC returns cleanly for 400ms; disarms on touchdown or 20s timeout. */
  if (safety_status.is_armed) {
    uint32_t now_ms = (uint32_t)(hrt_micros() / 1000ULL);
    bool rc_lost = (rc.status == RC_STATUS_FAILSAFE || rc.status == RC_STATUS_TIMEOUT);

    if (rc_lost) {
      rc_recover_start_ms = 0;
      gcs_autoland = false;
      gcs_autoland_baseline_valid = false;
      if (!safety_status.failsafe_autoland) {
        if (flight_controller_is_landed()) {
          safety_disarm_internal();
          safety_status.state = SAFETY_STATE_FAILSAFE;
          rgbled_set_status(RGBLED_STATUS_FAILSAFE);
          buzzer_play_tune(BUZZER_TUNE_ERROR);
          logger_log_event("FAILSAFE_RC_LOST_GROUND");
          bool do_disarm = pending_io_disarm;
          pending_io_disarm = false;
          chMtxUnlock(&safety_mutex);
          if (do_disarm) px4io_disarm();
          return;
        } else {
          safety_status.failsafe_autoland = true;
          failsafe_autoland_flag = true;
          autoland_start_ms = now_ms;
          safety_status.state = SAFETY_STATE_FAILSAFE_LAND;
          rgbled_set_status(RGBLED_STATUS_FAILSAFE);
          buzzer_play_tune(BUZZER_TUNE_ERROR);
          logger_log_event("FAILSAFE_INDOOR_AUTOLAND");
        }
      }
    }

    if (safety_status.failsafe_autoland) {
      bool timed_out = ((now_ms - autoland_start_ms) >= AUTOLAND_TIMEOUT_MS);
      if (flight_controller_is_landed() || timed_out) {
        safety_disarm_internal();
        safety_status.state = SAFETY_STATE_FAILSAFE;
        rgbled_set_status(RGBLED_STATUS_FAILSAFE);
        buzzer_play_tune(BUZZER_TUNE_DISARMED);
        logger_log_event(timed_out ? "FAILSAFE_AUTOLAND_TIMEOUT" : "FAILSAFE_AUTOLAND_DISARM");
        bool do_disarm = pending_io_disarm;
        pending_io_disarm = false;
        chMtxUnlock(&safety_mutex);
        if (do_disarm) px4io_disarm();
        return;
      } else if (gcs_autoland && !rc_lost && rc.active && rc.status == RC_STATUS_OK) {
        if (!gcs_autoland_baseline_valid) {
          gcs_autoland_init_thr = rc.throttle;
          gcs_autoland_init_mode = rc.mode_switch;
          gcs_autoland_baseline_valid = true;
        } else {
          bool stick_moved = (fabsf(rc.roll) > 0.15f) ||
                             (fabsf(rc.pitch) > 0.15f) ||
                             (fabsf(rc.yaw) > 0.20f) ||
                             (fabsf(rc.throttle - gcs_autoland_init_thr) > 0.15f) ||
                             (rc.throttle > 0.55f && gcs_autoland_init_thr <= 0.50f) ||
                             (rc.mode_switch != gcs_autoland_init_mode);
          if (stick_moved) {
            safety_status.failsafe_autoland = false;
            failsafe_autoland_flag = false;
            gcs_autoland = false;
            gcs_autoland_baseline_valid = false;
            autoland_start_ms = 0;
            rc_recover_start_ms = 0;
            safety_status.state = SAFETY_STATE_ARMED;
            rgbled_set_status(RGBLED_STATUS_ARMED);
            logger_log_event("GCS_AUTOLAND_RC_OVERRIDE");
          }
        }
      } else if (!gcs_autoland && !rc_lost && rc.active && rc.status == RC_STATUS_OK) {
        if (rc_recover_start_ms == 0U) {
          rc_recover_start_ms = now_ms;
        } else if ((now_ms - rc_recover_start_ms) >= RC_RECOVER_HYST_MS) {
          safety_status.failsafe_autoland = false;
          failsafe_autoland_flag = false;
          rc_recover_start_ms = 0;
          safety_status.state = SAFETY_STATE_ARMED;
          rgbled_set_status(RGBLED_STATUS_ARMED);
          logger_log_event("FAILSAFE_RC_RECOVERED");
        }
      }
    }
  }

  /* Handle pilot arm switch transitions */
  if (rc.active && rc.status == RC_STATUS_OK) {
    rc_switch_state_t cur_arm = rc.arm_switch;
    if (cur_arm != prev_arm_switch) {
      if (cur_arm == RC_SWITCH_HIGH && prev_arm_switch != RC_SWITCH_HIGH) {
        /* Pilot switched ARM ON */
        safety_prearm_error_t err;
        safety_arm_internal(&err);
      } else if (cur_arm != RC_SWITCH_HIGH && prev_arm_switch == RC_SWITCH_HIGH) {
        /* Pilot switched DISARM */
        safety_disarm_internal();
      }
      prev_arm_switch = cur_arm;
    }
  }

  /*
   * 3. Track armed flight time
   */
  if (safety_status.is_armed) {
    uint32_t now_ms = (uint32_t)(hrt_micros() / 1000ULL);
    safety_status.armed_time_ms = now_ms - arm_start_ms;
  } else {
    safety_status.armed_time_ms = 0;
  }

  bool do_safety_off = pending_io_safety_off;
  bool do_arm        = pending_io_arm;
  bool do_disarm     = pending_io_disarm;
  pending_io_safety_off = false;
  pending_io_arm        = false;
  pending_io_disarm     = false;

  chMtxUnlock(&safety_mutex);

  /* Execute blocking PX4IO UART commands strictly outside safety_mutex */
  if (do_safety_off) {
    px4io_force_safety_off();
  }
  if (do_arm) {
    px4io_arm();
  }
  if (do_disarm) {
    px4io_disarm();
  }
}

bool safety_is_armed(void) {
  chMtxLock(&safety_mutex);
  bool armed = safety_status.is_armed;
  chMtxUnlock(&safety_mutex);
  return armed;
}

safety_state_t safety_get_state(void) {
  chMtxLock(&safety_mutex);
  safety_state_t st = safety_status.state;
  chMtxUnlock(&safety_mutex);
  return st;
}

void safety_get_status(safety_status_t *out) {
  if (out != NULL) {
    chMtxLock(&safety_mutex);
    memcpy(out, &safety_status, sizeof(safety_status_t));
    chMtxUnlock(&safety_mutex);
  }
}

void safety_trigger_failsafe(const char *reason) {
  chMtxLock(&safety_mutex);
  if (safety_status.is_armed) {
    safety_disarm_internal();
  }
  safety_status.state = SAFETY_STATE_FAILSAFE;
  rgbled_set_status(RGBLED_STATUS_FAILSAFE);
  buzzer_play_tune(BUZZER_TUNE_ERROR);

  if (reason != NULL) {
    logger_log_event(reason);
  } else {
    logger_log_event("FAILSAFE_TRIGGERED");
  }
  bool do_safety_off = pending_io_safety_off;
  bool do_arm        = pending_io_arm;
  bool do_disarm     = pending_io_disarm;
  pending_io_safety_off = false;
  pending_io_arm        = false;
  pending_io_disarm     = false;

  chMtxUnlock(&safety_mutex);

  /* Execute blocking PX4IO UART commands strictly outside safety_mutex */
  if (do_safety_off) {
    px4io_force_safety_off();
  }
  if (do_arm) {
    px4io_arm();
  }
  if (do_disarm) {
    px4io_disarm();
  }
}

bool safety_check_attitude_crash(float roll_deg, float pitch_deg,
                                 const float rates_deg[3],
                                 bool clipping, uint32_t dt_ms) {
  chMtxLock(&safety_mutex);

  if (!safety_status.is_armed) {
    safety_status.crash_debounce_ms = 0;
    chMtxUnlock(&safety_mutex);
    return false;
  }

  /* Compute total tilt angle from level: cos(theta) = cos(roll) * cos(pitch) */
  float r_rad = roll_deg * (3.14159265f / 180.0f);
  float p_rad = pitch_deg * (3.14159265f / 180.0f);
  float cos_tilt = cosf(r_rad) * cosf(p_rad);
  if (cos_tilt > 1.0f) cos_tilt = 1.0f;
  if (cos_tilt < -1.0f) cos_tilt = -1.0f;
  float tilt_deg = acosf(cos_tilt) * (180.0f / 3.14159265f);

  /* Compute angular rate norm */
  float omega_sq = rates_deg[0] * rates_deg[0] +
                   rates_deg[1] * rates_deg[1] +
                   rates_deg[2] * rates_deg[2];
  float omega_norm = sqrtf(omega_sq);

  /*
   * Aviation Crash Rule (PX4 Commander):
   * 1. Tilt > 60 degrees.
   * 2. Angular rate < 300 deg/s (if spinning rapidly, it's an acrobatic roll or spin).
   * 3. Sensor is not in a saturated/clipping state (avoids false trigger from impact shock).
   */
  bool is_crash_condition = (tilt_deg > CRASH_TILT_MAX_DEG) &&
                            (omega_norm < CRASH_RATE_MAX_DEG_S) &&
                            (!clipping);

  if (is_crash_condition) {
    safety_status.crash_debounce_ms += (uint16_t)dt_ms;
    if (safety_status.crash_debounce_ms >= CRASH_DEBOUNCE_THRESHOLD_MS) {
      safety_status.crash_detected = true;
      safety_disarm_internal();
      safety_status.state = SAFETY_STATE_FAILSAFE;
      rgbled_set_status(RGBLED_STATUS_FAILSAFE);
      buzzer_play_tune(BUZZER_TUNE_ERROR);
      logger_log_event("FAILSAFE_CRASH_TILT");
      chMtxUnlock(&safety_mutex);
      return true;
    }
  } else {
    /* Decay debounce counter back to zero */
    if (safety_status.crash_debounce_ms > dt_ms) {
      safety_status.crash_debounce_ms -= (uint16_t)dt_ms;
    } else {
      safety_status.crash_debounce_ms = 0;
    }
  }

  chMtxUnlock(&safety_mutex);
  return false;
}

const char *safety_get_state_name(safety_state_t state) {
  switch (state) {
    case SAFETY_STATE_INIT:     return "INIT";
    case SAFETY_STATE_SAFE:     return "SAFE";
    case SAFETY_STATE_READY:    return "READY";
    case SAFETY_STATE_ARMED:         return "ARMED";
    case SAFETY_STATE_FAILSAFE:      return "FAILSAFE";
    case SAFETY_STATE_FAILSAFE_LAND: return "FAILSAFE_LAND";
    default:                         return "UNKNOWN";
  }
}

bool safety_is_failsafe_landing(void) {
  return failsafe_autoland_flag;
}

bool safety_request_autoland(void) {
  chMtxLock(&safety_mutex);
  if (!safety_status.is_armed) {
    chMtxUnlock(&safety_mutex);
    return false;
  }

  uint32_t now_ms = (uint32_t)(hrt_micros() / 1000ULL);
  gcs_autoland = true;
  if (!safety_status.failsafe_autoland) {
    gcs_autoland_baseline_valid = false;
    safety_status.failsafe_autoland = true;
    failsafe_autoland_flag = true;
    autoland_start_ms = now_ms;
    rc_recover_start_ms = 0;
    safety_status.state = SAFETY_STATE_FAILSAFE_LAND;
    rgbled_set_status(RGBLED_STATUS_FAILSAFE);
    buzzer_play_tune(BUZZER_TUNE_ERROR);
    logger_log_event("GCS_REQUESTED_AUTOLAND");
  }
  chMtxUnlock(&safety_mutex);
  return true;
}

const char *safety_get_prearm_error_name(safety_prearm_error_t err) {
  switch (err) {
    case PREARM_OK:                   return "OK";
    case PREARM_ERR_SAFETY_LOCKED:    return "SAFETY_SWITCH_LOCKED";
    case PREARM_ERR_IMU_NOT_READY:    return "IMU_NOT_READY";
    case PREARM_ERR_RC_LOST:          return "RC_SIGNAL_LOST";
    case PREARM_ERR_THROTTLE_HIGH:    return "THROTTLE_NOT_DOWN";
    case PREARM_ERR_BATTERY_CRITICAL: return "BATTERY_CRITICAL";
    case PREARM_ERR_SENSOR_FAULT:     return "SENSOR_FAULT";
    default:                          return "UNKNOWN_ERROR";
  }
}

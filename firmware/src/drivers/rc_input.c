/**
 * @file    rc_input.c
 * @brief   RC Input (Receiver & Pilot Commands) Processing Implementation.
 */

#include "rc_input.h"
#include "crsf.h"
#include "px4io.h"
#include "param_mgr.h"
#include <string.h>

static mutex_t          rc_mutex;
static rc_input_data_t  rc_data;
static uint32_t         prev_frame_count = 0;
static uint32_t         last_new_frame_ms = 0;
static bool             frame_timer_init = false;

static float normalize_stick(uint16_t pwm, uint16_t deadband) {
  if (pwm < RC_PWM_MIN) pwm = RC_PWM_MIN;
  if (pwm > RC_PWM_MAX) pwm = RC_PWM_MAX;

  int32_t diff = (int32_t)pwm - (int32_t)RC_PWM_MID;
  int32_t db = (int32_t)deadband;
  if (db >= 500) return 0.0f; /* Guard against divide by zero */

  if (diff > db) {
    float norm = (float)(diff - db) / (float)(500 - db);
    return (norm > 1.0f) ? 1.0f : norm;
  } else if (diff < -db) {
    float norm = (float)(diff + db) / (float)(500 - db);
    return (norm < -1.0f) ? -1.0f : norm;
  }
  return 0.0f;
}

static float normalize_throttle(uint16_t pwm, uint16_t deadband) {
  uint16_t min_active = RC_PWM_MIN + deadband;
  if (pwm <= min_active) {
    return 0.0f;
  }
  if (pwm >= RC_PWM_MAX) {
    return 1.0f;
  }
  float norm = (float)(pwm - min_active) / (float)(RC_PWM_MAX - min_active);
  return (norm > 1.0f) ? 1.0f : ((norm < 0.0f) ? 0.0f : norm);
}

static rc_switch_state_t decode_switch(uint16_t pwm) {
  if (pwm < RC_SWITCH_LOW_THRESH) {
    return RC_SWITCH_LOW;
  } else if (pwm > RC_SWITCH_HIGH_THRESH) {
    return RC_SWITCH_HIGH;
  }
  return RC_SWITCH_MID;
}

void rc_input_init(void) {
  chMtxObjectInit(&rc_mutex);
  memset(&rc_data, 0, sizeof(rc_data));
  rc_data.status = RC_STATUS_DISCONNECTED;
  prev_frame_count = 0;
  last_new_frame_ms = 0;
  frame_timer_init = false;
  crsf_init();
}

static void rc_apply_failsafe_zero(void) {
  rc_data.active      = false;
  rc_data.failsafe    = true;
  rc_data.roll        = 0.0f;
  rc_data.pitch       = 0.0f;
  rc_data.yaw         = 0.0f;
  rc_data.throttle    = 0.0f;
  rc_data.arm_switch  = RC_SWITCH_LOW;
  rc_data.mode_switch = RC_SWITCH_LOW;
  rc_data.aux3_switch = RC_SWITCH_LOW;
  rc_data.aux4_switch = RC_SWITCH_LOW;
}

static void rc_decode_valid_channels(uint8_t count, const uint16_t *pwm) {
  rc_data.status   = RC_STATUS_OK;
  rc_data.active   = true;
  rc_data.failsafe = false;

  float db_param = param_get(PARAM_RC_DEADBAND);
  uint16_t stick_db = (db_param >= 0.0f && db_param <= 0.25f)
                          ? (uint16_t)(db_param * 500.0f + 0.5f)
                          : RC_STICK_DEADBAND_US;

  rc_data.roll     = normalize_stick(pwm[RC_CHAN_ROLL], stick_db);
  rc_data.pitch    = normalize_stick(pwm[RC_CHAN_PITCH], stick_db);
  rc_data.throttle = normalize_throttle(pwm[RC_CHAN_THROTTLE], RC_THROTTLE_DEADBAND_US);
  rc_data.yaw      = normalize_stick(pwm[RC_CHAN_YAW], stick_db);

  uint8_t arm_ch  = (uint8_t)param_get(PARAM_RC_MAP_ARM_SW);
  uint8_t mode_ch = (uint8_t)param_get(PARAM_RC_MAP_MODE_SW);
  uint8_t rtl_ch  = (uint8_t)param_get(PARAM_RC_MAP_RTL_SW);
  uint8_t kill_ch = (uint8_t)param_get(PARAM_RC_MAP_KILL_SW);

  rc_data.arm_switch  = (arm_ch  >= 1 && arm_ch  <= count) ? decode_switch(pwm[arm_ch  - 1]) : RC_SWITCH_LOW;
  rc_data.mode_switch = (mode_ch >= 1 && mode_ch <= count) ? decode_switch(pwm[mode_ch - 1]) : RC_SWITCH_LOW;
  rc_data.aux3_switch = (rtl_ch  >= 1 && rtl_ch  <= count) ? decode_switch(pwm[rtl_ch  - 1]) : RC_SWITCH_LOW;
  rc_data.aux4_switch = (kill_ch >= 1 && kill_ch <= count) ? decode_switch(pwm[kill_ch - 1]) : RC_SWITCH_LOW;
}

void rc_input_update(void) {
  crsf_poll();
  crsf_state_t crsf;
  crsf_get_state(&crsf);

  px4io_status_t io;
  px4io_get_status(&io);

  uint32_t now_ms = (uint32_t)TIME_I2MS(chVTGetSystemTime());

  chMtxLock(&rc_mutex);

  if (crsf.link_up && crsf.frame_count > 0U) {
    rc_data.channel_count    = crsf.channel_count;
    rc_data.protocol         = 6U; /* CRSF / ELRS */
    rc_data.rssi             = (uint16_t)(((uint32_t)crsf.link_quality * 255U) / 100U);
    rc_data.frame_count      = crsf.frame_count;
    rc_data.lost_frame_count = crsf.crc_error_count;
    rc_data.last_frame_ms    = crsf.last_frame_ms;
    memcpy(rc_data.raw_pwm, crsf.pwm, sizeof(rc_data.raw_pwm));

    bool stale_timeout = ((uint32_t)(now_ms - crsf.last_frame_ms) > RC_TIMEOUT_MS);
    if (stale_timeout) {
      rc_data.status = RC_STATUS_TIMEOUT;
      rc_apply_failsafe_zero();
    } else {
      rc_decode_valid_channels(crsf.channel_count, crsf.pwm);
    }
  } else if (io.online && io.rc_ok && io.rc_count >= 4) {
    rc_data.channel_count    = io.rc_count;
    rc_data.protocol         = io.rc_protocol;
    rc_data.rssi             = io.rc_rssi;
    rc_data.frame_count      = io.rc_frame_count;
    rc_data.lost_frame_count = io.rc_lost_frame_count;
    rc_data.last_frame_ms    = now_ms; /* Valid RC signal confirmed by PX4IO hardware */

    if (!frame_timer_init || io.rc_frame_count != prev_frame_count) {
      prev_frame_count = io.rc_frame_count;
      last_new_frame_ms = now_ms;
      frame_timer_init = true;
    }

    bool stale_timeout = ((uint32_t)(now_ms - last_new_frame_ms) > 500U);

    memcpy(rc_data.raw_pwm, io.rc_pwm, sizeof(rc_data.raw_pwm));

    /* Check receiver failsafe flag or frozen frame counter (prioritize explicit FAILSAFE over TIMEOUT) */
    if (io.rc_failsafe || stale_timeout) {
      rc_data.status = io.rc_failsafe ? RC_STATUS_FAILSAFE : RC_STATUS_TIMEOUT;
      rc_apply_failsafe_zero();
    } else {
      rc_decode_valid_channels(io.rc_count, io.rc_pwm);
    }
  } else {
    /* No receiver or IO coprocessor offline */
    if (io.online && io.rc_failsafe) {
      rc_data.status = RC_STATUS_FAILSAFE;
    } else {
      rc_data.status = (rc_data.frame_count > 0 || rc_data.last_frame_ms > 0) ? RC_STATUS_TIMEOUT : RC_STATUS_DISCONNECTED;
    }
    rc_apply_failsafe_zero();
  }

  chMtxUnlock(&rc_mutex);
}

void rc_input_get_data(rc_input_data_t *out) {
  if (out != NULL) {
    chMtxLock(&rc_mutex);
    memcpy(out, &rc_data, sizeof(rc_input_data_t));
    chMtxUnlock(&rc_mutex);
  }
}

bool rc_input_is_active(void) {
  chMtxLock(&rc_mutex);
  bool act = rc_data.active && (rc_data.status == RC_STATUS_OK);
  chMtxUnlock(&rc_mutex);
  return act;
}

bool rc_input_is_armed(void) {
  chMtxLock(&rc_mutex);
  bool arm = rc_data.active && (rc_data.status == RC_STATUS_OK) && (rc_data.arm_switch == RC_SWITCH_HIGH);
  chMtxUnlock(&rc_mutex);
  return arm;
}

const char *rc_input_get_protocol_name(uint8_t protocol) {
  switch (protocol) {
    case 1:  return "PPM";
    case 2:  return "DSM";
    case 3:
    case 33: return "SBUS";
    case 4:  return "ST24";
    case 5:  return "SUMD";
    case 6:  return "CRSF";
    default: return "RC";
  }
}

const char *rc_input_get_status_name(rc_status_t status) {
  switch (status) {
    case RC_STATUS_OK:           return "OK";
    case RC_STATUS_FAILSAFE:     return "FAILSAFE";
    case RC_STATUS_TIMEOUT:      return "TIMEOUT";
    case RC_STATUS_DISCONNECTED:
    default:                     return "NO_SIGNAL";
  }
}

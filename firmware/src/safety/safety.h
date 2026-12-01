/**
 * @file    safety.h
 * @brief   Flight Safety Supervisor & Arming State Machine for Pixhawk 2.4.8.
 *          Layer 5 (System Supervisor / Commander Subsystem).
 *          Integrates physical safety switch (PX4IO PB5/PB13 via USART6),
 *          RC Arm switch (CH5), pre-arm health checks (IMU, RC, Battery, Throttle),
 *          and synchronizes actuator disarm, Buzzer tones, and RGB LED statuses.
 */

#ifndef SAFETY_H
#define SAFETY_H

#include "ch.h"
#include "hal.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  SAFETY_STATE_INIT = 0,
  SAFETY_STATE_SAFE,        /* Safety switch engaged (locked). Outputs disabled. */
  SAFETY_STATE_READY,       /* Safety switch disengaged (unlocked). Ready to arm. */
  SAFETY_STATE_ARMED,        /* Motors armed and live! */
  SAFETY_STATE_FAILSAFE,     /* Failsafe triggered. Motors disarmed. */
  SAFETY_STATE_FAILSAFE_LAND /* Indoor Failsafe Auto-Land active (motors still armed) */
} safety_state_t;

typedef enum {
  PREARM_OK = 0,
  PREARM_ERR_SAFETY_LOCKED,    /* Physical safety switch is engaged */
  PREARM_ERR_IMU_NOT_READY,    /* MPU-6000 offline, not calibrated, or degraded */
  PREARM_ERR_RC_LOST,          /* No RC receiver signal or failsafe active */
  PREARM_ERR_THROTTLE_HIGH,    /* Throttle stick is above zero (> 10%) */
  PREARM_ERR_BATTERY_CRITICAL, /* Battery voltage critically low */
  PREARM_ERR_SENSOR_FAULT      /* Hardware sensor health check failed */
} safety_prearm_error_t;

typedef struct {
  safety_state_t        state;
  bool                  is_armed;
  bool                  safety_switch_off;
  safety_prearm_error_t last_prearm_error;
  uint32_t              armed_time_ms;
  uint32_t              total_flight_time_s;
  uint16_t              crash_debounce_ms;   /**< In-flight crash tilt debounce counter (ms) */
  bool                  crash_detected;      /**< True if flip-over/crash condition triggered */
  bool                  failsafe_autoland;   /**< True when Indoor Failsafe Auto-Land is active */
} safety_status_t;

void safety_init(void);
void safety_update(void);
bool safety_is_armed(void);
bool safety_is_failsafe_landing(void);
safety_state_t safety_get_state(void);
void safety_get_status(safety_status_t *out);
bool safety_arm(safety_prearm_error_t *error_out);
void safety_disarm(void);
bool safety_force_arm(void);
void safety_trigger_failsafe(const char *reason);
bool safety_request_autoland(void);

/**
 * @brief High-rate dynamic crash & flip-over detection (called in FastSensorThread @ 1000Hz).
 * @param roll_deg Current estimated Roll angle in degrees.
 * @param pitch_deg Current estimated Pitch angle in degrees.
 * @param rates_deg Current angular rates [p, q, r] in deg/s.
 * @param clipping True if sensor clipping / shock anomaly is currently active.
 * @param dt_ms Sampling period in milliseconds (typically 1 for 1000Hz).
 * @return true if crash was detected and failsafe disarm was triggered.
 */
bool safety_check_attitude_crash(float roll_deg, float pitch_deg,
                                 const float rates_deg[3],
                                 bool clipping, uint32_t dt_ms);

const char *safety_get_state_name(safety_state_t state);
const char *safety_get_prearm_error_name(safety_prearm_error_t err);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_H */

/**
 * @file    land_detector.c
 * @brief   3-State Multicopter Land Detector (@ 50Hz) with Ground-Effect Rejection.
 */

#include "land_detector.h"
#include <math.h>
#include <string.h>

#define LD_MAYBE_LANDED_TIME_S   0.25f
#define LD_LANDED_TIME_S         0.80f
#define LD_TAKEOFF_THRUST_TIME_S 0.15f
#define LD_MAX_VZ_MS             0.25f
#define LD_MAX_AZ_MS2            1.20f
#define LD_MAX_RATE_DPS          15.0f

void land_detector_init(land_detector_t *ld) {
  if (ld == NULL) return;
  memset(ld, 0, sizeof(*ld));
  ld->state = LAND_STATE_LANDED;
  ld->ground_contact = true;
}

void land_detector_reset(land_detector_t *ld) {
  land_detector_init(ld);
}

void land_detector_update(land_detector_t *ld,
                          bool armed,
                          float thrust,
                          float hover_thrust,
                          float vz_ms,
                          float az_earth_ms2,
                          float roll_rate_dps,
                          float pitch_rate_dps,
                          bool alt_airborne,
                          float dt) {
  if (ld == NULL) return;
  if (dt < 1e-4f || dt > 0.5f) dt = 0.02f;

  if (!armed) {
    ld->state = LAND_STATE_LANDED;
    ld->land_timer_s = 0.0f;
    ld->takeoff_timer_s = 0.0f;
    ld->ground_contact = true;
    return;
  }

  if (hover_thrust < 0.15f) hover_thrust = 0.45f;
  if (hover_thrust > 0.80f) hover_thrust = 0.80f;

  float low_thrust_thresh = hover_thrust * 0.45f;
  if (low_thrust_thresh < 0.20f) low_thrust_thresh = 0.20f;

  float takeoff_thrust_thresh = hover_thrust * 0.75f;
  if (takeoff_thrust_thresh < 0.30f) takeoff_thrust_thresh = 0.30f;

  if (ld->state == LAND_STATE_LANDED) {
    ld->land_timer_s = 0.0f;
    ld->ground_contact = true;

    bool high_thrust = (thrust > takeoff_thrust_thresh);
    if (high_thrust) {
      ld->takeoff_timer_s += dt;
    } else {
      ld->takeoff_timer_s = 0.0f;
    }

    if ((alt_airborne && thrust > low_thrust_thresh) ||
        (thrust > hover_thrust * 0.60f && vz_ms > 0.30f) ||
        (ld->takeoff_timer_s >= LD_TAKEOFF_THRUST_TIME_S)) {
      ld->state = LAND_STATE_FLYING;
      ld->ground_contact = false;
      ld->takeoff_timer_s = 0.0f;
    }
    return;
  }

  /* Currently FLYING or MAYBE_LANDED: check 4 simultaneous landing criteria */
  bool low_thrust = (thrust <= low_thrust_thresh);
  bool low_vz     = (fabsf(vz_ms) < LD_MAX_VZ_MS);
  bool low_az     = (fabsf(az_earth_ms2) < LD_MAX_AZ_MS2);
  bool low_rates  = (fabsf(roll_rate_dps) < LD_MAX_RATE_DPS) &&
                    (fabsf(pitch_rate_dps) < LD_MAX_RATE_DPS);

  if (low_thrust && low_vz && low_az && low_rates) {
    ld->land_timer_s += dt;
    if (ld->land_timer_s >= LD_LANDED_TIME_S) {
      ld->state = LAND_STATE_LANDED;
      ld->ground_contact = true;
    } else if (ld->land_timer_s >= LD_MAYBE_LANDED_TIME_S) {
      ld->state = LAND_STATE_MAYBE_LANDED;
      ld->ground_contact = true;
    }
  } else {
    ld->land_timer_s = 0.0f;
    ld->state = LAND_STATE_FLYING;
    ld->ground_contact = false;
  }
}

bool land_detector_is_landed(const land_detector_t *ld) {
  return (ld == NULL) || (ld->state == LAND_STATE_LANDED);
}

bool land_detector_is_maybe_landed(const land_detector_t *ld) {
  return (ld != NULL) && (ld->state == LAND_STATE_MAYBE_LANDED);
}

bool land_detector_is_flying(const land_detector_t *ld) {
  return (ld != NULL) && (ld->state == LAND_STATE_FLYING);
}

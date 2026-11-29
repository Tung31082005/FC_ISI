/**
 * @file    land_detector.h
 * @brief   3-State Multicopter Land Detector (@ 50Hz) with Ground-Effect Rejection.
 * @details Pure C99, zero-heap module compatible with both STM32F427 and Host-SIL.
 *          Cross-referenced with PX4 MulticopterLandDetector:
 *            - LAND_STATE_LANDED       (confirmed stationary on ground >= 0.80s)
 *            - LAND_STATE_MAYBE_LANDED (ground contact suspected >= 0.25s; bleed integrator)
 *            - LAND_STATE_FLYING       (airborne)
 */

#ifndef LAND_DETECTOR_H
#define LAND_DETECTOR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  LAND_STATE_LANDED = 0,
  LAND_STATE_MAYBE_LANDED = 1,
  LAND_STATE_FLYING = 2
} land_state_t;

typedef struct {
  land_state_t state;
  float        land_timer_s;
  float        takeoff_timer_s;
  bool         ground_contact;
} land_detector_t;

void land_detector_init(land_detector_t *ld);
void land_detector_reset(land_detector_t *ld);

/**
 * @brief Update Land Detector @ 50Hz.
 * @param[in,out] ld               Land detector instance.
 * @param[in]     armed            True if motors are armed.
 * @param[in]     thrust           Commanded collective thrust [0.0, 1.0].
 * @param[in]     hover_thrust     Estimated hover thrust [0.15, 0.80].
 * @param[in]     vz_ms            Vertical velocity in NED/up-positive [m/s] (magnitude checked).
 * @param[in]     az_earth_ms2     Gravity-compensated vertical acceleration [m/s^2].
 * @param[in]     roll_rate_dps    Body roll rate [deg/s].
 * @param[in]     pitch_rate_dps   Body pitch rate [deg/s].
 * @param[in]     alt_airborne     True if altitude_control_is_airborne() (in ALT_HOLD/AutoLand).
 * @param[in]     dt               Loop period [s] (typically 0.02s).
 */
void land_detector_update(land_detector_t *ld,
                          bool armed,
                          float thrust,
                          float hover_thrust,
                          float vz_ms,
                          float az_earth_ms2,
                          float roll_rate_dps,
                          float pitch_rate_dps,
                          bool alt_airborne,
                          float dt);

bool land_detector_is_landed(const land_detector_t *ld);
bool land_detector_is_maybe_landed(const land_detector_t *ld);
bool land_detector_is_flying(const land_detector_t *ld);

#ifdef __cplusplus
}
#endif

#endif /* LAND_DETECTOR_H */

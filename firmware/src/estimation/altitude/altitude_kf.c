/**
 * @file    altitude_kf.c
 * @brief   Implementation of 3-State Complementary Inertial Altitude Filter.
 * @details Implements 3rd-order Butterworth pole-placement complementary filtering
 *          with hardware FPU single-precision optimization and lock-free Seqlock.
 */

#include "altitude_kf.h"
#include "filter_median.h"
#include "filter_pt1.h"
#include <math.h>

#if defined(STM32F427xx) || defined(STM32F4)
#include "ch.h"
#include "hal.h"
#endif

#define GRAVITY_MSS_F 9.80665f

/* Internal State Variables */
static struct {
  float z;                  /* Position in NED frame (m, positive DOWN) */
  float vz;                 /* Velocity in NED frame (m/s, positive DOWN) */
  float a_bias;             /* Z-accelerometer bias estimate (m/s^2) */
  float home_alt;           /* Baro reference altitude at home (m) */
  bool  home_set;           /* True if home datum is locked */

  /* Gains derived from omega_0 */
  float k1;                 /* 3 * omega_0 */
  float k2;                 /* 3 * omega_0^2 */
  float k3;                 /* omega_0^3 */

  /* Parameters */
  float baro_gate_m;        /* Innovation outlier rejection threshold */
  float deadzone_ge_m;      /* One-sided ground effect deadzone clamp */
  float bias_limit_mss;     /* Symmetrical bias clamp */

  /* Diagnostics */
  float last_az_n;          /* Last Earth vertical acceleration */
  float last_innov;         /* Last innovation residual */
  bool  ground_effect_active;
  uint32_t update_count;
  uint32_t last_time_us;

  /* Lock-free Atomic Seqlock sequence counter */
  volatile uint32_t seqlock;

  /* Pending corrections from 50Hz Baro to be consumed atomically by 1000Hz IMU */
  volatile float corr_z_pending;
  volatile float corr_vz_pending;
} alt_est;

/* PX4-style Ultrasonic Sonar Pre-Filter (5-tap Median + 2.5 Hz PT1 Low-Pass) */
static filter_median5_t sonar_median;
static filter_pt1_t     sonar_pt1;
static bool             sonar_filt_init = false;

/* Memory barrier helper for Cortex-M4 */
static inline void alt_dmb(void) {
#if defined(__ARMCC_VERSION) || defined(__GNUC__)
  __asm volatile ("dmb 0xF" ::: "memory");
#endif
}

void altitude_kf_init(const altitude_config_t *config) {
  float w0 = 1.5f;
  alt_est.baro_gate_m = 4.0f;
  alt_est.deadzone_ge_m = 0.30f;
  alt_est.bias_limit_mss = 2.0f;

  if (config != NULL) {
    if (config->omega_0 > 0.1f && config->omega_0 < 10.0f) {
      w0 = config->omega_0;
    }
    if (config->baro_gate_m > 0.5f) {
      alt_est.baro_gate_m = config->baro_gate_m;
    }
    if (config->deadzone_ge_m > 0.0f) {
      alt_est.deadzone_ge_m = config->deadzone_ge_m;
    }
    if (config->bias_limit_mss > 0.1f) {
      alt_est.bias_limit_mss = config->bias_limit_mss;
    }
  }

  /* 3rd-order Butterworth pole placement: (s + w0)^3 = s^3 + 3*w0*s^2 + 3*w0^2*s + w0^3 */
  alt_est.k1 = 3.0f * w0;
  alt_est.k2 = 3.0f * (w0 * w0);
  alt_est.k3 = w0 * w0 * w0;

  altitude_kf_reset();
}

void altitude_kf_reset(void) {
  alt_est.seqlock++;
  alt_dmb();

  alt_est.z = 0.0f;
  alt_est.vz = 0.0f;
  alt_est.a_bias = 0.0f;
  alt_est.home_alt = 0.0f;
  alt_est.home_set = false;
  alt_est.last_az_n = 0.0f;
  alt_est.last_innov = 0.0f;
  alt_est.ground_effect_active = false;
  alt_est.corr_z_pending = 0.0f;
  alt_est.corr_vz_pending = 0.0f;
  alt_est.update_count = 0;
  alt_est.last_time_us = 0;

  filter_median5_init(&sonar_median);
  filter_pt1_init(&sonar_pt1, 2.5f, 16.7f);
  sonar_filt_init = false;

  alt_dmb();
  alt_est.seqlock++;
}

void altitude_kf_set_home(float home_alt_m) {
  alt_est.seqlock++;
  alt_dmb();

  alt_est.home_alt = home_alt_m;
  alt_est.home_set = true;
  alt_est.z = 0.0f;
  alt_est.vz = 0.0f;
  alt_est.a_bias = 0.0f;
  alt_est.corr_z_pending = 0.0f;
  alt_est.corr_vz_pending = 0.0f;

  alt_dmb();
  alt_est.seqlock++;
}

void altitude_kf_predict_imu(float ax, float ay, float az,
                             const quaternion_t *q,
                             float dt) {
  if (q == NULL || dt <= 0.0f || dt > 0.05f) {
    return;
  }

  /*
   * 1. Gravity Removal in Earth NED Frame:
   * Third row of Body-to-NED Direction Cosine Matrix (DCM R):
   *   R_31 = 2 * (q1*q3 - q0*q2)
   *   R_32 = 2 * (q2*q3 + q0*q1)
   *   R_33 = 1 - 2 * (q1^2 + q2^2)
   * Specific force projected onto Earth Down axis:
   *   a_z,n = R_31*ax + R_32*ay + R_33*az + g
   */
  float q0 = q->q0, q1 = q->q1, q2 = q->q2, q3 = q->q3;
  float r31 = 2.0f * (q1 * q3 - q0 * q2);
  float r32 = 2.0f * (q2 * q3 + q0 * q1);
  float r33 = 1.0f - 2.0f * (q1 * q1 + q2 * q2);

  float az_n = (r31 * ax + r32 * ay + r33 * az) + GRAVITY_MSS_F;

  /* Begin Seqlock write transaction */
  alt_est.seqlock++;
  alt_dmb();

  alt_est.last_az_n = az_n;

  /* 2. Acceleration corrected by learned sensor bias */
  float a_corr = az_n - alt_est.a_bias;

  if (!alt_est.home_set) {
    /* Hold zero until first valid altitude reference (sonar/baro) arrives */
    alt_est.z  = 0.0f;
    alt_est.vz = 0.0f;
  } else {
    /* 3. 2nd-order Taylor series kinematic propagation */
    alt_est.z  += alt_est.vz * dt + 0.5f * a_corr * (dt * dt);
    alt_est.vz += a_corr * dt;

    /* 4. Single-Writer: Consume pending corrections atomically in 1000Hz thread */
    if (alt_est.corr_z_pending != 0.0f || alt_est.corr_vz_pending != 0.0f) {
      alt_est.z  += alt_est.corr_z_pending;
      alt_est.vz += alt_est.corr_vz_pending;
      alt_est.corr_z_pending = 0.0f;
      alt_est.corr_vz_pending = 0.0f;
    }
  }

  alt_est.update_count++;

  /* End Seqlock write transaction */
  alt_dmb();
  alt_est.seqlock++;
}

void altitude_kf_update_baro(float baro_alt_m, float dt, bool in_ground_effect) {
  if (dt <= 0.0f || dt > 0.5f) {
    return;
  }

  if (!alt_est.home_set) {
    altitude_kf_set_home(baro_alt_m);
    return;
  }

  /* In aviation NED, positive Z is down.
   * height h = baro - home => z_meas = -h = -(baro - home) */
  float z_meas = -(baro_alt_m - alt_est.home_alt);
  float innov = z_meas - alt_est.z;

  /* 1. Baro Glitch Rejection Gate */
  if (fabsf(innov) > alt_est.baro_gate_m) {
    return;
  }

  /*
   * 2. One-Sided Ground Effect Deadzone
   * During landing near the ground, rotor wash causes dynamic overpressure,
   * making the baro register lower altitude (z_meas becomes more positive).
   * This pulls the estimated altitude DOWN (innov > 0).
   * When in landing descent, we freeze positive innovation from baro.
   */
  float corr_innov = innov;
  if (in_ground_effect && corr_innov > 0.0f) {
    corr_innov = 0.0f;
    alt_est.ground_effect_active = true;
  } else {
    alt_est.ground_effect_active = false;
  }

  /* Begin Seqlock write transaction */
  alt_est.seqlock++;
  alt_dmb();

  alt_est.last_innov = innov;

  /* 3. Discrete Complementary Correction queued for 1000Hz Single-Writer */
  alt_est.corr_z_pending  += (alt_est.k1 * dt) * corr_innov;
  alt_est.corr_vz_pending += (alt_est.k2 * dt) * corr_innov;
  alt_est.a_bias          -= (alt_est.k3 * dt) * corr_innov;

  /* 4. Symmetrical bias clamp */
  if (alt_est.a_bias > alt_est.bias_limit_mss) {
    alt_est.a_bias = alt_est.bias_limit_mss;
  } else if (alt_est.a_bias < -alt_est.bias_limit_mss) {
    alt_est.a_bias = -alt_est.bias_limit_mss;
  }

  /* End Seqlock write transaction */
  alt_dmb();
  alt_est.seqlock++;
}

void altitude_kf_update_sonar(float sonar_height_m, float dt) {
  if (!isfinite(sonar_height_m) || sonar_height_m <= 0.0f || sonar_height_m > 5.5f ||
      dt <= 0.005f || dt > 0.30f) {
    return;
  }

  float dt_eff = (dt > 0.10f) ? 0.10f : dt;

  /* Stage 1 & 2: 5-sample Median spike rejection + 2.5 Hz PT1 low-pass filter */
  if (!sonar_filt_init) {
    filter_median5_init(&sonar_median);
    filter_pt1_init(&sonar_pt1, 2.5f, 1.0f / dt_eff);
    filter_pt1_reset(&sonar_pt1, sonar_height_m);
    sonar_filt_init = true;
  }
  float h_med = filter_median5_apply(&sonar_median, sonar_height_m);
  filter_pt1_update_cutoff(&sonar_pt1, 2.5f, dt_eff);
  float h_filt = filter_pt1_apply(&sonar_pt1, h_med);

  if (!alt_est.home_set) {
#if defined(STM32F427xx) || defined(STM32F4)
    chSysLock();
#endif
    alt_est.seqlock++;
    alt_dmb();
    alt_est.home_alt = 0.0f;
    alt_est.home_set = true;
    alt_est.z = -h_filt;
    alt_est.vz = 0.0f;
    alt_est.a_bias = 0.0f;
    alt_est.corr_z_pending = 0.0f;
    alt_est.corr_vz_pending = 0.0f;
    alt_dmb();
    alt_est.seqlock++;
#if defined(STM32F427xx) || defined(STM32F4)
    chSysUnlock();
#endif
    return;
  }

  float z_meas = -h_filt;
  float innov = z_meas - alt_est.z;

  /* Tight 0.60m ultrasonic multipath gate with 8-sample re-snap */
  static uint8_t sonar_reject_streak = 0U;
  if (fabsf(innov) > 0.60f) {
    if (++sonar_reject_streak >= 8U) {
      sonar_reject_streak = 0U;
      filter_pt1_reset(&sonar_pt1, sonar_height_m);
#if defined(STM32F427xx) || defined(STM32F4)
      chSysLock();
#endif
      alt_est.seqlock++;
      alt_dmb();
      alt_est.z = z_meas;
      alt_est.vz = 0.0f;
      alt_est.corr_z_pending = 0.0f;
      alt_est.corr_vz_pending = 0.0f;
      alt_dmb();
      alt_est.seqlock++;
#if defined(STM32F427xx) || defined(STM32F4)
      chSysUnlock();
#endif
    }
    return;
  }
  sonar_reject_streak = 0U;

  /* Damped sonar complementary gains (w0 = 1.6 rad/s -> k1=4.8, k2=7.68, k3=4.096) */
  const float k1_s = 4.80f;
  const float k2_s = 7.68f;
  const float k3_s = 4.096f;

#if defined(STM32F427xx) || defined(STM32F4)
  chSysLock();
#endif
  alt_est.seqlock++;
  alt_dmb();

  alt_est.last_innov = innov;
  alt_est.ground_effect_active = false;
  alt_est.corr_z_pending  += (k1_s * dt_eff) * innov;
  alt_est.corr_vz_pending += (k2_s * dt_eff) * innov;
  alt_est.a_bias          -= (k3_s * dt_eff) * innov;

  if (alt_est.a_bias > alt_est.bias_limit_mss) {
    alt_est.a_bias = alt_est.bias_limit_mss;
  } else if (alt_est.a_bias < -alt_est.bias_limit_mss) {
    alt_est.a_bias = -alt_est.bias_limit_mss;
  }

  alt_dmb();
  alt_est.seqlock++;
#if defined(STM32F427xx) || defined(STM32F4)
  chSysUnlock();
#endif
}

bool altitude_kf_get_state(altitude_state_t *out) {
  if (out == NULL) {
    return false;
  }

  uint32_t seq1, seq2;
  uint8_t retries = 0;

  do {
    seq1 = alt_est.seqlock;
    alt_dmb();

    out->z             = alt_est.z;
    out->height_m      = -alt_est.z;
    out->vz            = alt_est.vz;
    out->climb_rate_ms = -alt_est.vz;
    out->accel_z_ned   = alt_est.last_az_n;
    out->accel_bias    = alt_est.a_bias;
    out->baro_innov    = alt_est.last_innov;
    out->timestamp_us  = alt_est.last_time_us;
    out->update_count  = alt_est.update_count;
    out->home_set      = alt_est.home_set;
    out->ground_effect = alt_est.ground_effect_active;

    alt_dmb();
    seq2 = alt_est.seqlock;
    retries++;
  } while ((seq1 != seq2 || (seq1 & 1U) != 0U) && retries < 3);

  if (retries >= 3 && (seq1 != seq2 || (seq1 & 1U) != 0U)) {
    out->healthy = false;
    return false;
  }

  out->healthy = (!isnan(out->z) && !isinf(out->z) &&
                  !isnan(out->vz) && !isinf(out->vz));
  return out->healthy;
}

void altitude_kf_track_ground(float baro_alt_m, float dt) {
  if (!alt_est.home_set || dt <= 0.0f || dt > 0.5f) {
    return;
  }
  float alpha = dt / (2.0f + dt);
  alt_est.home_alt += alpha * (baro_alt_m - alt_est.home_alt);
}

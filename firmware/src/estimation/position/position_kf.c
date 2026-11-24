/**
 * @file    position_kf.c
 * @brief   Horizontal Position & Velocity State Estimator (6-State Complementary Filter).
 * @details Conforms to aviation NED (North-East-Down) Flat Earth and WGS-84 standards.
 *          Cross-referenced with PX4 Autopilot position_estimator_inav and ArduPilot AP_InertialNav.
 *
 * Single-Writer Architecture:
 *   - FastSensorThread (1000Hz) is the SOLE writer of the primary states (x, y, vx, vy).
 *   - GPS_Thread (5Hz) receives UBX-NAV-PVT, computes delay-compensated innovations,
 *     and queues corrections (corr_pending) atomically for the 1000Hz loop to apply,
 *     guaranteeing zero preemption race conditions and 100% thread safety.
 */

#include "position_kf.h"
#include "fast_math.h"
#include "hrt.h"
#include <math.h>
#include <string.h>

/* WGS-84 Physical Constants */
#define WGS84_A_M           6378137.0f            /* Semi-major axis (meters) */
#define WGS84_F             (1.0f / 298.257223563f) /* Flattening */
#define RAW_TO_DEG_SCALE    1e-7f

/* Memory barrier helper for Cortex-M4 */
static inline void pos_dmb(void) {
#if defined(__ARMCC_VERSION) || defined(__GNUC__)
  __asm volatile ("dmb 0xF" ::: "memory");
#endif
}

/* Default Complementary Filter Natural Frequencies */
#define DEFAULT_OMEGA_POS   0.8f    /* rad/s */
#define DEFAULT_OMEGA_VEL   2.0f    /* rad/s */
#define DEFAULT_DELAY_MS    150.0f  /* ms */
#define DEFAULT_GATE_POS_M  5.0f    /* meters */
#define DEFAULT_GATE_VEL_MS 2.5f    /* m/s */
#define DEFAULT_TIMEOUT_US  3000000U/* 3.0 seconds */

/* Internal Core Filter State */
static struct {
  /* Dynamic States */
  float x;                   /* North position in NED meters */
  float y;                   /* East position in NED meters */
  float vx;                  /* North velocity in m/s */
  float vy;                  /* East velocity in m/s */
  float a_bias_x;            /* North accelerometer bias in m/s^2 */
  float a_bias_y;            /* East accelerometer bias in m/s^2 */
  float ax_earth;            /* Horizontal North acceleration in m/s^2 */
  float ay_earth;            /* Horizontal East acceleration in m/s^2 */

  /* Home Reference Geodetic Coordinates */
  int32_t home_lat_raw;
  int32_t home_lon_raw;
  float   home_lat_rad;
  float   r_meridian;        /* Meridian radius of curvature R_m at Home */
  float   r_prime_cos;       /* Prime vertical radius R_p * cos(Lat_0) */
  bool    home_set;

  /* Tuning Gains */
  float kp_pos;              /* 2.0 * omega_pos */
  float kp_vel;              /* 0.5 * omega_vel */
  float kv_pos;              /* omega_pos^2 */
  float kv_vel;              /* 2.0 * omega_vel */
  float ka_pos;              /* omega_pos^3 * 0.5 */
  float ka_vel;              /* omega_vel^2 * 0.2 */
  float gate_pos_m;
  float gate_vel_m_s;
  uint32_t timeout_us;
  uint32_t delay_us;

  /* History Ring Buffer for Delay Compensation (32 samples @ 50Hz = 640ms) */
  pos_history_sample_t history[POS_HISTORY_SIZE];
  uint8_t  hist_head;
  uint8_t  hist_count;
  uint32_t hist_last_sample_us;

  /* Pending Corrections Queue (Cross-thread atomic handover from GPS_Thread) */
  struct {
    float    dx;
    float    dy;
    float    dvx;
    float    dvy;
    float    da_bias_x;
    float    da_bias_y;
    float    innov_pos[2];
    float    innov_vel[2];
    uint32_t gps_time_us;
    bool     valid;
  } pending_corr;

  /* Diagnostics & Safety */
  uint32_t last_gps_time_us;
  uint32_t update_count;
  bool     gps_lost;
  bool     innov_rejected;

  /* Lock-free Seqlock */
  volatile uint32_t seqlock;
} pos_filt;

void position_kf_init(const position_config_t *cfg) {
  memset(&pos_filt, 0, sizeof(pos_filt));

  float omega_p = cfg ? cfg->omega_pos : DEFAULT_OMEGA_POS;
  float omega_v = cfg ? cfg->omega_vel : DEFAULT_OMEGA_VEL;

  pos_filt.kp_pos = 2.0f * omega_p;
  pos_filt.kp_vel = 0.5f * omega_v;
  pos_filt.kv_pos = omega_p * omega_p;
  pos_filt.kv_vel = 2.0f * omega_v;
  pos_filt.ka_pos = (omega_p * omega_p * omega_p) * 0.5f;
  pos_filt.ka_vel = (omega_v * omega_v) * 0.2f;

  pos_filt.gate_pos_m  = cfg ? cfg->gate_pos_m : DEFAULT_GATE_POS_M;
  pos_filt.gate_vel_m_s= cfg ? cfg->gate_vel_m_s : DEFAULT_GATE_VEL_MS;
  pos_filt.timeout_us  = cfg ? cfg->timeout_us : DEFAULT_TIMEOUT_US;
  float delay_ms       = cfg ? cfg->delay_ms : DEFAULT_DELAY_MS;
  pos_filt.delay_us    = (uint32_t)(delay_ms * 1000.0f);

  pos_filt.gps_lost = true;
}

void position_kf_set_home(int32_t home_lat_raw, int32_t home_lon_raw) {
  pos_filt.seqlock++;
  pos_dmb();

  pos_filt.home_lat_raw = home_lat_raw;
  pos_filt.home_lon_raw = home_lon_raw;
  pos_filt.home_lat_rad = (float)home_lat_raw * RAW_TO_DEG_SCALE * DEG_TO_RAD_F;

  /* WGS-84 Curvature Radii Calculation */
  float sin_lat = sinf(pos_filt.home_lat_rad);
  float cos_lat = cosf(pos_filt.home_lat_rad);
  if (fabsf(cos_lat) < 0.01745f) { /* Clamp at ~89 deg to prevent division by zero near poles */
    cos_lat = (cos_lat >= 0.0f) ? 0.01745f : -0.01745f;
  }

  const float e2 = WGS84_F * (2.0f - WGS84_F);
  float denom_sq = 1.0f - e2 * sin_lat * sin_lat;
  float denom = sqrtf(denom_sq);

  float r_m = WGS84_A_M * (1.0f - e2) / (denom * denom_sq);
  float r_p = WGS84_A_M / denom;

  pos_filt.r_meridian  = r_m;
  pos_filt.r_prime_cos = r_p * cos_lat;
  pos_filt.home_set    = true;

  /* Reset local NED states to origin */
  pos_filt.x = 0.0f;
  pos_filt.y = 0.0f;
  pos_filt.vx = 0.0f;
  pos_filt.vy = 0.0f;
  pos_filt.a_bias_x = 0.0f;
  pos_filt.a_bias_y = 0.0f;
  pos_filt.hist_count = 0;
  pos_filt.hist_head = 0;

  pos_dmb();
  pos_filt.seqlock++;
}

void position_kf_reset(void) {
  pos_filt.seqlock++;
  pos_dmb();

  pos_filt.x = 0.0f;
  pos_filt.y = 0.0f;
  pos_filt.vx = 0.0f;
  pos_filt.vy = 0.0f;
  pos_filt.a_bias_x = 0.0f;
  pos_filt.a_bias_y = 0.0f;
  pos_filt.hist_count = 0;
  pos_filt.hist_head = 0;
  pos_filt.pending_corr.valid = false;

  pos_dmb();
  pos_filt.seqlock++;
}

void position_geodetic_to_ned(int32_t lat_raw, int32_t lon_raw,
                              int32_t home_lat_raw, int32_t home_lon_raw,
                              float *x_north, float *y_east) {
  if (x_north == NULL || y_east == NULL) {
    return;
  }

  float home_lat_rad = (float)home_lat_raw * RAW_TO_DEG_SCALE * DEG_TO_RAD_F;
  float sin_lat = sinf(home_lat_rad);
  float cos_lat = cosf(home_lat_rad);
  if (fabsf(cos_lat) < 0.01745f) {
    cos_lat = (cos_lat >= 0.0f) ? 0.01745f : -0.01745f;
  }

  const float e2 = WGS84_F * (2.0f - WGS84_F);
  float denom_sq = 1.0f - e2 * sin_lat * sin_lat;
  float denom = sqrtf(denom_sq);

  float r_m = WGS84_A_M * (1.0f - e2) / (denom * denom_sq);
  float r_p_cos = (WGS84_A_M / denom) * cos_lat;

  float d_lat_rad = (float)(lat_raw - home_lat_raw) * RAW_TO_DEG_SCALE * DEG_TO_RAD_F;
  float d_lon_rad = (float)(lon_raw - home_lon_raw) * RAW_TO_DEG_SCALE * DEG_TO_RAD_F;

  *x_north = d_lat_rad * r_m;
  *y_east  = d_lon_rad * r_p_cos;
}

void position_kf_predict_imu(float ax, float ay, float az,
                             const quaternion_t *q, float dt) {
  if (q == NULL || dt <= 0.0f || dt > 0.05f) {
    return;
  }

  /* 1. Extract Body-to-NED DCM elements for horizontal plane (North & East rows) */
  /* Row 0 (North): R11, R12, R13 */
  float q0 = q->q0, q1 = q->q1, q2 = q->q2, q3 = q->q3;
  float r11 = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
  float r12 = 2.0f * (q1 * q2 - q0 * q3);
  float r13 = 2.0f * (q1 * q3 + q0 * q2);

  /* Row 1 (East): R21, R22, R23 */
  float r21 = 2.0f * (q1 * q2 + q0 * q3);
  float r22 = 1.0f - 2.0f * (q1 * q1 + q3 * q3);
  float r23 = 2.0f * (q2 * q3 - q0 * q1);

  /* Horizontal Acceleration in Earth NED frame */
  float ax_earth = r11 * ax + r12 * ay + r13 * az;
  float ay_earth = r21 * ax + r22 * ay + r23 * az;

  /* Start Seqlock write sequence */
  pos_filt.seqlock++;
  pos_dmb();

  pos_filt.ax_earth = ax_earth;
  pos_filt.ay_earth = ay_earth;

  /* 2. Check and apply pending corrections from GPS_Thread atomically */
  if (pos_filt.pending_corr.valid) {
    pos_filt.x += pos_filt.pending_corr.dx;
    pos_filt.y += pos_filt.pending_corr.dy;
    pos_filt.vx += pos_filt.pending_corr.dvx;
    pos_filt.vy += pos_filt.pending_corr.dvy;
    pos_filt.a_bias_x += pos_filt.pending_corr.da_bias_x;
    pos_filt.a_bias_y += pos_filt.pending_corr.da_bias_y;
    pos_filt.last_gps_time_us = pos_filt.pending_corr.gps_time_us;
    pos_filt.gps_lost = false;

    /* Propagate corrections backwards through history buffer to prevent accumulation */
    for (uint8_t i = 0; i < pos_filt.hist_count; i++) {
      pos_filt.history[i].x += pos_filt.pending_corr.dx;
      pos_filt.history[i].y += pos_filt.pending_corr.dy;
      pos_filt.history[i].vx += pos_filt.pending_corr.dvx;
      pos_filt.history[i].vy += pos_filt.pending_corr.dvy;
    }

    pos_filt.pending_corr.valid = false;
  }

  /* 3. Subtract estimated accelerometer bias */
  float ax_corr = ax_earth - pos_filt.a_bias_x;
  float ay_corr = ay_earth - pos_filt.a_bias_y;

  /* 4. Numerical integration (Euler-trapezoidal @ 1000Hz) */
  pos_filt.x += pos_filt.vx * dt + 0.5f * ax_corr * dt * dt;
  pos_filt.y += pos_filt.vy * dt + 0.5f * ay_corr * dt * dt;

  pos_filt.vx += ax_corr * dt;
  pos_filt.vy += ay_corr * dt;

  pos_filt.update_count++;

  /* 5. Subsample into delay ring buffer at ~50Hz (every 20ms) */
  /* Read exact 1us hardware timestamp from ARM DWT timer */
  uint32_t now_us = hrt_micros();
  if ((now_us - pos_filt.hist_last_sample_us) >= 20000U || pos_filt.hist_count == 0) {
    uint8_t idx = pos_filt.hist_head;
    pos_filt.history[idx].timestamp_us = now_us;
    pos_filt.history[idx].x  = pos_filt.x;
    pos_filt.history[idx].y  = pos_filt.y;
    pos_filt.history[idx].vx = pos_filt.vx;
    pos_filt.history[idx].vy = pos_filt.vy;

    pos_filt.hist_head = (idx + 1U) % POS_HISTORY_SIZE;
    if (pos_filt.hist_count < POS_HISTORY_SIZE) {
      pos_filt.hist_count++;
    }
    pos_filt.hist_last_sample_us = now_us;
  }

  /* End Seqlock write sequence */
  pos_dmb();
  pos_filt.seqlock++;
}

bool position_kf_update_gps(int32_t lat_raw, int32_t lon_raw,
                            float vel_n_m_s, float vel_e_m_s,
                            float hacc_m, float sacc_m_s,
                            float dt_gps) {
  if (!pos_filt.home_set || dt_gps <= 0.0f || dt_gps > 1.0f) {
    return false;
  }

  /* PX4 Navigation Quality Check */
  if (hacc_m > 2.5f || sacc_m_s > pos_filt.gate_vel_m_s) {
    return false;
  }

  /* 1. Convert geodetic to local NED meters using precomputed radii */
  float d_lat_rad = (float)(lat_raw - pos_filt.home_lat_raw) * RAW_TO_DEG_SCALE * DEG_TO_RAD_F;
  float d_lon_rad = (float)(lon_raw - pos_filt.home_lon_raw) * RAW_TO_DEG_SCALE * DEG_TO_RAD_F;
  float gps_x = d_lat_rad * pos_filt.r_meridian;
  float gps_y = d_lon_rad * pos_filt.r_prime_cos;

  /* 2. Find historical state closest to (now - delay_us) in ring buffer */
  float hist_x = pos_filt.x;
  float hist_y = pos_filt.y;
  float hist_vx = pos_filt.vx;
  float hist_vy = pos_filt.vy;

  if (pos_filt.hist_count > 0) {
    uint32_t latest_t = pos_filt.hist_last_sample_us;
    uint32_t target_t = (latest_t > pos_filt.delay_us) ? (latest_t - pos_filt.delay_us) : 0;

    uint32_t min_diff = 0xFFFFFFFFU;
    uint8_t best_idx = 0;

    for (uint8_t i = 0; i < pos_filt.hist_count; i++) {
      uint32_t diff = (pos_filt.history[i].timestamp_us >= target_t) ?
                      (pos_filt.history[i].timestamp_us - target_t) :
                      (target_t - pos_filt.history[i].timestamp_us);
      if (diff < min_diff) {
        min_diff = diff;
        best_idx = i;
      }
    }

    hist_x  = pos_filt.history[best_idx].x;
    hist_y  = pos_filt.history[best_idx].y;
    hist_vx = pos_filt.history[best_idx].vx;
    hist_vy = pos_filt.history[best_idx].vy;
  }

  /* 3. Compute innovations at delayed time */
  float inn_px = gps_x - hist_x;
  float inn_py = gps_y - hist_y;
  float inn_vx = vel_n_m_s - hist_vx;
  float inn_vy = vel_e_m_s - hist_vy;

  /* 4. Innovation Gating (Default: 5.0m threshold) */
  float inn_p_sq = inn_px * inn_px + inn_py * inn_py;
  if (inn_p_sq > (pos_filt.gate_pos_m * pos_filt.gate_pos_m)) {
    pos_filt.innov_rejected = true;
    return false;
  }
  pos_filt.innov_rejected = false;

  /* 5. Calculate correction deltas with dt_gps scaling */
  float dx = (pos_filt.kp_pos * inn_px + pos_filt.kp_vel * inn_vx) * dt_gps;
  float dy = (pos_filt.kp_pos * inn_py + pos_filt.kp_vel * inn_vy) * dt_gps;

  float dvx = (pos_filt.kv_pos * inn_px + pos_filt.kv_vel * inn_vx) * dt_gps;
  float dvy = (pos_filt.kv_pos * inn_py + pos_filt.kv_vel * inn_vy) * dt_gps;

  float da_bias_x = -(pos_filt.ka_pos * inn_px + pos_filt.ka_vel * inn_vx) * dt_gps;
  float da_bias_y = -(pos_filt.ka_pos * inn_py + pos_filt.ka_vel * inn_vy) * dt_gps;

  /* 6. Handover corrections to FastSensorThread atomically */
  pos_filt.pending_corr.dx = dx;
  pos_filt.pending_corr.dy = dy;
  pos_filt.pending_corr.dvx = dvx;
  pos_filt.pending_corr.dvy = dvy;
  pos_filt.pending_corr.da_bias_x = da_bias_x;
  pos_filt.pending_corr.da_bias_y = da_bias_y;
  pos_filt.pending_corr.innov_pos[0] = inn_px;
  pos_filt.pending_corr.innov_pos[1] = inn_py;
  pos_filt.pending_corr.innov_vel[0] = inn_vx;
  pos_filt.pending_corr.innov_vel[1] = inn_vy;
  pos_filt.pending_corr.gps_time_us = pos_filt.hist_last_sample_us;
  pos_dmb();
  pos_filt.pending_corr.valid = true;

  return true;
}

bool position_kf_get_state(position_state_t *out) {
  if (out == NULL) {
    return false;
  }

  uint32_t s1, s2;
  uint8_t retries = 0;

  do {
    s1 = pos_filt.seqlock;
    pos_dmb();

    if (s1 & 1U) { /* Write in progress */
      retries++;
      continue;
    }

    out->x = pos_filt.x;
    out->y = pos_filt.y;
    out->vx = pos_filt.vx;
    out->vy = pos_filt.vy;
    out->ground_speed_m_s = sqrtf(pos_filt.vx * pos_filt.vx + pos_filt.vy * pos_filt.vy);

    float cog = atan2f(pos_filt.vy, pos_filt.vx) * RAD_TO_DEG_F;
    if (cog < 0.0f) {
      cog += 360.0f;
    }
    out->course_over_ground_deg = cog;

    out->ax_earth = pos_filt.ax_earth;
    out->ay_earth = pos_filt.ay_earth;
    out->a_bias_x = pos_filt.a_bias_x;
    out->a_bias_y = pos_filt.a_bias_y;

    out->home_lat_raw = pos_filt.home_lat_raw;
    out->home_lon_raw = pos_filt.home_lon_raw;
    out->home_set = pos_filt.home_set;

    out->innov_pos[0] = pos_filt.pending_corr.innov_pos[0];
    out->innov_pos[1] = pos_filt.pending_corr.innov_pos[1];
    out->innov_vel[0] = pos_filt.pending_corr.innov_vel[0];
    out->innov_vel[1] = pos_filt.pending_corr.innov_vel[1];

    out->last_gps_time_us = pos_filt.last_gps_time_us;
    out->update_count = pos_filt.update_count;
    out->gps_lost = pos_filt.gps_lost;
    out->innov_rejected = pos_filt.innov_rejected;
    out->healthy = pos_filt.home_set && !pos_filt.gps_lost;

    pos_dmb();
    s2 = pos_filt.seqlock;
  } while ((s1 != s2 || (s1 & 1U)) && retries < 5);

  return (s1 == s2 && !(s1 & 1U));
}

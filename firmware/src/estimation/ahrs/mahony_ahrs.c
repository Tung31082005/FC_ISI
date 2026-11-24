/**
 * @file    mahony_ahrs.c
 * @brief   Mahony SO(3) Attitude & Heading Reference System (AHRS) @ 1000Hz.
 * @details Conforms to aviation NED (North-East-Down) Earth Frame and
 *          FRD (Front-Right-Down) Body Frame standards.
 *          Cross-referenced with PX4 Autopilot attitude_estimator_q.
 */

#include "mahony_ahrs.h"
#include "hrt.h"
#include <string.h>
#include <math.h>

/* Internal State Variables */
static quaternion_t   g_q;
static quaternion_t   g_last_valid_q;
static float          g_gyro_bias[3];
static ahrs_config_t  g_config;
static ahrs_state_t   g_ahrs_state;
static volatile uint32_t g_seqlock = 0;
static bool           g_initialized = false;
static uint32_t       g_update_count = 0;

/* Magnetometer Zero-Order Hold (ZOH) State across 1000Hz IMU frames */
static float          g_mag_ex = 0.0f;
static float          g_mag_ey = 0.0f;
static float          g_mag_ez = 0.0f;
static float          g_mag_w  = 0.0f;
static bool           g_mag_anomaly = false;

/* Lock-Free Seqlock Helpers */
static inline void seqlock_write_begin(void) {
  g_seqlock++;
  __asm volatile ("dmb" ::: "memory");
}

static inline void seqlock_write_end(void) {
  __asm volatile ("dmb" ::: "memory");
  g_seqlock++;
}

void mahony_ahrs_init(const ahrs_config_t *config) {
  if (config != NULL) {
    g_config = *config;
  } else {
    /* Default flight-proven parameters for Quad-X */
    g_config.kp                    = 0.40f;    /* Proportional feedback gain */
    g_config.ki                    = 0.02f;    /* Integral bias learning gain */
    g_config.bias_max_rads         = 0.035f;   /* Clamp to ~2.0 deg/s */
    g_config.rate_gate_limit_rads  = 0.175f;   /* 10 deg/s threshold (PX4 match) */
    g_config.accel_gate_norm       = 0.12f;    /* 12% gravity window */
    g_config.kp_mag                = 0.20f;    /* Proportional feedback gain for mag */
    g_config.ki_mag                = 0.01f;    /* Integral bias learning gain for mag */
    g_config.mag_nominal_gauss     = 0.44f;    /* Nominal Earth magnetic field in Gauss */
    g_config.mag_gate_norm         = 0.60f;    /* 60% magnetic field window (indoor/bench friendly) */
  }

  mahony_ahrs_reset();
  g_initialized = true;
}

void mahony_ahrs_reset(void) {
  seqlock_write_begin();

  quat_init(&g_q, 1.0f, 0.0f, 0.0f, 0.0f);
  g_last_valid_q = g_q;

  g_gyro_bias[0] = 0.0f;
  g_gyro_bias[1] = 0.0f;
  g_gyro_bias[2] = 0.0f;

  g_mag_ex = 0.0f;
  g_mag_ey = 0.0f;
  g_mag_ez = 0.0f;
  g_mag_w  = 0.0f;
  g_mag_anomaly = false;

  memset(&g_ahrs_state, 0, sizeof(g_ahrs_state));
  g_ahrs_state.q = g_q;
  g_ahrs_state.converged = false;
  g_ahrs_state.anomaly_detected = false;

  seqlock_write_end();
}

void mahony_ahrs_init_from_accel(float ax, float ay, float az, float initial_yaw_rad) {
  float norm_sq = ax * ax + ay * ay + az * az;
  if (norm_sq < 1.0f) {
    return; /* Invalid accel data */
  }

  float inv_norm = inv_sqrtf(norm_sq);
  float ax_n = ax * inv_norm;
  float ay_n = ay * inv_norm;
  float az_n = az * inv_norm;

  /* Specific force reaction at rest points towards -Zb (opposite to gravity) */
  float roll = fast_atan2f(-ay_n, -az_n);
  float pitch = fast_atan2f(ax_n, sqrtf(ay_n * ay_n + az_n * az_n));

  seqlock_write_begin();
  quat_from_euler(&g_q, roll, pitch, initial_yaw_rad);
  quat_normalize(&g_q);
  g_last_valid_q = g_q;

  g_ahrs_state.q = g_q;
  quat_to_euler(&g_q, &g_ahrs_state.euler.roll, &g_ahrs_state.euler.pitch, &g_ahrs_state.euler.yaw);
  g_ahrs_state.roll_deg  = g_ahrs_state.euler.roll * RAD_TO_DEG_F;
  g_ahrs_state.pitch_deg = g_ahrs_state.euler.pitch * RAD_TO_DEG_F;
  g_ahrs_state.yaw_deg   = g_ahrs_state.euler.yaw * RAD_TO_DEG_F;
  g_ahrs_state.converged = true;
  seqlock_write_end();
}

bool mahony_ahrs_init_from_accel_mag(float ax, float ay, float az,
                                    float mx, float my, float mz) {
  float a_sq = ax * ax + ay * ay + az * az;
  float m_sq = mx * mx + my * my + mz * mz;

  /* Check for physical sensor vector validity */
  if (a_sq < 1.0f || m_sq < 1e-4f) {
    mahony_ahrs_init_from_accel(ax, ay, az, 0.0f);
    return false;
  }

  float inv_a = inv_sqrtf(a_sq);
  float inv_m = inv_sqrtf(m_sq);

  /* Body observation vectors:
   * b1 = specific force reaction unit vector (opposite to gravity) */
  float b1[3] = {ax * inv_a, ay * inv_a, az * inv_a};
  float b2[3] = {mx * inv_m, my * inv_m, mz * inv_m};

  /* Orthonormal TRIAD basis in Body frame:
   * w1 = b1 (Unit vector of specific force reaction) */
  float w1[3] = {b1[0], b1[1], b1[2]};

  /* w2 = normalize(w1 x b2) (Points West in body frame) */
  float w2_raw[3] = {
    w1[1] * b2[2] - w1[2] * b2[1],
    w1[2] * b2[0] - w1[0] * b2[2],
    w1[0] * b2[1] - w1[1] * b2[0]
  };
  float w2_sq = w2_raw[0] * w2_raw[0] + w2_raw[1] * w2_raw[1] + w2_raw[2] * w2_raw[2];
  float w2[3];
  if (w2_sq < 1e-6f) {
    /* Degenerate case: Mag field parallel to gravity (near magnetic poles) */
    w2[0] = 0.0f;
    w2[1] = -1.0f;
    w2[2] = 0.0f;
  } else {
    float inv_w2 = inv_sqrtf(w2_sq);
    w2[0] = w2_raw[0] * inv_w2;
    w2[1] = w2_raw[1] * inv_w2;
    w2[2] = w2_raw[2] * inv_w2;
  }

  /* w3 = w1 x w2 (Completes right-handed triad, points South) */
  float w3[3] = {
    w1[1] * w2[2] - w1[2] * w2[1],
    w1[2] * w2[0] - w1[0] * w2[2],
    w1[0] * w2[1] - w1[1] * w2[0]
  };

  /* In Earth NED frame, the exact corresponding triad is:
   * r1 = [0, 0, -1]^T (reaction to gravity, Up)
   * r2 = [cos(dip), 0, sin(dip)]^T (magnetic field)
   * u1 = r1 = [0, 0, -1]^T
   * u2 = normalize(u1 x r2) = [0, -1, 0]^T (West)
   * u3 = u1 x u2 = [-1, 0, 0]^T (South)
   * Therefore: M_ref = [u1, u2, u3] = [[0, 0, -1], [0, -1, 0], [-1, 0, 0]]
   * And R (Body to NED) = M_ref * M_obs^T = [-w3, -w2, -w1]^T */
  float R[3][3] = {
    {-w3[0], -w3[1], -w3[2]},
    {-w2[0], -w2[1], -w2[2]},
    {-w1[0], -w1[1], -w1[2]}
  };

  seqlock_write_begin();
  quat_from_dcm(&g_q, R);
  quat_normalize(&g_q);
  g_last_valid_q = g_q;

  g_ahrs_state.q = g_q;
  quat_to_euler(&g_q, &g_ahrs_state.euler.roll, &g_ahrs_state.euler.pitch, &g_ahrs_state.euler.yaw);
  g_ahrs_state.roll_deg  = g_ahrs_state.euler.roll * RAD_TO_DEG_F;
  g_ahrs_state.pitch_deg = g_ahrs_state.euler.pitch * RAD_TO_DEG_F;
  g_ahrs_state.yaw_deg   = g_ahrs_state.euler.yaw * RAD_TO_DEG_F;
  g_ahrs_state.converged = true;
  seqlock_write_end();

  return true;
}

void mahony_ahrs_update_imu(float gx, float gy, float gz,
                            float ax, float ay, float az,
                            float dt) {
  if (!g_initialized) {
    mahony_ahrs_init(NULL);
  }

  /* Clamp dt to realistic bounds [0.5ms, 5.0ms] to avoid integration instability */
  if (dt < 0.0005f || dt > 0.005f) {
    dt = 0.001f;
  }

  g_update_count++;

  /* 1. Predict gravity direction in body frame (v_up points towards -Zb when level) */
  float q0 = g_q.q0;
  float q1 = g_q.q1;
  float q2 = g_q.q2;
  float q3 = g_q.q3;

  float vx = 2.0f * (q0 * q2 - q1 * q3);
  float vy = -2.0f * (q0 * q1 + q2 * q3);
  float vz = 2.0f * (q1 * q1 + q2 * q2) - 1.0f;

  /* 2. Process Accelerometer Correction & Compute Soft Gate Weights */
  float ex = 0.0f, ey = 0.0f;
  float w_a = 0.0f;
  bool anomaly = false;

  float a_norm_sq = ax * ax + ay * ay + az * az;
  if (a_norm_sq > 0.01f) {
    float a_mag = sqrtf(a_norm_sq);
    float a_inv = 1.0f / a_mag;
    float ax_n = ax * a_inv;
    float ay_n = ay * a_inv;
    float az_n = az * a_inv;

    /* Tilt error: e_a = a_norm x v_up
     * In aviation & PX4: Gravity vector only corrects Roll (ex) and Pitch (ey).
     * ez from accelerometer is strictly omitted to prevent gravity noise from driving Yaw drift. */
    ex = ay_n * vz - az_n * vy;
    ey = az_n * vx - ax_n * vz;

    /* A. Soft Accel Gate: w_norm based on deviation from 1g */
    float delta_a = fabsf(a_mag - GRAVITY_MSS) / GRAVITY_MSS;
    if (delta_a > (g_config.accel_gate_norm * 2.0f)) {
      anomaly = true;
    }
    float norm_ratio = delta_a / g_config.accel_gate_norm;
    float w_norm = 1.0f - (norm_ratio * norm_ratio);
    w_norm = constrain_float(w_norm, 0.0f, 1.0f);

    /* B. Angular Rate Gate: w_omega reduces accel weight during fast rotation (centrifugal protection) */
    float omega_sq = gx * gx + gy * gy + gz * gz;
    const float rate_cutoff_sq = 0.87f * 0.87f; /* ~50 deg/s threshold */
    float w_omega = 1.0f / (1.0f + (omega_sq / rate_cutoff_sq));

    /* Combined acceleration weight */
    w_a = w_norm * w_omega;

    /* C. Gyro Bias Learning Clamp (PX4 Conformance: |omega| < 10 deg/s and w_a > 0.2) */
    const float bias_rate_limit_sq = g_config.rate_gate_limit_rads * g_config.rate_gate_limit_rads;
    if (w_a > 0.2f && omega_sq < bias_rate_limit_sq) {
      g_gyro_bias[0] -= g_config.ki * ex * dt;
      g_gyro_bias[1] -= g_config.ki * ey * dt;
    }

    /* Z-gyro bias learned strictly from Mag Heading Error when available (PX4 Conformance) */
    if (g_mag_w > 0.2f && omega_sq < bias_rate_limit_sq) {
      g_gyro_bias[2] -= g_config.ki_mag * g_mag_ez * dt;
    }

    /* Clamp bias magnitude */
    float b_mag = sqrtf(sq(g_gyro_bias[0]) + sq(g_gyro_bias[1]) + sq(g_gyro_bias[2]));
    if (b_mag > g_config.bias_max_rads) {
      float b_scale = g_config.bias_max_rads / b_mag;
      g_gyro_bias[0] *= b_scale;
      g_gyro_bias[1] *= b_scale;
      g_gyro_bias[2] *= b_scale;
    }
  }

  /* 3. Correct Angular Velocity with Feedback and Bias */
  float wx_corr = gx - g_gyro_bias[0] + (w_a * g_config.kp * ex) + (g_mag_w * g_config.kp_mag * g_mag_ex);
  float wy_corr = gy - g_gyro_bias[1] + (w_a * g_config.kp * ey) + (g_mag_w * g_config.kp_mag * g_mag_ey);
  float wz_corr = gz - g_gyro_bias[2] + (g_mag_w * g_config.kp_mag * g_mag_ez);

  /* 4. Quaternion 1st-Order Kinematic Integration: q_dot = 0.5 * q (x) omega */
  float half_dt = 0.5f * dt;
  float dq0 = (-q1 * wx_corr - q2 * wy_corr - q3 * wz_corr) * half_dt;
  float dq1 = ( q0 * wx_corr + q2 * wz_corr - q3 * wy_corr) * half_dt;
  float dq2 = ( q0 * wy_corr - q1 * wz_corr + q3 * wx_corr) * half_dt;
  float dq3 = ( q0 * wz_corr + q1 * wy_corr - q2 * wx_corr) * half_dt;

  quaternion_t q_new;
  q_new.q0 = q0 + dq0;
  q_new.q1 = q1 + dq1;
  q_new.q2 = q2 + dq2;
  q_new.q3 = q3 + dq3;

  /* 5. Fast Normalization & Numerical Recovery Guard */
  if (quat_is_valid(&q_new)) {
    quat_normalize(&q_new);
    g_q = q_new;
    g_last_valid_q = q_new;
  } else {
    /* Recover from numerical singularity */
    g_q = g_last_valid_q;
    anomaly = true;
  }

  /* 6. Publish Lock-Free Atomic State Snapshot via Seqlock */
  seqlock_write_begin();

  g_ahrs_state.q = g_q;
  quat_to_euler(&g_q, &g_ahrs_state.euler.roll, &g_ahrs_state.euler.pitch, &g_ahrs_state.euler.yaw);
  g_ahrs_state.roll_deg  = g_ahrs_state.euler.roll * RAD_TO_DEG_F;
  g_ahrs_state.pitch_deg = g_ahrs_state.euler.pitch * RAD_TO_DEG_F;
  g_ahrs_state.yaw_deg   = g_ahrs_state.euler.yaw * RAD_TO_DEG_F;

  g_ahrs_state.rates_body[0] = gx - g_gyro_bias[0];
  g_ahrs_state.rates_body[1] = gy - g_gyro_bias[1];
  g_ahrs_state.rates_body[2] = gz - g_gyro_bias[2];

  g_ahrs_state.rates_deg[0] = g_ahrs_state.rates_body[0] * RAD_TO_DEG_F;
  g_ahrs_state.rates_deg[1] = g_ahrs_state.rates_body[1] * RAD_TO_DEG_F;
  g_ahrs_state.rates_deg[2] = g_ahrs_state.rates_body[2] * RAD_TO_DEG_F;

  g_ahrs_state.gyro_bias[0] = g_gyro_bias[0];
  g_ahrs_state.gyro_bias[1] = g_gyro_bias[1];
  g_ahrs_state.gyro_bias[2] = g_gyro_bias[2];

  g_ahrs_state.accel_weight     = w_a;
  g_ahrs_state.timestamp_us     = hrt_micros();
  g_ahrs_state.update_count     = g_update_count;
  g_ahrs_state.converged        = true;
  g_ahrs_state.anomaly_detected = anomaly;

  seqlock_write_end();
}

bool mahony_ahrs_update_mag(float mx, float my, float mz) {
  if (!g_initialized) {
    return false;
  }

  float m_sq = mx * mx + my * my + mz * mz;
  if (m_sq < 1e-4f) {
    g_mag_w = 0.0f;
    g_mag_ex = 0.0f;
    g_mag_ey = 0.0f;
    g_mag_ez = 0.0f;
    g_mag_anomaly = false;
    return false;
  }

  float m_mag = sqrtf(m_sq);
  float inv_m = 1.0f / m_mag;
  float mx_n = mx * inv_m;
  float my_n = my * inv_m;
  float mz_n = mz * inv_m;

  /* 1. Mag Anomaly Rejection:
   * Gate field deviation from calibrated Earth magnetic field */
  float b_ref = (g_config.mag_nominal_gauss > 0.01f) ? g_config.mag_nominal_gauss : 0.44f;
  float delta_m = fabsf(m_mag - b_ref) / b_ref;
  if (delta_m > g_config.mag_gate_norm) {
    g_mag_anomaly = true;
    g_mag_w = 0.0f;
    g_mag_ex = 0.0f;
    g_mag_ey = 0.0f;
    g_mag_ez = 0.0f;
    return false;
  }

  /* Soft quadratic bell weight for magnetic confidence */
  float mag_norm_ratio = delta_m / g_config.mag_gate_norm;
  float w_mag_soft = 1.0f - (mag_norm_ratio * mag_norm_ratio);
  g_mag_w = constrain_float(w_mag_soft, 0.0f, 1.0f);
  g_mag_anomaly = false;

  /* 2. Rotate normalized body mag vector to Earth NED frame: h = R * m_n */
  float R[3][3];
  quat_to_dcm(&g_q, R);

  float hx = R[0][0] * mx_n + R[0][1] * my_n + R[0][2] * mz_n;
  float hy = R[1][0] * mx_n + R[1][1] * my_n + R[1][2] * mz_n;
  float hz = R[2][0] * mx_n + R[2][1] * my_n + R[2][2] * mz_n;

  /* 3. Reference magnetic vector in Earth NED: b = [sqrt(hx^2 + hy^2), 0, hz]
   * Enforces magnetic dip angle projection, discarding horizontal magnetic declination error */
  float bx_mag = sqrtf(hx * hx + hy * hy);
  float bz_mag = hz;

  /* 4. Transform reference vector back to Body frame: w = R^T * b */
  float wx = R[0][0] * bx_mag + R[2][0] * bz_mag;
  float wy = R[0][1] * bx_mag + R[2][1] * bz_mag;
  float wz = R[0][2] * bx_mag + R[2][2] * bz_mag;

  /* 5. 3D Cross Product Error in Body frame: e_raw = m_n x w */
  float raw_ex = my_n * wz - mz_n * wy;
  float raw_ey = mz_n * wx - mx_n * wz;
  float raw_ez = mx_n * wy - my_n * wx;

  /* 6. HEADING-ONLY PROJECTION:
   * Predict body vertical axis (gravity reaction): v_up = [-R[2][0], -R[2][1], -R[2][2]]
   * Direct projection onto v_up: e_yaw = e_raw . v_up
   * e_mag = e_yaw * v_up
   * This mathematically isolates Roll & Pitch from any magnetic distortion! */
  float q0 = g_q.q0;
  float q1 = g_q.q1;
  float q2 = g_q.q2;
  float q3 = g_q.q3;
  float vx = 2.0f * (q0 * q2 - q1 * q3);
  float vy = -2.0f * (q0 * q1 + q2 * q3);
  float vz = 2.0f * (q1 * q1 + q2 * q2) - 1.0f;

  float e_yaw = raw_ex * vx + raw_ey * vy + raw_ez * vz;
  g_mag_ex = e_yaw * vx;
  g_mag_ey = e_yaw * vy;
  g_mag_ez = e_yaw * vz;

  return true;
}

void mahony_ahrs_update_yaw(float mag_heading_rad, float mag_weight, float dt) {
  (void)dt;
  if (!g_initialized || mag_weight <= 0.0f) {
    return;
  }

  /* Compute current estimated heading */
  float current_yaw = g_ahrs_state.euler.yaw;
  float yaw_err = wrap_pi(mag_heading_rad - current_yaw);

  /* Project yaw error onto Earth Z-axis (NED Down) to only correct Heading */
  /* Compute delta rotation quaternion dq around Z-axis */
  float half_dyaw = 0.5f * (mag_weight * yaw_err);
  quaternion_t dq;
  dq.q0 = cosf(half_dyaw);
  dq.q1 = 0.0f;
  dq.q2 = 0.0f;
  dq.q3 = sinf(half_dyaw);

  seqlock_write_begin();
  quat_multiply(&g_q, &dq, &g_q);
  quat_normalize(&g_q);
  g_last_valid_q = g_q;
  seqlock_write_end();
}

bool mahony_ahrs_get_state(ahrs_state_t *out) {
  if (out == NULL) {
    return false;
  }

  /* Up to 5 retries to handle extremely rare concurrent writer preemptions */
  for (int retry = 0; retry < 5; retry++) {
    uint32_t s1 = g_seqlock;
    if (s1 & 1) {
      continue; /* Writer is currently active */
    }
    __asm volatile ("dmb" ::: "memory");
    *out = g_ahrs_state;
    __asm volatile ("dmb" ::: "memory");
    uint32_t s2 = g_seqlock;
    if (s1 == s2) {
      return true; /* Consistent atomic snapshot */
    }
  }

  return false;
}

void mahony_ahrs_set_tuning(float kp, float ki) {
  if (kp >= 0.0f) g_config.kp = kp;
  if (ki >= 0.0f) g_config.ki = ki;
}

/**
 * @file    filter_pt1.c
 * @brief   Implementation of first-order lowpass filter (PT1) with exact -3dB cutoff matching.
 */

#include "filter_pt1.h"
#include "fast_math.h"

static float calculate_pt1_alpha(float cutoff_freq_hz, float dt) {
  if (dt <= 0.0f || cutoff_freq_hz <= 0.0f) {
    return 1.0f; /* Bypass */
  }

  float omega = M_TWOPI_F * cutoff_freq_hz * dt;
  if (omega >= M_PI_F) {
    return 1.0f; /* At or above Nyquist: pass-through */
  }

  /* Exact -3dB discrete matching:
   * |H(e^j_omega)|^2 = 0.5 leads to:
   * c = 1 - cos(omega)
   * alpha = -c + sqrt(c^2 + 2c)
   */
  float c = 1.0f - cosf(omega);
  float alpha = -c + sqrtf(c * c + 2.0f * c);

  if (alpha > 1.0f) {
    alpha = 1.0f;
  }
  return alpha;
}

void filter_pt1_init(filter_pt1_t *filter, float cutoff_freq_hz, float sample_rate_hz) {
  if (filter == NULL) {
    return;
  }
  filter->state = 0.0f;
  filter->cutoff_freq_hz = cutoff_freq_hz;

  if (sample_rate_hz > 0.0f) {
    float dt = 1.0f / sample_rate_hz;
    filter->alpha = calculate_pt1_alpha(cutoff_freq_hz, dt);
  } else {
    filter->alpha = 1.0f;
  }
}

void filter_pt1_update_cutoff(filter_pt1_t *filter, float cutoff_freq_hz, float dt) {
  if (filter == NULL) {
    return;
  }
  filter->cutoff_freq_hz = cutoff_freq_hz;
  filter->alpha = calculate_pt1_alpha(cutoff_freq_hz, dt);
}

float filter_pt1_apply(filter_pt1_t *filter, float input) {
  if (filter == NULL) {
    return input;
  }
  filter->state += filter->alpha * (input - filter->state);
  return filter->state;
}

void filter_pt1_reset(filter_pt1_t *filter, float initial_val) {
  if (filter != NULL) {
    filter->state = initial_val;
  }
}

/**
 * @file    filter_biquad.c
 * @brief   Implementation of 2nd-order Butterworth filter in Transposed Direct Form II.
 */

#include "filter_biquad.h"
#include "fast_math.h"

void filter_biquad_init_lowpass(filter_biquad_t *filter, float cutoff_freq_hz, float sample_rate_hz) {
  if (filter == NULL) {
    return;
  }

  /* Safety check to avoid division by zero or Nyquist violation */
  if (sample_rate_hz <= 0.0f || cutoff_freq_hz <= 0.0f || cutoff_freq_hz >= sample_rate_hz * 0.499f) {
    filter->b0 = 1.0f;
    filter->b1 = 0.0f;
    filter->b2 = 0.0f;
    filter->a1 = 0.0f;
    filter->a2 = 0.0f;
    filter->d1 = 0.0f;
    filter->d2 = 0.0f;
    return;
  }

  /* Standard bilinear transform for Butterworth 2nd order (Q = 1 / sqrt(2) ~= 0.70710678f) */
  const float q = 0.70710678f;
  float omega = M_TWOPI_F * cutoff_freq_hz / sample_rate_hz;
  float sn = sinf(omega);
  float cs = cosf(omega);
  float alpha = sn / (2.0f * q);

  float a0 = 1.0f + alpha;
  float inv_a0 = 1.0f / a0;

  filter->b0 = (1.0f - cs) * 0.5f * inv_a0;
  filter->b1 = (1.0f - cs) * inv_a0;
  filter->b2 = filter->b0;
  filter->a1 = -2.0f * cs * inv_a0;
  filter->a2 = (1.0f - alpha) * inv_a0;

  filter->d1 = 0.0f;
  filter->d2 = 0.0f;
}

float filter_biquad_apply(filter_biquad_t *filter, float input) {
  if (filter == NULL) {
    return isfinite(input) ? input : 0.0f;
  }
  if (!isfinite(input)) {
    filter->d1 = 0.0f;
    filter->d2 = 0.0f;
    return 0.0f;
  }

  /* Transposed Direct Form II difference equations:
   * y[k]  = b0 * x[k] + d1[k-1]
   * d1[k] = b1 * x[k] - a1 * y[k] + d2[k-1]
   * d2[k] = b2 * x[k] - a2 * y[k]
   */
  float output = filter->b0 * input + filter->d1;
  filter->d1 = filter->b1 * input - filter->a1 * output + filter->d2;
  filter->d2 = filter->b2 * input - filter->a2 * output;

  if (!isfinite(output) || !isfinite(filter->d1) || !isfinite(filter->d2)) {
    filter->d1 = 0.0f;
    filter->d2 = 0.0f;
    return 0.0f;
  }

  return output;
}

void filter_biquad_reset(filter_biquad_t *filter, float initial_val) {
  if (filter == NULL) {
    return;
  }
  /* Pre-fill states for DC equilibrium at initial_val */
  filter->d1 = (filter->b1 + filter->b2 - filter->a1 - filter->a2) * initial_val;
  filter->d2 = (filter->b2 - filter->a2) * initial_val;
}

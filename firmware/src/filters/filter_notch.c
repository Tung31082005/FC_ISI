/**
 * @file    filter_notch.c
 * @brief   Implementation of digital notch filter in Transposed Direct Form II.
 */

#include "filter_notch.h"
#include "fast_math.h"

void filter_notch_init(filter_notch_t *filter, float center_freq_hz, float q_factor, float sample_rate_hz) {
  if (filter == NULL) {
    return;
  }

  filter->center_freq_hz = center_freq_hz;
  filter->q_factor = q_factor;

  if (sample_rate_hz <= 0.0f || center_freq_hz <= 0.0f ||
      center_freq_hz >= sample_rate_hz * 0.499f || q_factor <= 0.0f) {
    filter->b0 = 1.0f;
    filter->b1 = 0.0f;
    filter->b2 = 0.0f;
    filter->a1 = 0.0f;
    filter->a2 = 0.0f;
    filter->d1 = 0.0f;
    filter->d2 = 0.0f;
    return;
  }

  float omega = M_TWOPI_F * center_freq_hz / sample_rate_hz;
  float sn = sinf(omega);
  float cs = cosf(omega);
  float alpha = sn / (2.0f * q_factor);

  float a0 = 1.0f + alpha;
  float inv_a0 = 1.0f / a0;

  filter->b0 = inv_a0;
  filter->b1 = -2.0f * cs * inv_a0;
  filter->b2 = inv_a0;
  filter->a1 = filter->b1;
  filter->a2 = (1.0f - alpha) * inv_a0;

  filter->d1 = 0.0f;
  filter->d2 = 0.0f;
}

float filter_notch_apply(filter_notch_t *filter, float input) {
  if (filter == NULL) {
    return input;
  }

  float output = filter->b0 * input + filter->d1;
  filter->d1 = filter->b1 * input - filter->a1 * output + filter->d2;
  filter->d2 = filter->b2 * input - filter->a2 * output;

  return output;
}

void filter_notch_reset(filter_notch_t *filter, float initial_val) {
  if (filter == NULL) {
    return;
  }
  filter->d1 = (filter->b1 + filter->b2 - filter->a1 - filter->a2) * initial_val;
  filter->d2 = (filter->b2 - filter->a2) * initial_val;
}

/**
 * @file    filter_pt1.h
 * @brief   First-order lowpass inertial filter (PT1) for high-rate gyro and accel signals.
 * @details Group delay tau = 1 / (2 * PI * fc).
 *          Designed for zero dynamic memory allocation and Cortex-M4F single-precision FPU.
 */

#ifndef FILTER_PT1_H
#define FILTER_PT1_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  float state;           /**< Filter internal state y[k-1] */
  float alpha;           /**< Discrete smoothing coefficient in [0, 1] */
  float cutoff_freq_hz;  /**< Configured cutoff frequency in Hz */
} filter_pt1_t;

/**
 * @brief  Initialize a PT1 filter with fixed cutoff frequency and sampling rate.
 * @param  filter          Pointer to filter struct.
 * @param  cutoff_freq_hz  Cutoff frequency (-3dB) in Hz.
 * @param  sample_rate_hz  Sampling frequency in Hz.
 */
void filter_pt1_init(filter_pt1_t *filter, float cutoff_freq_hz, float sample_rate_hz);

/**
 * @brief  Update the PT1 filter cutoff frequency dynamically using true measured dt.
 * @param  filter          Pointer to filter struct.
 * @param  cutoff_freq_hz  Cutoff frequency in Hz.
 * @param  dt              Measured sampling period in seconds.
 */
void filter_pt1_update_cutoff(filter_pt1_t *filter, float cutoff_freq_hz, float dt);

/**
 * @brief  Apply the PT1 filter to a new sample.
 * @param  filter Pointer to filter struct.
 * @param  input  Raw incoming sample x[k].
 * @return Filtered output y[k].
 */
float filter_pt1_apply(filter_pt1_t *filter, float input);

/**
 * @brief  Reset the filter state to a specific value.
 */
void filter_pt1_reset(filter_pt1_t *filter, float initial_val);

#ifdef __cplusplus
}
#endif

#endif /* FILTER_PT1_H */

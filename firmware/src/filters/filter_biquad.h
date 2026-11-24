/**
 * @file    filter_biquad.h
 * @brief   Second-order IIR Butterworth filter in Transposed Direct Form II.
 * @details Transposed Direct Form II provides minimal roundoff noise and superior numerical
 *          stability on single-precision 32-bit floating point hardware compared to standard DF-II.
 */

#ifndef FILTER_BIQUAD_H
#define FILTER_BIQUAD_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  /* Normalized filter coefficients (a0 normalized to 1.0) */
  float b0;
  float b1;
  float b2;
  float a1;
  float a2;

  /* State variables in Transposed Direct Form II */
  float d1;
  float d2;
} filter_biquad_t;

/**
 * @brief  Initialize a 2nd-order Butterworth lowpass filter.
 * @param  filter          Pointer to biquad filter struct.
 * @param  cutoff_freq_hz  Cutoff frequency (-3dB) in Hz.
 * @param  sample_rate_hz  Sampling frequency in Hz.
 */
void filter_biquad_init_lowpass(filter_biquad_t *filter, float cutoff_freq_hz, float sample_rate_hz);

/**
 * @brief  Apply the biquad filter to a new sample.
 * @param  filter Pointer to biquad filter struct.
 * @param  input  Raw incoming sample x[k].
 * @return Filtered output y[k].
 */
float filter_biquad_apply(filter_biquad_t *filter, float input);

/**
 * @brief  Reset the biquad filter delay states to match a constant DC input value.
 */
void filter_biquad_reset(filter_biquad_t *filter, float initial_val);

#ifdef __cplusplus
}
#endif

#endif /* FILTER_BIQUAD_H */

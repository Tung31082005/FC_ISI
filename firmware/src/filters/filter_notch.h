/**
 * @file    filter_notch.h
 * @brief   Digital notch (band-stop) filter for motor blade vibration rejection.
 * @details Implemented in Transposed Direct Form II.
 */

#ifndef FILTER_NOTCH_H
#define FILTER_NOTCH_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  float b0;
  float b1;
  float b2;
  float a1;
  float a2;

  float d1;
  float d2;

  float center_freq_hz;
  float q_factor;
} filter_notch_t;

/**
 * @brief  Initialize a digital notch filter.
 * @param  filter          Pointer to notch filter struct.
 * @param  center_freq_hz  Notch center frequency to reject in Hz (e.g., 180.0f).
 * @param  q_factor        Quality factor Q (typically 2.0f - 4.0f; higher = narrower notch).
 * @param  sample_rate_hz  Sampling frequency in Hz (typically 1000.0f).
 */
void filter_notch_init(filter_notch_t *filter, float center_freq_hz, float q_factor, float sample_rate_hz);

/**
 * @brief  Apply the notch filter to a new sample.
 * @param  filter Pointer to notch filter struct.
 * @param  input  Raw incoming sample x[k].
 * @return Filtered output y[k].
 */
float filter_notch_apply(filter_notch_t *filter, float input);

/**
 * @brief  Reset notch filter delay states to match a constant DC input value.
 */
void filter_notch_reset(filter_notch_t *filter, float initial_val);

#ifdef __cplusplus
}
#endif

#endif /* FILTER_NOTCH_H */

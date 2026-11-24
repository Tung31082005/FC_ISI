/**
 * @file    filter_median.c
 * @brief   Implementation of 5-sample sliding window median filter.
 */

#include "filter_median.h"
#include <string.h>

void filter_median5_init(filter_median5_t *filter) {
  if (filter == NULL) {
    return;
  }
  for (uint8_t i = 0; i < FILTER_MEDIAN5_WINDOW_SIZE; i++) {
    filter->buffer[i] = 0.0f;
  }
  filter->index = 0;
  filter->count = 0;
}

float filter_median5_apply(filter_median5_t *filter, float input) {
  if (filter == NULL) {
    return input;
  }

  /* Insert new sample into circular buffer */
  filter->buffer[filter->index] = input;
  filter->index = (filter->index + 1) % FILTER_MEDIAN5_WINDOW_SIZE;
  if (filter->count < FILTER_MEDIAN5_WINDOW_SIZE) {
    filter->count++;
  }

  /* Copy active samples to local sorting buffer */
  float sorted[FILTER_MEDIAN5_WINDOW_SIZE];
  uint8_t n = filter->count;
  for (uint8_t i = 0; i < n; i++) {
    sorted[i] = filter->buffer[i];
  }

  /* Insertion sort on small array (n <= 5) */
  for (uint8_t i = 1; i < n; i++) {
    float key = sorted[i];
    int32_t j = (int32_t)i - 1;
    while (j >= 0 && sorted[j] > key) {
      sorted[j + 1] = sorted[j];
      j--;
    }
    sorted[j + 1] = key;
  }

  /* Return middle element */
  return sorted[n / 2];
}

void filter_median5_reset(filter_median5_t *filter) {
  filter_median5_init(filter);
}

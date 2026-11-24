/**
 * @file    filter_median.h
 * @brief   Five-sample median filter for barometric altitude spike rejection.
 */

#ifndef FILTER_MEDIAN_H
#define FILTER_MEDIAN_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FILTER_MEDIAN5_WINDOW_SIZE 5

typedef struct {
  float buffer[FILTER_MEDIAN5_WINDOW_SIZE];
  uint8_t index;
  uint8_t count;
} filter_median5_t;

/**
 * @brief  Initialize the 5-sample median filter.
 */
void filter_median5_init(filter_median5_t *filter);

/**
 * @brief  Apply the median filter to a new sample.
 * @param  filter Pointer to median filter struct.
 * @param  input  New incoming measurement.
 * @return Median value of the sliding window.
 */
float filter_median5_apply(filter_median5_t *filter, float input);

/**
 * @brief  Reset the median filter sliding window.
 */
void filter_median5_reset(filter_median5_t *filter);

#ifdef __cplusplus
}
#endif

#endif /* FILTER_MEDIAN_H */

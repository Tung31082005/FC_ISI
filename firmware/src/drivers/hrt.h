/**
 * @file    hrt.h
 * @brief   High Resolution Hardware Timer (1 MHz / 1 µs precision) backed by ARM DWT.
 *
 * Microsecond timebase with zero cumulative drift on STM32F427 (168 MHz).
 * Replaces coarse RTOS tick timestamps with true sub-microsecond physical timing.
 */

#ifndef HRT_H
#define HRT_H

#include "ch.h"
#include "hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  Initializes the High-Resolution Hardware Timer.
 */
void hrt_init(void);

/**
 * @brief  Returns monotonic 32-bit microsecond timestamp.
 */
uint32_t hrt_micros(void);

/**
 * @brief  Returns monotonic 64-bit microsecond timestamp (never wraps in human lifetime).
 */
uint64_t hrt_micros64(void);

/**
 * @brief  ISR-safe microsecond timestamp capture function.
 */
uint32_t hrt_micros_isr(void);

#ifdef __cplusplus
}
#endif

#endif /* HRT_H */

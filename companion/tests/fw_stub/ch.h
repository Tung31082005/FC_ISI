/* Minimal ChibiOS stub to unit-test firmware/src/comms/imu_stream.c on the host. */
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
typedef uint32_t systime_t;
typedef uint32_t sysinterval_t;
extern systime_t stub_now_ms;
#define TIME_MS2I(ms) ((sysinterval_t)(ms))
#define NORMALPRIO 128
#define THD_WORKING_AREA(n, s) uint8_t n[s]
#define THD_FUNCTION(n, a) void n(void *a)
static inline systime_t chVTGetSystemTimeX(void) { return stub_now_ms; }
static inline sysinterval_t chTimeDiffX(systime_t a, systime_t b) { return b - a; }
static inline void chRegSetThreadName(const char *n) { (void)n; }
void stub_sleep_ms(uint32_t ms);
#define chThdSleepMilliseconds(ms) stub_sleep_ms(ms)
void *chThdCreateStatic(void *wa, size_t sz, int prio, void (*fn)(void *), void *arg);

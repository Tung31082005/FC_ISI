/**
 * @file    hrt.c
 * @brief   High Resolution Hardware Timer implementation using ARM Cortex-M4 DWT.
 *
 * Clock reference: STM32F427 SYSCLK = 168 MHz (168 cycles per microsecond).
 */

#include "hrt.h"

/*
 * 168 cycles per 1 microsecond at 168 MHz SYSCLK
 */
#define HRT_CYCLES_PER_US           168U

static volatile uint64_t hrt_accum_us = 0;
static volatile uint32_t hrt_last_cyccnt = 0;
static volatile uint32_t hrt_remainder_cycles = 0;

void hrt_init(void) {
  /* Enable Cortex-M4 DWT Cycle Counter */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  hrt_last_cyccnt = DWT->CYCCNT;
  hrt_remainder_cycles = 0;
  hrt_accum_us = 0;
}

uint64_t hrt_micros64(void) {
  chSysLock();
  uint32_t now = DWT->CYCCNT;
  uint32_t delta_cycles = now - hrt_last_cyccnt;
  hrt_last_cyccnt = now;

  uint32_t total = delta_cycles + hrt_remainder_cycles;
  uint32_t delta_us = total / HRT_CYCLES_PER_US;
  hrt_remainder_cycles = total % HRT_CYCLES_PER_US;
  hrt_accum_us += (uint64_t)delta_us;
  uint64_t res = hrt_accum_us;
  chSysUnlock();

  return res;
}

uint32_t hrt_micros(void) {
  return (uint32_t)hrt_micros64();
}

uint32_t hrt_micros_isr(void) {
  osalSysLockFromISR();
  uint32_t now = DWT->CYCCNT;
  uint32_t delta_cycles = now - hrt_last_cyccnt;
  hrt_last_cyccnt = now;

  uint32_t total = delta_cycles + hrt_remainder_cycles;
  uint32_t delta_us = total / HRT_CYCLES_PER_US;
  hrt_remainder_cycles = total % HRT_CYCLES_PER_US;
  hrt_accum_us += (uint64_t)delta_us;
  uint32_t res = (uint32_t)hrt_accum_us;
  osalSysUnlockFromISR();

  return res;
}

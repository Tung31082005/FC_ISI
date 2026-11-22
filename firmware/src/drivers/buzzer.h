/**
 * @file    buzzer.h
 * @brief   Piezo Buzzer / Alarm Driver for Pixhawk 2.4.8 (STM32F427VIT6).
 *          Drives pin PA15 (TIM2_CH1) via ChibiOS PWM driver PWMD2.
 *          Generates musical tones and pre-defined UAV status tunes
 *          asynchronously using a dedicated lightweight background thread.
 */

#ifndef BUZZER_H
#define BUZZER_H

#include "ch.h"
#include "hal.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Pre-defined UAV Flight and Notification Tunes.
 */
typedef enum {
  BUZZER_TUNE_NONE = 0,
  BUZZER_TUNE_STARTUP,      /* Ascending power-on chirp (C5-E5-G5-C6) */
  BUZZER_TUNE_ARMED,        /* Motors armed high warning (G5 -> C6) */
  BUZZER_TUNE_DISARMED,     /* Motors disarmed descending tone (C6 -> G5) */
  BUZZER_TUNE_READY,        /* Safety unlocked, ready to arm (E5 -> G5) */
  BUZZER_TUNE_ERROR,        /* Pre-arm / hardware error low buzz (400Hz x3) */
  BUZZER_TUNE_BATTERY_LOW,  /* Urgent battery low alert (2400Hz pulse) */
  BUZZER_TUNE_BEEP,         /* Short user feedback chirp (2000Hz 50ms) */
  BUZZER_TUNE_MAX
} buzzer_tune_t;

/**
 * @brief Musical Note Structure (Frequency in Hz, Duration in milliseconds).
 */
typedef struct {
  uint16_t freq_hz;     /* Frequency in Hz (0 = silent pause) */
  uint16_t duration_ms; /* Duration of tone in ms */
  uint16_t pause_ms;    /* Silent pause after tone in ms */
} buzzer_note_t;

/**
 * @brief Public API Functions
 */
void buzzer_init(void);
void buzzer_play_tone(uint16_t freq_hz, uint16_t duration_ms);
void buzzer_play_tune(buzzer_tune_t tune);
void buzzer_stop(void);
bool buzzer_is_playing(void);
const char *buzzer_get_tune_name(buzzer_tune_t tune);

#ifdef __cplusplus
}
#endif

#endif /* BUZZER_H */

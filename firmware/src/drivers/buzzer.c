/**
 * @file    buzzer.c
 * @brief   Piezo Buzzer / Alarm Driver implementation for Pixhawk 2.4.8.
 *          Drives pin PA15 (TIM2_CH1) via STM32 TIM2 hardware PWM.
 */

#include "buzzer.h"
#include "board.h"
#include <string.h>

/*
 * PWM2 Configuration for TIM2 (ALARM / PA15):
 * - Frequency: 1,000,000 Hz (1 tick = 1 microsecond)
 * - Default Period: 1000 ticks (1000 Hz)
 * - Channel 0: TIM2_CH1 (PA15 = ALARM)
 */
static const PWMConfig pwm2_cfg = {
  .frequency = 1000000,
  .period    = 1000,
  .callback  = NULL,
  .channels  = {
    {PWM_OUTPUT_ACTIVE_HIGH, NULL}, /* CH1: PA15 */
    {PWM_OUTPUT_DISABLED,    NULL},
    {PWM_OUTPUT_DISABLED,    NULL},
    {PWM_OUTPUT_DISABLED,    NULL}
  },
  .cr2       = 0
};

/*
 * Pre-composed UAV Tunes
 */
static const buzzer_note_t tune_startup[] = {
  {523, 80,  20}, /* C5 */
  {659, 80,  20}, /* E5 */
  {784, 80,  20}, /* G5 */
  {1047, 150, 0}, /* C6 */
  {0, 0, 0}
};

static const buzzer_note_t tune_armed[] = {
  {784, 100, 30}, /* G5 */
  {1047, 250, 0}, /* C6 */
  {0, 0, 0}
};

static const buzzer_note_t tune_disarmed[] = {
  {1047, 100, 30}, /* C6 */
  {784,  250,  0}, /* G5 */
  {0, 0, 0}
};

static const buzzer_note_t tune_ready[] = {
  {659, 80, 40},  /* E5 */
  {784, 100, 0},  /* G5 */
  {0, 0, 0}
};

static const buzzer_note_t tune_error[] = {
  {400, 150, 50},
  {400, 150, 50},
  {400, 200, 0},
  {0, 0, 0}
};

static const buzzer_note_t tune_battery_low[] = {
  {2400, 100, 60},
  {2400, 100, 60},
  {2400, 100, 0},
  {0, 0, 0}
};

static const buzzer_note_t tune_beep[] = {
  {2000, 50, 0},
  {0, 0, 0}
};

/*
 * Thread and State Variables
 */
static THD_WORKING_AREA(waBuzzerThread, 512);
static thread_t *buzzer_thd = NULL;
static binary_semaphore_t tune_sem;
static volatile buzzer_tune_t active_tune = BUZZER_TUNE_NONE;
static volatile uint16_t custom_tone_freq = 0;
static volatile uint16_t custom_tone_dur = 0;
static volatile bool custom_tone_pending = false;
static volatile bool is_playing = false;
static bool driver_initialized = false;

static void buzzer_hw_tone(uint16_t freq_hz) {
  if (freq_hz == 0) {
    pwmDisableChannel(&PWMD2, 0);
  } else {
    /* Clamp frequency between 20 Hz and 20,000 Hz to prevent period calculation overflow/underflow */
    if (freq_hz < 20U) freq_hz = 20U;
    if (freq_hz > 20000U) freq_hz = 20000U;

    pwmcnt_t period = (pwmcnt_t)(1000000UL / (uint32_t)freq_hz);
    if (period < 2U) period = 2U;

    pwmChangePeriod(&PWMD2, period);
    pwmEnableChannel(&PWMD2, 0, period / 2U); /* 50% duty square wave */
  }
}

static void buzzer_hw_stop(void) {
  pwmDisableChannel(&PWMD2, 0);
}

static const buzzer_note_t *get_tune_notes(buzzer_tune_t tune) {
  switch (tune) {
    case BUZZER_TUNE_STARTUP:     return tune_startup;
    case BUZZER_TUNE_ARMED:       return tune_armed;
    case BUZZER_TUNE_DISARMED:    return tune_disarmed;
    case BUZZER_TUNE_READY:       return tune_ready;
    case BUZZER_TUNE_ERROR:       return tune_error;
    case BUZZER_TUNE_BATTERY_LOW: return tune_battery_low;
    case BUZZER_TUNE_BEEP:        return tune_beep;
    default:                      return NULL;
  }
}

/*
 * Dedicated Background Tone Player Thread
 */
static THD_FUNCTION(BuzzerThread, arg) {
  (void)arg;
  chRegSetThreadName("Buzzer");

  while (!chThdShouldTerminateX()) {
    /* Wait until a tune or tone is requested */
    chBSemWait(&tune_sem);

    if (custom_tone_pending) {
      uint16_t freq = custom_tone_freq;
      uint16_t dur  = custom_tone_dur;
      custom_tone_pending = false;
      is_playing = true;
      buzzer_hw_tone(freq);
      chThdSleepMilliseconds(dur);
      buzzer_hw_stop();
      is_playing = false;
      continue;
    }

    buzzer_tune_t cur_tune = active_tune;
    const buzzer_note_t *notes = get_tune_notes(cur_tune);

    if (notes != NULL) {
      is_playing = true;
      size_t idx = 0;

      while (notes[idx].freq_hz > 0 || notes[idx].duration_ms > 0) {
        /* Check if a newer tune interrupted */
        if (active_tune != cur_tune) {
          break;
        }

        /* Play current note */
        buzzer_hw_tone(notes[idx].freq_hz);
        chThdSleepMilliseconds(notes[idx].duration_ms);

        /* Silence during pause */
        buzzer_hw_stop();
        if (notes[idx].pause_ms > 0) {
          chThdSleepMilliseconds(notes[idx].pause_ms);
        }

        idx++;
      }

      buzzer_hw_stop();
      is_playing = false;
    }
  }
}

void buzzer_init(void) {
  if (driver_initialized) {
    return;
  }

  /* Start PWMD2 */
  pwmStart(&PWMD2, &pwm2_cfg);

  /* Ensure output is completely silenced / idle low */
  buzzer_hw_stop();

  /* Initialize semaphore and start background player thread */
  chBSemObjectInit(&tune_sem, true);
  buzzer_thd = chThdCreateStatic(waBuzzerThread, sizeof(waBuzzerThread),
                                 NORMALPRIO - 3, BuzzerThread, NULL);

  driver_initialized = true;
}

void buzzer_play_tone(uint16_t freq_hz, uint16_t duration_ms) {
  if (!driver_initialized) return;

  /* Dispatch non-blocking to BuzzerThread so main/IWDG never stalls */
  active_tune = BUZZER_TUNE_NONE;
  custom_tone_freq = freq_hz;
  custom_tone_dur  = duration_ms;
  custom_tone_pending = true;
  chBSemSignal(&tune_sem);
}

void buzzer_play_tune(buzzer_tune_t tune) {
  if (!driver_initialized || tune == BUZZER_TUNE_NONE || tune >= BUZZER_TUNE_MAX) {
    return;
  }

  custom_tone_pending = false;
  active_tune = tune;
  chBSemSignal(&tune_sem);
}

void buzzer_stop(void) {
  active_tune = BUZZER_TUNE_NONE;
  buzzer_hw_stop();
  is_playing = false;
}

bool buzzer_is_playing(void) {
  return is_playing;
}

const char *buzzer_get_tune_name(buzzer_tune_t tune) {
  switch (tune) {
    case BUZZER_TUNE_STARTUP:     return "STARTUP";
    case BUZZER_TUNE_ARMED:       return "ARMED";
    case BUZZER_TUNE_DISARMED:    return "DISARMED";
    case BUZZER_TUNE_READY:       return "READY";
    case BUZZER_TUNE_ERROR:       return "ERROR";
    case BUZZER_TUNE_BATTERY_LOW: return "BATTERY_LOW";
    case BUZZER_TUNE_BEEP:        return "BEEP";
    default:                      return "NONE";
  }
}

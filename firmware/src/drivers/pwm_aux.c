/**
 * @file    pwm_aux.c
 * @brief   Direct Hardware PWM Driver for AUX OUT 1-6 using STM32F427 TIM1 & TIM4.
 *          AUX 1-4: PE14, PE13, PE11, PE9 (TIM1 @ 400Hz or 50Hz)
 *          AUX 5-6: PD13, PD14 (TIM4 @ 50Hz)
 */

#include "pwm_aux.h"
#include "board.h"
#include <string.h>

/*
 * PWM1 Configuration for TIM1 (AUX OUT 1-4):
 * - Frequency: 1,000,000 Hz (1 tick = 1 microsecond)
 * - Period: 2500 ticks = 2.5 ms (400 Hz standard fast ESC rate)
 * - Channel 0: TIM1_CH1 (PE9  = AUX 4)
 * - Channel 1: TIM1_CH2 (PE11 = AUX 3)
 * - Channel 2: TIM1_CH3 (PE13 = AUX 2)
 * - Channel 3: TIM1_CH4 (PE14 = AUX 1)
 */
static const PWMConfig pwm1_cfg = {
  .frequency = 1000000,
  .period    = 2500,
  .callback  = NULL,
  .channels  = {
    {PWM_OUTPUT_ACTIVE_HIGH, NULL}, /* CH1: AUX 4 */
    {PWM_OUTPUT_ACTIVE_HIGH, NULL}, /* CH2: AUX 3 */
    {PWM_OUTPUT_ACTIVE_HIGH, NULL}, /* CH3: AUX 2 */
    {PWM_OUTPUT_ACTIVE_HIGH, NULL}  /* CH4: AUX 1 */
  },
  .cr2       = 0,
  .bdtr      = 0
};

/*
 * PWM4 Configuration for TIM4 (AUX OUT 5-6):
 * - Frequency: 1,000,000 Hz (1 tick = 1 microsecond)
 * - Period: 20000 ticks = 20 ms (50 Hz standard servo rate)
 * - Channel 0: PD12 (disabled)
 * - Channel 1: TIM4_CH2 (PD13 = AUX 5)
 * - Channel 2: TIM4_CH3 (PD14 = AUX 6)
 * - Channel 3: PD15 (disabled, used for MPU6000 DRDY)
 */
static const PWMConfig pwm4_cfg = {
  .frequency = 1000000,
  .period    = 20000,
  .callback  = NULL,
  .channels  = {
    {PWM_OUTPUT_DISABLED,    NULL},
    {PWM_OUTPUT_ACTIVE_HIGH, NULL}, /* CH2: AUX 5 */
    {PWM_OUTPUT_ACTIVE_HIGH, NULL}, /* CH3: AUX 6 */
    {PWM_OUTPUT_DISABLED,    NULL}
  },
  .cr2       = 0
};

static uint16_t current_pulses[PWM_AUX_CHANNELS];
static bool gpio_override[PWM_AUX_CHANNELS];

void pwm_aux_init(void) {
  memset(current_pulses, 0, sizeof(current_pulses));
  memset(gpio_override, 0, sizeof(gpio_override));

  /* Start PWM drivers */
  pwmStart(&PWMD1, &pwm1_cfg);
  pwmStart(&PWMD4, &pwm4_cfg);

  /* Set all to disarmed idle */
  pwm_aux_disarm_all();
}

void pwm_aux_set_pulse(uint8_t channel, uint16_t pulse_us) {
  if (channel == 0 || channel > PWM_AUX_CHANNELS) {
    return;
  }

  if (gpio_override[channel - 1]) {
    return;
  }

  /* Clamp between disarmed and max limit */
  if (pulse_us > PWM_AUX_MAX_US) {
    pulse_us = PWM_AUX_MAX_US;
  }

  current_pulses[channel - 1] = pulse_us;

  switch (channel) {
    case 1: /* AUX 1 -> PE14 (TIM1_CH4 -> index 3) */
      pwmEnableChannel(&PWMD1, 3, pulse_us);
      break;
    case 2: /* AUX 2 -> PE13 (TIM1_CH3 -> index 2) */
      pwmEnableChannel(&PWMD1, 2, pulse_us);
      break;
    case 3: /* AUX 3 -> PE11 (TIM1_CH2 -> index 1) */
      pwmEnableChannel(&PWMD1, 1, pulse_us);
      break;
    case 4: /* AUX 4 -> PE9  (TIM1_CH1 -> index 0) */
      pwmEnableChannel(&PWMD1, 0, pulse_us);
      break;
    case 5: /* AUX 5 -> PD13 (TIM4_CH2 -> index 1) */
      pwmEnableChannel(&PWMD4, 1, pulse_us);
      break;
    case 6: /* AUX 6 -> PD14 (TIM4_CH3 -> index 2) */
      pwmEnableChannel(&PWMD4, 2, pulse_us);
      break;
    default:
      break;
  }
}

void pwm_aux_set_throttle(uint8_t channel, float throttle_0_to_1) {
  if (throttle_0_to_1 < 0.0f) {
    throttle_0_to_1 = 0.0f;
  } else if (throttle_0_to_1 > 1.0f) {
    throttle_0_to_1 = 1.0f;
  }

  uint16_t pulse = (uint16_t)(PWM_AUX_MIN_US + throttle_0_to_1 * (PWM_AUX_MAX_US - PWM_AUX_MIN_US));
  pwm_aux_set_pulse(channel, pulse);
}

void pwm_aux_disarm_all(void) {
  for (uint8_t ch = 1; ch <= PWM_AUX_CHANNELS; ch++) {
    pwm_aux_set_pulse(ch, PWM_AUX_DISARMED_US);
  }
}

void pwm_aux_set_gpio_override(uint8_t channel, bool enable) {
  if (channel == 0 || channel > PWM_AUX_CHANNELS) {
    return;
  }
  if (gpio_override[channel - 1] == enable) {
    return;
  }
  gpio_override[channel - 1] = enable;

  if (enable) {
    switch (channel) {
      case 1: pwmDisableChannel(&PWMD1, 3); palSetLineMode(LINE_AUX_OUT1, PAL_MODE_OUTPUT_PUSHPULL | PAL_STM32_OSPEED_HIGHEST); palClearLine(LINE_AUX_OUT1); break;
      case 2: pwmDisableChannel(&PWMD1, 2); palSetLineMode(LINE_AUX_OUT2, PAL_MODE_OUTPUT_PUSHPULL | PAL_STM32_OSPEED_HIGHEST); palClearLine(LINE_AUX_OUT2); break;
      case 3: pwmDisableChannel(&PWMD1, 1); palSetLineMode(LINE_AUX_OUT3, PAL_MODE_OUTPUT_PUSHPULL | PAL_STM32_OSPEED_HIGHEST); palClearLine(LINE_AUX_OUT3); break;
      case 4: pwmDisableChannel(&PWMD1, 0); palSetLineMode(LINE_AUX_OUT4, PAL_MODE_OUTPUT_PUSHPULL | PAL_STM32_OSPEED_HIGHEST); palClearLine(LINE_AUX_OUT4); break;
      case 5: pwmDisableChannel(&PWMD4, 1); palSetLineMode(LINE_AUX_OUT5, PAL_MODE_OUTPUT_PUSHPULL | PAL_STM32_OSPEED_HIGHEST); palClearLine(LINE_AUX_OUT5); break;
      case 6: pwmDisableChannel(&PWMD4, 2); palSetLineMode(LINE_AUX_OUT6, PAL_MODE_OUTPUT_PUSHPULL | PAL_STM32_OSPEED_HIGHEST); palClearLine(LINE_AUX_OUT6); break;
      default: break;
    }
  } else {
    switch (channel) {
      case 1: palSetLineMode(LINE_AUX_OUT1, PAL_MODE_ALTERNATE(1) | PAL_STM32_OSPEED_HIGHEST); break;
      case 2: palSetLineMode(LINE_AUX_OUT2, PAL_MODE_ALTERNATE(1) | PAL_STM32_OSPEED_HIGHEST); break;
      case 3: palSetLineMode(LINE_AUX_OUT3, PAL_MODE_ALTERNATE(1) | PAL_STM32_OSPEED_HIGHEST); break;
      case 4: palSetLineMode(LINE_AUX_OUT4, PAL_MODE_ALTERNATE(1) | PAL_STM32_OSPEED_HIGHEST); break;
      case 5: palSetLineMode(LINE_AUX_OUT5, PAL_MODE_ALTERNATE(2) | PAL_STM32_OSPEED_HIGHEST); break;
      case 6: palSetLineMode(LINE_AUX_OUT6, PAL_MODE_ALTERNATE(2) | PAL_STM32_OSPEED_HIGHEST); break;
      default: break;
    }
    pwm_aux_set_pulse(channel, PWM_AUX_DISARMED_US);
  }
}

uint16_t pwm_aux_get_pulse(uint8_t channel) {
  if (channel >= 1 && channel <= PWM_AUX_CHANNELS) {
    return current_pulses[channel - 1];
  }
  return 0;
}

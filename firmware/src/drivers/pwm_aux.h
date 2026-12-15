/**
 * @file    pwm_aux.h
 * @brief   Direct Hardware PWM Driver for AUX OUT 1-6 using STM32F427 TIM1 & TIM4.
 */

#ifndef PWM_AUX_H
#define PWM_AUX_H

#include "ch.h"
#include "hal.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PWM_AUX_CHANNELS            6U

/* Standard PWM Limits (microseconds) */
#define PWM_AUX_MIN_US              1000U
#define PWM_AUX_MAX_US              2000U
#define PWM_AUX_DISARMED_US         900U

/*
 * Public API Functions
 */
void pwm_aux_init(void);
void pwm_aux_set_pulse(uint8_t channel, uint16_t pulse_us);
void pwm_aux_set_throttle(uint8_t channel, float throttle_0_to_1);
void pwm_aux_disarm_all(void);
void pwm_aux_set_gpio_override(uint8_t channel, bool enable);
uint16_t pwm_aux_get_pulse(uint8_t channel);

#ifdef __cplusplus
}
#endif

#endif /* PWM_AUX_H */

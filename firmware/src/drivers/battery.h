/**
 * @file    battery.h
 * @brief   Battery and Power Module Monitor Driver Header for Pixhawk 2.4.8.
 *          Measures battery voltage (PA2 / ADC1_IN2), current (PA3 / ADC1_IN3),
 *          and 5V power brick rail voltage (PA4 / ADC1_IN4) using STM32F427 ADC1.
 *          Provides LiPo cell auto-detection, low-pass PT1 noise filtering,
 *          coulomb counting (mAh capacity integration), and low-battery warnings.
 */

#ifndef BATTERY_H
#define BATTERY_H

#include "ch.h"
#include "hal.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Default Hardware Calibration Constants (Standard 3DR / PM02 Power Module)
 */
#define BATT_VOLT_MULT_DEFAULT      10.177f   /* Voltage divider ratio (V/V) */
#define BATT_AMP_PERVLT_DEFAULT     36.364f   /* Current sensitivity (Amps/Volt) */
#define BATT_AMP_OFFSET_DEFAULT     0.0f      /* Zero-current offset voltage (V) */
#define BATT_VREF                   3.30f     /* STM32 ADC Reference Voltage (V) */
#define BATT_ADC_MAX_COUNTS         4095.0f   /* 12-bit ADC max value */
#define BATT_V5V_DIVIDER            2.0f      /* 10k/10k onboard divider on VDD_5V_SENS */

/*
 * Voltage Thresholds & Failsafe Limits
 */
#define BATT_MIN_DETECT_VOLT        8.5f      /* Below 8.5V = Floating noise / USB power only */
#define BATT_CELL_WARN_VOLT         3.50f     /* Low battery warning (< 3.50V / cell) */
#define BATT_CELL_CRIT_VOLT         3.35f     /* Critical battery failsafe (< 3.35V / cell) */

/*
 * Battery Health & Connection Status
 */
typedef enum {
  BATTERY_STATUS_DISCONNECTED = 0,  /* USB power only, LiPo not connected */
  BATTERY_STATUS_OK,                /* LiPo connected, normal voltage */
  BATTERY_STATUS_WARNING,           /* Low battery warning */
  BATTERY_STATUS_CRITICAL           /* Critical battery failsafe */
} battery_status_t;

/*
 * Atomic Battery Data Snapshot
 */
typedef struct {
  battery_status_t  status;
  bool              connected;          /* true if LiPo pack is connected */
  float             voltage_v;          /* Filtered total battery pack voltage (V) */
  float             current_a;          /* Filtered discharge current (A) */
  float             vdd_5v;             /* Filtered 5V power rail voltage (V) */
  float             cell_voltage_v;     /* Average voltage per cell (V) */
  uint8_t           cell_count;         /* Auto-detected cell count (3, 4, 6, etc.) */
  uint8_t           percentage;         /* Estimated State of Charge (0..100%) */
  float             mah_consumed;       /* Integrated consumed capacity (mAh) */
  uint16_t          raw_adc_volt;       /* Raw 12-bit ADC value (PA2) */
  uint16_t          raw_adc_curr;       /* Raw 12-bit ADC value (PA3) */
  uint16_t          raw_adc_5v;         /* Raw 12-bit ADC value (PA4) */
} battery_data_t;

/*
 * Public API Functions
 */
bool battery_init(void);
void battery_get_data(battery_data_t *out);
bool battery_is_connected(void);
bool battery_is_low(void);
bool battery_is_critical(void);
const char *battery_get_status_name(battery_status_t status);

#ifdef __cplusplus
}
#endif

#endif /* BATTERY_H */

/**
 * @file    battery.c
 * @brief   Battery and Power Module Monitor Driver Implementation.
 *          Performs DMA-driven ADC1 conversions on STM32F427 (PA2, PA3, PA4).
 */

#include "battery.h"
#include "param_mgr.h"
#include <string.h>

#define BATTERY_NUM_CHANNELS        3U
#define BATTERY_BUF_DEPTH           8U

/*
 * ADC Sample Buffer (Aligned for 32-bit DMA transfers)
 */
static adcsample_t adc_samples[BATTERY_NUM_CHANNELS * BATTERY_BUF_DEPTH] __attribute__((aligned(4)));

/*
 * ChibiOS ADC Conversion Group Configuration for STM32F427:
 * - Mode: Linear buffer (8 samples per channel, software triggered)
 * - Channels in sequence:
 *   1. ADC_CHANNEL_IN2 (PA2 / BATT_VOLTAGE_SENS)
 *   2. ADC_CHANNEL_IN3 (PA3 / BATT_CURRENT_SENS)
 *   3. ADC_CHANNEL_IN4 (PA4 / VDD_5V_SENS)
 * - Sample time: 56 ADC cycles per channel (settles 10k impedance)
 */
static const ADCConversionGroup adc_battery_grp = {
  .circular     = FALSE,
  .num_channels = BATTERY_NUM_CHANNELS,
  .end_cb       = NULL,
  .error_cb     = NULL,
  .cr1          = 0,
  .cr2          = ADC_CR2_SWSTART,
  .smpr1        = 0,
  .smpr2        = ADC_SMPR2_SMP_AN2(ADC_SAMPLE_56) |
                  ADC_SMPR2_SMP_AN3(ADC_SAMPLE_56) |
                  ADC_SMPR2_SMP_AN4(ADC_SAMPLE_56),
  .htr          = 0,
  .ltr          = 0,
  .sqr1         = ADC_SQR1_NUM_CH(BATTERY_NUM_CHANNELS),
  .sqr2         = 0,
  .sqr3         = ADC_SQR3_SQ1_N(ADC_CHANNEL_IN2) |
                  ADC_SQR3_SQ2_N(ADC_CHANNEL_IN3) |
                  ADC_SQR3_SQ3_N(ADC_CHANNEL_IN4)
};

static mutex_t        battery_mutex;
static battery_data_t battery_data;
static bool           is_initialized = false;

/*
 * Estimate LiPo State of Charge percentage from per-cell resting voltage
 */
static uint8_t calculate_lipo_percentage(float cell_v) {
  if (cell_v >= 4.20f) return 100U;
  if (cell_v <= 3.30f) return 0U;

  /* Piecewise linear approximation of standard LiPo discharge curve */
  if (cell_v >= 4.10f) return (uint8_t)(90.0f + (cell_v - 4.10f) * 100.0f);
  if (cell_v >= 4.00f) return (uint8_t)(80.0f + (cell_v - 4.00f) * 100.0f);
  if (cell_v >= 3.90f) return (uint8_t)(70.0f + (cell_v - 3.90f) * 100.0f);
  if (cell_v >= 3.83f) return (uint8_t)(60.0f + (cell_v - 3.83f) * 142.8f);
  if (cell_v >= 3.78f) return (uint8_t)(45.0f + (cell_v - 3.78f) * 300.0f);
  if (cell_v >= 3.74f) return (uint8_t)(30.0f + (cell_v - 3.74f) * 375.0f);
  if (cell_v >= 3.70f) return (uint8_t)(20.0f + (cell_v - 3.70f) * 250.0f);
  if (cell_v >= 3.60f) return (uint8_t)(10.0f + (cell_v - 3.60f) * 100.0f);
  if (cell_v >= 3.50f) return (uint8_t)(5.0f  + (cell_v - 3.50f) * 50.0f);
  return (uint8_t)((cell_v - 3.30f) * 25.0f);
}

/*
 * Autonomous 20Hz Battery & Power Monitor Thread
 */
static THD_WORKING_AREA(waBatteryThread, 512);
static THD_FUNCTION(BatteryThread, arg) {
  (void)arg;
  chRegSetThreadName("battery_mon");

  float   filt_volt = 0.0f;
  float   filt_curr = 0.0f;
  float   filt_5v   = 5.0f;
  bool    first_run = true;
  uint8_t latched_cell_count = 0;
  systime_t prev_time = chVTGetSystemTime();

  while (true) {
    systime_t next_time = chTimeAddX(prev_time, TIME_MS2I(50));
    if (chTimeIsInRangeX(chVTGetSystemTime(), prev_time, next_time)) {
      chThdSleepUntilWindowed(prev_time, next_time);
      prev_time = next_time;
    } else {
      chThdSleepMilliseconds(1);
      prev_time = chVTGetSystemTime();
    }

    /* Perform synchronous ADC conversion across 8 samples */
    msg_t res = adcConvert(&ADCD1, &adc_battery_grp, adc_samples, BATTERY_BUF_DEPTH);
    if (res != MSG_OK) {
      continue;
    }

    /* Accumulate oversampled buffer */
    uint32_t sum_volt = 0;
    uint32_t sum_curr = 0;
    uint32_t sum_5v   = 0;

    for (size_t i = 0; i < BATTERY_BUF_DEPTH; i++) {
      sum_volt += adc_samples[i * BATTERY_NUM_CHANNELS + 0];
      sum_curr += adc_samples[i * BATTERY_NUM_CHANNELS + 1];
      sum_5v   += adc_samples[i * BATTERY_NUM_CHANNELS + 2];
    }

    uint16_t avg_volt = (uint16_t)(sum_volt / BATTERY_BUF_DEPTH);
    uint16_t avg_curr = (uint16_t)(sum_curr / BATTERY_BUF_DEPTH);
    uint16_t avg_5v   = (uint16_t)(sum_5v   / BATTERY_BUF_DEPTH);

    /* Convert to physical voltages */
    float v_pin   = ((float)avg_volt * BATT_VREF) / BATT_ADC_MAX_COUNTS;
    float i_pin   = ((float)avg_curr * BATT_VREF) / BATT_ADC_MAX_COUNTS;
    float v5v_pin = ((float)avg_5v   * BATT_VREF) / BATT_ADC_MAX_COUNTS;

    float raw_voltage = v_pin * BATT_VOLT_MULT_DEFAULT;
    float raw_current = (i_pin - BATT_AMP_OFFSET_DEFAULT) * BATT_AMP_PERVLT_DEFAULT;
    if (raw_current < 0.0f) {
      raw_current = 0.0f;
    }
    float raw_5v = v5v_pin * BATT_V5V_DIVIDER;

    /* Low-pass PT1 Filter (Alpha = 0.25 at 20Hz ~ 1Hz cutoff) */
    if (first_run) {
      filt_volt = raw_voltage;
      filt_curr = raw_current;
      filt_5v   = raw_5v;
      first_run = false;
    } else {
      filt_volt += 0.25f * (raw_voltage - filt_volt);
      filt_curr += 0.25f * (raw_current - filt_curr);
      filt_5v   += 0.25f * (raw_5v      - filt_5v);
    }

    /* Integrate consumed capacity only when battery is connected */
    float delta_mah = (filt_curr * 0.0138889f);

    /* Hardware Power Brick Valid (PB5, Active LOW via LTC4417) */
    bool brick_valid  = (palReadLine(LINE_VDD_BRICK_VALID) == PAL_LOW);
    bool has_voltage  = (filt_volt >= BATT_MIN_DETECT_VOLT);
    bool is_connected = (brick_valid && filt_volt >= 5.0f) || has_voltage;

    chMtxLock(&battery_mutex);

    battery_data.vdd_5v       = filt_5v;
    battery_data.raw_adc_volt = avg_volt;
    battery_data.raw_adc_curr = avg_curr;
    battery_data.raw_adc_5v   = avg_5v;

    /* Cell detection and status classification */
    if (!is_connected) {
      /* Disconnected / USB power only / Floating pin */
      latched_cell_count          = 0;
      battery_data.connected      = false;
      battery_data.voltage_v      = 0.0f;
      battery_data.current_a      = 0.0f;
      battery_data.cell_count     = 0;
      battery_data.cell_voltage_v = 0.0f;
      battery_data.percentage     = 0;
      battery_data.status         = BATTERY_STATUS_DISCONNECTED;
    } else {
      battery_data.connected      = true;
      battery_data.voltage_v      = filt_volt;
      battery_data.current_a      = filt_curr;
      battery_data.mah_consumed  += delta_mah;

      /* Latch cell count upon initial connection so mid-flight discharge doesn't change it */
      if (latched_cell_count == 0) {
        if (filt_volt < 8.70f) {
          latched_cell_count = 2U; /* 2S (Nominal 7.4V, Max 8.4V) */
        } else if (filt_volt < 13.05f) {
          latched_cell_count = 3U; /* 3S (Nominal 11.1V, Max 12.6V) */
        } else if (filt_volt < 17.40f) {
          latched_cell_count = 4U; /* 4S (Nominal 14.8V, Max 16.8V) */
        } else if (filt_volt < 21.75f) {
          latched_cell_count = 5U; /* 5S (Nominal 18.5V, Max 21.0V) */
        } else if (filt_volt < 26.10f) {
          latched_cell_count = 6U; /* 6S (Nominal 22.2V, Max 25.2V) */
        } else {
          uint8_t cells = (uint8_t)((filt_volt / 4.15f) + 0.5f);
          if (cells < 1U) cells = 1U;
          if (cells > 8U) cells = 8U;
          latched_cell_count = cells;
        }
      }

      battery_data.cell_count     = latched_cell_count;
      battery_data.cell_voltage_v = filt_volt / (float)latched_cell_count;
      battery_data.percentage     = calculate_lipo_percentage(battery_data.cell_voltage_v);

      float warn_v = param_get(PARAM_BAT_WARN_VOLT);
      float crit_v = param_get(PARAM_BAT_CRIT_VOLT);
      if (warn_v < 3.0f) warn_v = BATT_CELL_WARN_VOLT;
      if (crit_v < 2.8f) crit_v = BATT_CELL_CRIT_VOLT;

      /* PARAM_BAT_*_VOLT can be configured as pack voltage (> 5V) or per-cell voltage (<= 5V).
       * Also enforce per-cell safety floor (BATT_CELL_CRIT_VOLT / BATT_CELL_WARN_VOLT) for 4S-6S packs. */
      bool is_crit = (crit_v > 5.0f)
                     ? (battery_data.voltage_v <= crit_v || battery_data.cell_voltage_v <= BATT_CELL_CRIT_VOLT)
                     : (battery_data.cell_voltage_v <= crit_v);
      bool is_warn = (warn_v > 5.0f)
                     ? (battery_data.voltage_v <= warn_v || battery_data.cell_voltage_v <= BATT_CELL_WARN_VOLT)
                     : (battery_data.cell_voltage_v <= warn_v);

      if (is_crit) {
        battery_data.status = BATTERY_STATUS_CRITICAL;
      } else if (is_warn) {
        battery_data.status = BATTERY_STATUS_WARNING;
      } else {
        battery_data.status = BATTERY_STATUS_OK;
      }
    }

    chMtxUnlock(&battery_mutex);
  }
}

bool battery_init(void) {
  chMtxObjectInit(&battery_mutex);
  memset(&battery_data, 0, sizeof(battery_data));
  battery_data.status = BATTERY_STATUS_DISCONNECTED;

  /* Start ChibiOS ADC1 peripheral driver */
  adcStart(&ADCD1, NULL);

  /* Start autonomous 20Hz monitoring thread */
  chThdCreateStatic(waBatteryThread, sizeof(waBatteryThread), NORMALPRIO - 1, BatteryThread, NULL);

  is_initialized = true;
  return true;
}

void battery_get_data(battery_data_t *out) {
  if (out != NULL) {
    chMtxLock(&battery_mutex);
    memcpy(out, &battery_data, sizeof(battery_data_t));
    chMtxUnlock(&battery_mutex);
  }
}

bool battery_is_connected(void) {
  chMtxLock(&battery_mutex);
  bool conn = battery_data.connected;
  chMtxUnlock(&battery_mutex);
  return conn;
}

bool battery_is_low(void) {
  chMtxLock(&battery_mutex);
  bool low = (battery_data.status == BATTERY_STATUS_WARNING) || (battery_data.status == BATTERY_STATUS_CRITICAL);
  chMtxUnlock(&battery_mutex);
  return low;
}

bool battery_is_critical(void) {
  chMtxLock(&battery_mutex);
  bool crit = (battery_data.status == BATTERY_STATUS_CRITICAL);
  chMtxUnlock(&battery_mutex);
  return crit;
}

const char *battery_get_status_name(battery_status_t status) {
  switch (status) {
    case BATTERY_STATUS_OK:           return "OK";
    case BATTERY_STATUS_WARNING:      return "LOW_BATTERY";
    case BATTERY_STATUS_CRITICAL:     return "CRITICAL";
    case BATTERY_STATUS_DISCONNECTED:
    default:                          return "NO_BATTERY";
  }
}

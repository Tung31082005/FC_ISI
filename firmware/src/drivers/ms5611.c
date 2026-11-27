/**
 * @file    ms5611.c
 * @brief   MS5611-01BA03 Barometric Pressure Sensor (SPI1) Driver Implementation.
 */

#include "ms5611.h"
#include "board.h"
#include "hrt.h"
#include "estimation/altitude/altitude_kf.h"
#include "filters/filter_median.h"
#include "filters/filter_pt1.h"
#include "safety/safety.h"
#include <string.h>
#include <math.h>

/*
 * SPI1 Configuration for MS5611 Barometer:
 * - Clock: APB2 (84MHz) / 8 = 10.5 MHz (Max rating is 20 MHz)
 * - Mode: SPI Mode 3 (CPOL=1, CPHA=1)
 * - Chip Select: PD7 (LINE_SPI1_CS_BARO)
 */
static const SPIConfig ms5611_spicfg = {
  .circular = false,
  .end_cb   = NULL,
  .ssport   = GPIOD,
  .sspad    = GPIOD_SPI1_CS_BARO,
  .cr1      = SPI_CR1_BR_1 |               /* Prescaler /8 -> 10.5 MHz */
              SPI_CR1_CPOL | SPI_CR1_CPHA,  /* Mode 3 */
  .cr2      = 0
};

/*
 * Stored calibration PROM parameters
 */
static ms5611_prom_t baro_prom;

/*
 * Ground reference pressure P0 in Pascals (calibrated at boot)
 */
static float ground_p0_pa = 101325.0f;

/*
 * Detected sensor hardware variant (MS5611 vs MS5607)
 */
static ms56xx_type_t baro_type = BARO_TYPE_UNKNOWN;

/*
 * MS5611 AN520 4-bit CRC Calculation and Validation.
 * Evaluates polynomial x^4 + x^1 + 1 across all 16 bytes of the 8 PROM words.
 */
bool ms5611_crc4_check(uint16_t *n_prom) {
  int cnt;
  unsigned int n_rem = 0;
  unsigned int crc_read;

  /* Save original C7 containing the embedded CRC in the lower 4 bits */
  crc_read = n_prom[7];

  /* Clear CRC nibble to 0 during CRC calculation per AN520 specification */
  n_prom[7] = (0xFF00U & n_prom[7]);

  for (cnt = 0; cnt < 16; cnt++) {
    /* Process alternating high and low bytes of each 16-bit PROM word */
    if (cnt % 2 == 1) {
      n_rem ^= (unsigned short)((n_prom[cnt >> 1]) & 0x00FFU);
    } else {
      n_rem ^= (unsigned short)(n_prom[cnt >> 1] >> 8);
    }

    for (uint8_t n_bit = 8; n_bit > 0; n_bit--) {
      if (n_rem & 0x8000U) {
        n_rem = (n_rem << 1) ^ 0x3000U;
      } else {
        n_rem = (n_rem << 1);
      }
    }
  }

  /* Extract final 4-bit remainder */
  n_rem = (0x000FU & (n_rem >> 12));

  /* Restore original C7 word */
  n_prom[7] = (uint16_t)crc_read;

  baro_prom.crc_read = (uint8_t)(crc_read & 0x000FU);
  baro_prom.crc_calc = (uint8_t)n_rem;

  return (n_rem == (crc_read & 0x000FU));
}

/*
 * Sends Hardware Reset command (0x1E) and waits 10ms for PROM reload.
 */
msg_t ms5611_reset(void) {
  uint8_t cmd = MS5611_CMD_RESET;

  spiAcquireBus(&SPID1);
  spiStart(&SPID1, &ms5611_spicfg);
  spiSelect(&SPID1);
  spiSend(&SPID1, 1, &cmd);
  spiUnselect(&SPID1);
  spiReleaseBus(&SPID1);

  /* Datasheet requires at least 2.8ms to reload calibration PROM */
  chThdSleepMilliseconds(10);

  return MSG_OK;
}

/*
 * Reads all 8 words of internal calibration PROM (0xA0 - 0xAE) and verifies CRC4.
 */
msg_t ms5611_read_prom(void) {
  memset(&baro_prom, 0, sizeof(baro_prom));

  bool all_zeros = true;
  bool all_ones = true;

  for (uint8_t i = 0; i < 8; i++) {
    uint8_t tx[3];
    uint8_t rx[3];

    memset(tx, 0, sizeof(tx));
    tx[0] = (uint8_t)(MS5611_CMD_PROM_READ_BASE + (i * 2U));

    spiAcquireBus(&SPID1);
    spiStart(&SPID1, &ms5611_spicfg);
    spiSelect(&SPID1);
    spiExchange(&SPID1, 3, tx, rx);
    spiUnselect(&SPID1);
    spiReleaseBus(&SPID1);

    uint16_t val = (uint16_t)(((uint16_t)rx[1] << 8) | rx[2]);
    baro_prom.c[i] = val;

    if (val != 0x0000U) {
      all_zeros = false;
    }
    if (val != 0xFFFFU) {
      all_ones = false;
    }
  }

  /* Physical connection sanity check: reject floating (0xFFFF) or dead (0x0000) bus */
  if (all_zeros || all_ones) {
    baro_prom.online = false;
    baro_prom.crc_valid = false;
    return MSG_RESET;
  }

  baro_prom.online = true;

  /* Check CRC4 integrity per AN520 */
  baro_prom.crc_valid = ms5611_crc4_check(baro_prom.c);
  if (!baro_prom.crc_valid) {
    return MSG_RESET;
  }

  /* Decode calibration coefficients C1 - C6 */
  baro_prom.sens_c1     = baro_prom.c[1];
  baro_prom.off_c2      = baro_prom.c[2];
  baro_prom.tcs_c3      = baro_prom.c[3];
  baro_prom.tco_c4      = baro_prom.c[4];
  baro_prom.tref_c5     = baro_prom.c[5];
  baro_prom.tempsens_c6 = baro_prom.c[6];

  return MSG_OK;
}

/*
 * High-level initialization sequence for MS5611 Barometer.
 */
msg_t ms5611_init(void) {
  /* Step 1: Ensure CS pin is pulled HIGH (de-asserted) initially */
  palSetLine(LINE_SPI1_CS_BARO);

  /* Step 2: Issue hardware reset */
  msg_t status = ms5611_reset();
  if (status != MSG_OK) {
    return status;
  }

  /* Step 3: Read PROM calibration words and verify CRC4 */
  return ms5611_read_prom();
}

/*
 * Returns read-only pointer to the decoded calibration structure.
 */
const ms5611_prom_t* ms5611_get_prom(void) {
  return &baro_prom;
}

/*
 * Sends convert Pressure command (0x48 - OSR 4096).
 */
msg_t ms5611_start_pressure_conversion(void) {
  uint8_t cmd = MS5611_CMD_CONVERT_D1_OSR4096;

  spiAcquireBus(&SPID1);
  spiStart(&SPID1, &ms5611_spicfg);
  spiSelect(&SPID1);
  spiSend(&SPID1, 1, &cmd);
  spiUnselect(&SPID1);
  spiReleaseBus(&SPID1);

  return MSG_OK;
}

/*
 * Sends convert Temperature command (0x58 - OSR 4096).
 */
msg_t ms5611_start_temperature_conversion(void) {
  uint8_t cmd = MS5611_CMD_CONVERT_D2_OSR4096;

  spiAcquireBus(&SPID1);
  spiStart(&SPID1, &ms5611_spicfg);
  spiSelect(&SPID1);
  spiSend(&SPID1, 1, &cmd);
  spiUnselect(&SPID1);
  spiReleaseBus(&SPID1);

  return MSG_OK;
}

/*
 * Reads 24-bit ADC result over SPI1 (Command 0x00).
 */
msg_t ms5611_read_adc(uint32_t *adc_val) {
  uint8_t tx[4] = { MS5611_CMD_ADC_READ, 0x00U, 0x00U, 0x00U };
  uint8_t rx[4];

  spiAcquireBus(&SPID1);
  spiStart(&SPID1, &ms5611_spicfg);
  spiSelect(&SPID1);
  spiExchange(&SPID1, 4, tx, rx);
  spiUnselect(&SPID1);
  spiReleaseBus(&SPID1);

  uint32_t val = ((uint32_t)rx[1] << 16) | ((uint32_t)rx[2] << 8) | (uint32_t)rx[3];
  *adc_val = val;

  /* Sanity check: 0x000000 or 0xFFFFFF indicates SPI read fault */
  if (val == 0x00000000U || val == 0x00FFFFFFU) {
    return MSG_RESET;
  }

  return MSG_OK;
}

/*
 * Executes 2nd-order temperature compensation and calculates P, T, altitude.
 * Supports runtime auto-detection between MS5611 and MS5607 hardware dies.
 */
void ms5611_calculate(uint32_t d1, uint32_t d2, ms5611_data_t *out) {
  /*
   * 1st Order Temperature Difference (identical for MS5611 and MS5607):
   * dT = D2 - C5 * 2^8
   */
  int32_t dt = (int32_t)d2 - ((int32_t)baro_prom.tref_c5 << 8);

  /* Actual Temperature: TEMP = 2000 + (dT * C6) / 2^23 (in 0.01 °C) */
  int64_t temp = 2000LL + (((int64_t)dt * (int64_t)baro_prom.tempsens_c6) >> 23);

  /*
   * Evaluate Offset & Sensitivity based on detected or tested model:
   *
   * MS5607: OFF = C2 * 2^17 + (C4 * dT) / 2^6, SENS = C1 * 2^16 + (C3 * dT) / 2^7
   * MS5611: OFF = C2 * 2^16 + (C4 * dT) / 2^7, SENS = C1 * 2^15 + (C3 * dT) / 2^8
   */
  int64_t off, sens;
  int64_t t2 = 0, off2 = 0, sens2 = 0;

  if (baro_type == BARO_TYPE_MS5607) {
    /* MS5607 Scaling */
    off  = ((int64_t)baro_prom.off_c2 << 17) + (((int64_t)baro_prom.tco_c4 * (int64_t)dt) >> 6);
    sens = ((int64_t)baro_prom.sens_c1 << 16) + (((int64_t)baro_prom.tcs_c3 * (int64_t)dt) >> 7);

    if (temp < 2000LL) {
      t2 = ((int64_t)dt * (int64_t)dt) >> 31;
      int64_t temp_diff = temp - 2000LL;
      int64_t temp_diff_sq = temp_diff * temp_diff;
      off2 = (61LL * temp_diff_sq) >> 4;
      sens2 = 2LL * temp_diff_sq;

      if (temp < -1500LL) {
        int64_t temp_diff_low = temp + 1500LL;
        int64_t temp_diff_low_sq = temp_diff_low * temp_diff_low;
        off2 += 15LL * temp_diff_low_sq;
        sens2 += 8LL * temp_diff_low_sq;
      }
    }
  } else {
    /* Default: MS5611 Scaling */
    off  = ((int64_t)baro_prom.off_c2 << 16) + (((int64_t)baro_prom.tco_c4 * (int64_t)dt) >> 7);
    sens = ((int64_t)baro_prom.sens_c1 << 15) + (((int64_t)baro_prom.tcs_c3 * (int64_t)dt) >> 8);

    if (temp < 2000LL) {
      t2 = ((int64_t)dt * (int64_t)dt) >> 31;
      int64_t temp_diff = temp - 2000LL;
      int64_t temp_diff_sq = temp_diff * temp_diff;
      off2 = (5LL * temp_diff_sq) >> 1;
      sens2 = (5LL * temp_diff_sq) >> 2;

      if (temp < -1500LL) {
        int64_t temp_diff_low = temp + 1500LL;
        int64_t temp_diff_low_sq = temp_diff_low * temp_diff_low;
        off2 += 7LL * temp_diff_low_sq;
        sens2 += (11LL * temp_diff_low_sq) >> 1;
      }
    }
  }

  temp -= t2;
  off  -= off2;
  sens -= sens2;

  /*
   * Temperature Compensated Pressure:
   * P = (((D1 * SENS) / 2^21) - OFF) / 2^15 (in 0.01 mbar = 1 Pa)
   */
  int64_t p = ((((int64_t)d1 * sens) >> 21) - off) >> 15;

  /*
   * PX4 Auto-Detection Check:
   * If evaluated as MS5611 but pressure is < 55,000 Pa (~550 hPa) at ground level,
   * the chip is mathematically confirmed to be an MS5607 clone!
   * Automatically switch to MS5607 and recalculate immediately.
   */
  if (baro_type == BARO_TYPE_UNKNOWN) {
    if (p < 55000LL) {
      baro_type = BARO_TYPE_MS5607;
      ms5611_calculate(d1, d2, out);
      return;
    } else {
      baro_type = BARO_TYPE_MS5611;
    }
  }

  out->model = baro_type;
  out->raw_d1 = d1;
  out->raw_d2 = d2;
  out->temperature_c = (float)temp / 100.0f;
  out->pressure_pa = (float)p;
  out->pressure_hpa = (float)p / 100.0f;
  out->timestamp_us = hrt_micros();
  out->healthy = true;

  /*
   * Hypsometric Barometric Altitude:
   * h = 44330 * (1 - (P / P0)^0.190295)
   */
  if (out->pressure_pa > 10000.0f && ground_p0_pa > 10000.0f) {
    out->altitude_m = 44330.0f * (1.0f - powf(out->pressure_pa / ground_p0_pa, 0.190294957f));
  } else {
    out->altitude_m = 0.0f;
    out->healthy = false;
  }
  out->sample_count   = 0;
}

/*
 * Returns the detected sensor model type.
 */
ms56xx_type_t ms5611_get_type(void) {
  return baro_type;
}

/*
 * Returns human-readable model name.
 */
const char* ms5611_get_type_name(void) {
  switch (baro_type) {
    case BARO_TYPE_MS5607:
      return "MS5607";
    case BARO_TYPE_MS5611:
      return "MS5611";
    default:
      return "DETECTING";
  }
}

/*
 * Sets ground reference pressure P0 in Pascals (default: 101325.0 Pa).
 */
void ms5611_set_ground_reference(float p0_pa) {
  if (p0_pa > 10000.0f && p0_pa < 120000.0f) {
    ground_p0_pa = p0_pa;
  }
}

/*
 * Gets current ground reference pressure P0 in Pascals.
 */
float ms5611_get_ground_reference(void) {
  return ground_p0_pa;
}

/*
 * Synchronously samples D1 and D2 (blocking ~20ms total), used for testing and calibration.
 */
msg_t ms5611_read_sync(ms5611_data_t *data) {
  if (!baro_prom.online || !baro_prom.crc_valid) {
    return MSG_RESET;
  }

  /* 1. Start Pressure Conversion (OSR 4096) */
  msg_t status = ms5611_start_pressure_conversion();
  if (status != MSG_OK) {
    return status;
  }

  /* 2. Wait for ADC conversion (OSR 4096 takes max 9.04 ms, wait 10 ms) */
  chThdSleepMilliseconds(10);

  /* 3. Read 24-bit Pressure ADC (D1) */
  uint32_t d1 = 0;
  status = ms5611_read_adc(&d1);
  if (status != MSG_OK) {
    return status;
  }

  /* 4. Start Temperature Conversion (OSR 4096) */
  status = ms5611_start_temperature_conversion();
  if (status != MSG_OK) {
    return status;
  }

  /* 5. Wait for ADC conversion (10 ms) */
  chThdSleepMilliseconds(10);

  /* 6. Read 24-bit Temperature ADC (D2) */
  uint32_t d2 = 0;
  status = ms5611_read_adc(&d2);
  if (status != MSG_OK) {
    return status;
  }

  /* 7. Compute 2nd-order compensated P, T, and altitude */
  ms5611_calculate(d1, d2, data);

  return MSG_OK;
}

/*
 * Calibrates ground reference pressure by averaging N samples at startup.
 */
msg_t ms5611_calibrate_ground(uint8_t samples) {
  if (samples == 0) {
    samples = 10;
  }

  float sum_p = 0.0f;
  uint8_t valid_count = 0;

  for (uint8_t i = 0; i < samples; i++) {
    ms5611_data_t sample;
    if (ms5611_read_sync(&sample) == MSG_OK && sample.healthy) {
      sum_p += sample.pressure_pa;
      valid_count++;
    }
  }

  if (valid_count > 0) {
    ground_p0_pa = sum_p / (float)valid_count;
    return MSG_OK;
  }

  return MSG_RESET;
}

/* =========================================================================
 * STEP 3: 50 Hz Autonomous AltitudeThread (Pure Layer 2)
 * ========================================================================= */

/*
 * Thread-safe atomic snapshot of the latest 50 Hz Barometer data
 */
static ms5611_data_t latest_baro_data;
static uint32_t baro_sample_counter = 0;

/*
 * Dedicated Altitude & Barometer Thread running at 50 Hz (Priority: NORMALPRIO + 5).
 * Uses non-blocking 3-phase state machine (10ms D1 -> 10ms D2 -> 20ms full cycle).
 * Pure Layer 2: Produces raw physical barometric data (Pressure, Temperature, Altitude)
 * without any software low-pass or median filtering.
 */
static THD_WORKING_AREA(waAltitudeThread, 1024);
static THD_FUNCTION(AltitudeThread, arg) {
  (void)arg;
  chRegSetThreadName("AltitudeThread");

  enum {
    BARO_STATE_CONVERT_D1 = 0,
    BARO_STATE_READ_D1_CONVERT_D2,
    BARO_STATE_READ_D2_COMPUTE
  } state = BARO_STATE_CONVERT_D1;

  uint32_t d1 = 0;
  uint32_t d2 = 0;

  while (true) {
    switch (state) {
      case BARO_STATE_CONVERT_D1:
        if (ms5611_start_pressure_conversion() == MSG_OK) {
          state = BARO_STATE_READ_D1_CONVERT_D2;
        }
        chThdSleepMilliseconds(10); /* OSR 4096 requires max 9.04ms */
        break;

      case BARO_STATE_READ_D1_CONVERT_D2:
        if (ms5611_read_adc(&d1) == MSG_OK) {
          if (ms5611_start_temperature_conversion() == MSG_OK) {
            state = BARO_STATE_READ_D2_COMPUTE;
          } else {
            state = BARO_STATE_CONVERT_D1;
          }
        } else {
          state = BARO_STATE_CONVERT_D1;
        }
        chThdSleepMilliseconds(10); /* OSR 4096 requires max 9.04ms */
        break;

      case BARO_STATE_READ_D2_COMPUTE:
        if (ms5611_read_adc(&d2) == MSG_OK) {
          ms5611_data_t sample;
          ms5611_calculate(d1, d2, &sample);

          if (sample.healthy) {
            sample.timestamp_us = hrt_micros();
            sample.sample_count = baro_sample_counter + 1;

            /* 5-sample median spike rejection + 3 Hz PT1 low-pass filter (smooths MS5607 noise) */
            static filter_median5_t baro_median;
            static filter_pt1_t baro_pt1;
            static bool baro_filt_init = false;
            if (!baro_filt_init) {
              filter_median5_init(&baro_median);
              filter_pt1_init(&baro_pt1, 3.0f, 50.0f);
              filter_pt1_reset(&baro_pt1, sample.altitude_m);
              baro_filt_init = true;
            }
            float alt_median = filter_median5_apply(&baro_median, sample.altitude_m);
            float alt_filt   = filter_pt1_apply(&baro_pt1, alt_median);
            sample.altitude_m = alt_filt;

            /* Atomic snapshot copy (< 100ns) */
            chSysLock();
            latest_baro_data = sample;
            baro_sample_counter++;
            chSysUnlock();

            static uint32_t last_baro_time_us = 0;
            uint32_t now_us = sample.timestamp_us;
            float dt_baro = 0.02f;
            if (last_baro_time_us != 0) {
              uint32_t elapsed_us = now_us - last_baro_time_us;
              if (elapsed_us >= 5000 && elapsed_us <= 100000) {
                dt_baro = (float)elapsed_us * 1e-6f;
              }
            }
            last_baro_time_us = now_us;

            if (!safety_is_armed()) {
              altitude_kf_track_ground(alt_filt, dt_baro);
            }
            altitude_kf_update_baro(alt_filt, dt_baro, false);
          }
        }
        state = BARO_STATE_CONVERT_D1;
        break;
    }
  }
}

/*
 * Spawns the dedicated autonomous 50 Hz AltitudeThread (Priority: NORMALPRIO + 5)
 */
void ms5611_start_thread(void) {
  chThdCreateStatic(waAltitudeThread, sizeof(waAltitudeThread), NORMALPRIO + 5, AltitudeThread, NULL);
}

/*
 * Thread-safe atomic snapshot retrieval of the latest 50 Hz Barometer data (< 100ns)
 */
void ms5611_get_data(ms5611_data_t *dest) {
  chSysLock();
  *dest = latest_baro_data;
  chSysUnlock();
}

/*
 * Returns true if the barometer thread is running and publishing healthy data
 */
bool ms5611_is_healthy(void) {
  chSysLock();
  bool h = latest_baro_data.healthy;
  chSysUnlock();
  return h;
}

/*
 * Returns the total sample counter of the barometer thread
 */
uint32_t ms5611_get_sample_count(void) {
  chSysLock();
  uint32_t count = baro_sample_counter;
  chSysUnlock();
  return count;
}

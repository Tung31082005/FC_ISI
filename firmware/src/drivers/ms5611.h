/**
 * @file    ms5611.h
 * @brief   MS5611-01BA03 Barometric Pressure Sensor (SPI1) Driver for Pixhawk 2.4.8.
 *
 * Hardware Pinout:
 *   - Bus: SPI1 (PA5 SCK, PA6 MISO, PA7 MOSI) - Shared with MPU-6000
 *   - Chip Select (CS): PD7 (LINE_SPI1_CS_BARO, Active LOW)
 *
 * Step 1:
 *   - SPI1 configuration (Mode 3, 10.5 MHz)
 *   - Hardware Reset command (0x1E)
 *   - PROM Calibration coefficients reading (C0 - C7)
 *   - AN520 CRC4 integrity verification
 */

#ifndef MS5611_H
#define MS5611_H

#include "ch.h"
#include "hal.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * MS5611 SPI Commands per Datasheet
 */
#define MS5611_CMD_RESET                0x1EU  /* Reload PROM & reset digital circuitry */
#define MS5611_CMD_ADC_READ             0x00U  /* Read 24-bit uncompensated ADC value */
#define MS5611_CMD_PROM_READ_BASE       0xA0U  /* PROM read base command (0xA0 to 0xAE) */

#define MS5611_CMD_CONVERT_D1_OSR256    0x40U  /* Pressure OSR 256  (0.6ms) */
#define MS5611_CMD_CONVERT_D1_OSR512    0x42U  /* Pressure OSR 512  (1.1ms) */
#define MS5611_CMD_CONVERT_D1_OSR1024   0x44U  /* Pressure OSR 1024 (2.1ms) */
#define MS5611_CMD_CONVERT_D1_OSR2048   0x46U  /* Pressure OSR 2048 (4.1ms) */
#define MS5611_CMD_CONVERT_D1_OSR4096   0x48U  /* Pressure OSR 4096 (8.22ms typ, 9.04ms max) */

#define MS5611_CMD_CONVERT_D2_OSR256    0x50U  /* Temperature OSR 256  (0.6ms) */
#define MS5611_CMD_CONVERT_D2_OSR512    0x52U  /* Temperature OSR 512  (1.1ms) */
#define MS5611_CMD_CONVERT_D2_OSR1024   0x54U  /* Temperature OSR 1024 (2.1ms) */
#define MS5611_CMD_CONVERT_D2_OSR2048   0x56U  /* Temperature OSR 2048 (4.1ms) */
#define MS5611_CMD_CONVERT_D2_OSR4096   0x58U  /* Temperature OSR 4096 (8.22ms typ, 9.04ms max) */

/**
 * @brief  MS5611 Internal Factory Calibration PROM Structure.
 */
typedef struct {
  uint16_t c[8];        /* Raw 8 words read from PROM (C0 - C7) */
  uint16_t sens_c1;     /* C1: Pressure sensitivity | SENS_T1 */
  uint16_t off_c2;      /* C2: Pressure offset | OFF_T1 */
  uint16_t tcs_c3;      /* C3: Temp coefficient of pressure sensitivity | TCS */
  uint16_t tco_c4;      /* C4: Temp coefficient of pressure offset | TCO */
  uint16_t tref_c5;     /* C5: Reference temperature | T_REF */
  uint16_t tempsens_c6; /* C6: Temp coefficient of the temperature | TEMPSENS */
  uint8_t  crc_read;    /* 4-bit CRC read from lower nibble of C7 */
  uint8_t  crc_calc;    /* 4-bit CRC calculated via AN520 polynomial */
  bool     crc_valid;   /* True if crc_calc == crc_read */
  bool     online;      /* True if chip responded and PROM is non-zero */
} ms5611_prom_t;

typedef enum {
  BARO_TYPE_UNKNOWN = 0,
  BARO_TYPE_MS5611  = 1,
  BARO_TYPE_MS5607  = 2
} ms56xx_type_t;

/**
 * @brief  MS5611 / MS5607 Physical Output Data Structure (Layer 2 Driver Output).
 */
typedef struct {
  ms56xx_type_t model;          /* Detected sensor hardware type (MS5611 vs MS5607) */
  float         pressure_pa;    /* Pressure in Pascals (e.g. 101325.0 Pa) */
  float         pressure_hpa;   /* Pressure in hPa / mbar (e.g. 1013.25 hPa) */
  float         temperature_c;  /* Temperature in degrees Celsius (e.g. 28.5 °C) */
  float         raw_altitude_m; /* Raw uncompensated altitude (Zero-lag, for EKF Layer 3) */
  float         altitude_m;     /* Spike-free median filtered altitude (m) */
  uint32_t      raw_d1;         /* Raw 24-bit uncompensated pressure ADC */
  uint32_t      raw_d2;         /* Raw 24-bit uncompensated temperature ADC */
  uint32_t      timestamp_us;   /* Hardware microsecond timestamp */
  uint32_t      sample_count;   /* Total valid samples processed */
  bool          healthy;        /* Sensor data validity status */
} ms5611_data_t;

/**
 * @brief  Initializes the MS5611 driver, issues reset, reads PROM and verifies CRC4.
 * @return MSG_OK on success and valid CRC, MSG_RESET on failure / invalid CRC.
 */
msg_t ms5611_init(void);

/**
 * @brief  Sends soft reset command (0x1E) and waits 10ms for PROM reload.
 * @return MSG_OK on success.
 */
msg_t ms5611_reset(void);

/**
 * @brief  Reads all 8 PROM words (C0 - C7) and validates CRC4 integrity.
 * @return MSG_OK if PROM was read and CRC4 is valid, MSG_RESET otherwise.
 */
msg_t ms5611_read_prom(void);

/**
 * @brief  Executes AN520 4-bit CRC algorithm on an array of 8 uint16_t PROM words.
 * @param  n_prom Pointer to array of 8 words.
 * @return true if calculated CRC matches read CRC.
 */
bool ms5611_crc4_check(uint16_t *n_prom);

/**
 * @brief  Returns a read-only pointer to the decoded PROM calibration structure.
 */
const ms5611_prom_t* ms5611_get_prom(void);

/**
 * @brief  Sends convert Pressure command (0x48 - OSR 4096).
 * @return MSG_OK on success.
 */
msg_t ms5611_start_pressure_conversion(void);

/**
 * @brief  Sends convert Temperature command (0x58 - OSR 4096).
 * @return MSG_OK on success.
 */
msg_t ms5611_start_temperature_conversion(void);

/**
 * @brief  Reads 24-bit ADC result over SPI1 (Command 0x00).
 * @param  adc_val Pointer to destination 32-bit unsigned integer.
 * @return MSG_OK on success.
 */
msg_t ms5611_read_adc(uint32_t *adc_val);

/**
 * @brief  Executes 2nd-order temperature compensation and calculates P, T, altitude.
 * @param  d1 Raw 24-bit pressure ADC.
 * @param  d2 Raw 24-bit temperature ADC.
 * @param  out Pointer to destination data struct.
 */
void ms5611_calculate(uint32_t d1, uint32_t d2, ms5611_data_t *out);

/**
 * @brief  Sets ground reference pressure P0 in Pascals (default: 101325.0 Pa).
 * @param  p0_pa Ground reference pressure.
 */
void ms5611_set_ground_reference(float p0_pa);

/**
 * @brief  Gets current ground reference pressure P0 in Pascals.
 */
float ms5611_get_ground_reference(void);

/**
 * @brief  Gets the auto-detected sensor type (MS5611 or MS5607).
 */
ms56xx_type_t ms5611_get_type(void);

/**
 * @brief  Returns human-readable string of the sensor model name ("MS5611" or "MS5607").
 */
const char* ms5611_get_type_name(void);

/**
 * @brief  Calibrates ground reference pressure by averaging N samples at startup.
 * @param  samples Number of samples to average (typically 10).
 * @return MSG_OK on success.
 */
msg_t ms5611_calibrate_ground(uint8_t samples);

/**
 * @brief  Synchronously samples D1 and D2 (blocking ~20ms), used for calibration / Step 2 testing.
 * @param  data Pointer to destination scaled data struct.
 * @return MSG_OK on success.
 */
msg_t ms5611_read_sync(ms5611_data_t *data);

/**
 * @brief  Spawns the dedicated autonomous 50 Hz AltitudeThread (Priority: NORMALPRIO + 5).
 */
void ms5611_start_thread(void);

/**
 * @brief  Thread-safe atomic snapshot retrieval of the latest 50 Hz Barometer data (< 100ns).
 * @param  dest Pointer to destination data struct.
 */
void ms5611_get_data(ms5611_data_t *dest);

/**
 * @brief  Returns true if the barometer thread is running and publishing healthy data.
 */
bool ms5611_is_healthy(void);

/**
 * @brief  Returns the total sample counter of the barometer thread.
 */
uint32_t ms5611_get_sample_count(void);

#ifdef __cplusplus
}
#endif

#endif /* MS5611_H */

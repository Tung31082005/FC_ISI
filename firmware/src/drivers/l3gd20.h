/**
 * @file    l3gd20.h
 * @brief   STMicroelectronics L3GD20 / L3GD20H 3-Axis Digital Gyroscope (SPI1) Driver.
 *
 * Hardware Pinout on Pixhawk 2.4.8 (FMUv3):
 *   - Bus: SPI1 (PA5 SCK, PA6 MISO, PA7 MOSI) - Shared with MPU-6000 and MS5611
 *   - Chip Select (CS): PC13 (LINE_SPI1_CS_L3GD20, Active-LOW)
 *   - Data Ready (DRDY): PB0 (LINE_L3GD20_DRDY)
 *
 * Characteristics:
 *   - SPI Mode 3 (CPOL=1, CPHA=1)
 *   - Bus speed: 10.5 MHz (DMA high speed, prescaler /8)
 *   - Full Scale: ±2000 dps (Sensitivity: 70 mdps/LSB = 0.07 dps/LSB)
 *   - ODR: 760 Hz (Cut-off 100 Hz)
 *   - Expected WHO_AM_I: 0xD4 (L3GD20) or 0xD7 (L3GD20H)
 */

#ifndef L3GD20_H
#define L3GD20_H

#include "ch.h"
#include "hal.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * L3GD20 / L3GD20H SPI Command Bitmasks
 */
#define L3GD20_SPI_READ_FLAG            0x80U  /* Bit 7 = 1: Read operation */
#define L3GD20_SPI_AUTO_INC             0x40U  /* Bit 6 = 1: Multiple byte burst auto-increment */

/*
 * L3GD20 / L3GD20H Registers
 */
#define L3GD20_REG_WHO_AM_I             0x0FU  /* Device identification register */
#define L3GD20_REG_CTRL_REG1            0x20U  /* ODR, Bandwidth, Power mode, Axis enable */
#define L3GD20_REG_CTRL_REG2            0x21U  /* High-pass filter configuration */
#define L3GD20_REG_CTRL_REG3            0x22U  /* Interrupt control register (DRDY) */
#define L3GD20_REG_CTRL_REG4            0x23U  /* Full-scale selection, BDU, Endianness */
#define L3GD20_REG_CTRL_REG5            0x24U  /* FIFO, High-pass filter enable */
#define L3GD20_REG_REFERENCE            0x25U  /* Reference value for interrupt generation */
#define L3GD20_REG_OUT_TEMP             0x26U  /* Temperature data */
#define L3GD20_REG_STATUS_REG           0x27U  /* Status register (data available) */
#define L3GD20_REG_OUT_X_L              0x28U  /* X-axis angular rate low byte */
#define L3GD20_REG_OUT_X_H              0x29U  /* X-axis angular rate high byte */
#define L3GD20_REG_OUT_Y_L              0x2AU  /* Y-axis angular rate low byte */
#define L3GD20_REG_OUT_Y_H              0x2BU  /* Y-axis angular rate high byte */
#define L3GD20_REG_OUT_Z_L              0x2CU  /* Z-axis angular rate low byte */
#define L3GD20_REG_OUT_Z_H              0x2DU  /* Z-axis angular rate high byte */
#define L3GD20_REG_FIFO_CTRL_REG        0x2EU  /* FIFO control */
#define L3GD20_REG_FIFO_SRC_REG         0x2FU  /* FIFO status */

/*
 * Expected WHO_AM_I Values
 */
#define L3GD20_WHO_AM_I_VAL             0xD4U  /* Standard L3GD20 */
#define L3GD20H_WHO_AM_I_VAL            0xD7U  /* High-performance L3GD20H */
#define L3G4200D_WHO_AM_I_VAL           0xD3U  /* Legacy variant */

/*
 * CTRL_REG1 Configurations
 * 0xFF: DR = 11 (760 Hz), BW = 11 (100 Hz cut-off), PD = 1 (Normal mode), Zen = Yen = Xen = 1
 */
#define L3GD20_CTRL_REG1_760HZ_BW100    0xFFU

/*
 * CTRL_REG4 Configurations
 * 0x20: BDU = 0, BLE = 0 (Little-endian), FS = 10 (±2000 dps), SIM = 0 (4-wire SPI)
 */
#define L3GD20_CTRL_REG4_2000DPS        0x20U

/**
 * @brief  Detected Hardware Model of the ST Gyroscope.
 */
typedef enum {
  L3G_TYPE_UNKNOWN = 0,
  L3G_TYPE_L3GD20  = 1,
  L3G_TYPE_L3GD20H = 2
} l3g_type_t;

/**
 * @brief  L3GD20 Physical Output Data Structure (Layer 2 Driver Output).
 */
typedef struct {
  l3g_type_t model;          /* Detected sensor variant (L3GD20 vs L3GD20H) */
  float      gyro_rad_s[3];  /* X, Y, Z angular velocity in rad/s (aligned to Body Frame) */
  float      gyro_dps[3];    /* X, Y, Z angular velocity in deg/s (aligned to Body Frame) */
  float      temperature_c;  /* Chip internal temperature in °C */
  uint32_t   timestamp_us;   /* Microsecond hardware timestamp (DWT 1 µs) */
  uint32_t   sample_count;   /* Total valid samples processed */
  bool       healthy;        /* Health validity status */
} l3gd20_data_t;

/**
 * @brief  Hardware Diagnostic Results for Secondary Sensors on SPI1.
 */
typedef struct {
  uint8_t pc13_whoami_m3;
  uint8_t pc13_whoami_m0;
  uint8_t pc15_whoami_m3;
  uint8_t pc15_whoami_m0;
  bool    pc13_pin_toggles;
  bool    pc15_pin_toggles;
} l3g_diag_result_t;

/**
 * @brief  Probes and initializes the L3GD20 / L3GD20H Gyroscope on SPI1.
 * @return MSG_OK if WhoAmI matches 0xD4 or 0xD7, MSG_RESET otherwise.
 */
msg_t l3gd20_init(void);

/**
 * @brief  Executes low-level hardware diagnostics on SPI1 secondary sensor pins (PC13, PC15).
 */
void l3gd20_run_diag(l3g_diag_result_t *diag);

/**
 * @brief  Reads the WHO_AM_I register (0x0F) over SPI1.
 * @return 8-bit register value (0xD4 for L3GD20, 0xD7 for L3GD20H, 0x00/0xFF if not found).
 */
uint8_t l3gd20_read_whoami(void);

/**
 * @brief  Returns the detected hardware model.
 */
l3g_type_t l3gd20_get_type(void);

/**
 * @brief  Returns human-readable sensor model string ("L3GD20", "L3GD20H", or "UNKNOWN").
 */
const char* l3gd20_get_name(void);

/**
 * @brief  Reads raw 6-byte gyroscope rates, scales to SI (rad/s & deg/s), applies body frame rotation.
 * @param  data Pointer to destination struct.
 * @return MSG_OK on success.
 */
msg_t l3gd20_read(l3gd20_data_t *data);

/**
 * @brief  Returns true if the L3GD20 sensor is online and responding.
 */
bool l3gd20_is_healthy(void);

#ifdef __cplusplus
}
#endif

#endif /* L3GD20_H */

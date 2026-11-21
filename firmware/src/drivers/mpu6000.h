/**
 * @file    mpu6000.h
 * @brief   MPU-6000 6-DOF IMU (SPI1) Driver for Pixhawk 2.4.8 (STM32F427).
 *
 * Hardware Pinout:
 *   - Bus: SPI1 (PA5 SCK, PA6 MISO, PA7 MOSI)
 *   - Chip Select (CS): PC2 (Active LOW)
 *   - DRDY: PD15
 *
 * Features:
 *   - SPI Mode 3 (CPOL=1, CPHA=1)
 *   - Initial probe speed: ~656 kHz (Safe for register config)
 *   - Burst read speed: ~10.5 MHz (DMA high speed)
 *   - Hardware WhoAmI: 0x68
 */

#ifndef MPU6000_H
#define MPU6000_H

#include "ch.h"
#include "hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * MPU-6000 Registers
 */
#define MPU6000_REG_XG_OFFS_TC      0x00U
#define MPU6000_REG_SMPLRT_DIV      0x19U
#define MPU6000_REG_CONFIG          0x1AU
#define MPU6000_REG_GYRO_CONFIG     0x1BU
#define MPU6000_REG_ACCEL_CONFIG    0x1CU
#define MPU6000_REG_INT_PIN_CFG     0x37U
#define MPU6000_REG_INT_ENABLE      0x38U
#define MPU6000_REG_INT_STATUS      0x3AU
#define MPU6000_REG_ACCEL_XOUT_H    0x3BU
#define MPU6000_REG_TEMP_OUT_H      0x41U
#define MPU6000_REG_GYRO_XOUT_H     0x43U
#define MPU6000_REG_USER_CTRL       0x6AU
#define MPU6000_REG_PWR_MGMT_1      0x6BU
#define MPU6000_REG_PWR_MGMT_2      0x6CU
#define MPU6000_REG_WHO_AM_I        0x75U

/* Expected WHO_AM_I identity value */
#define MPU6000_WHO_AM_I_VAL        0x68U

/* SPI Read flag (Bit 7 = 1 for Read, 0 for Write) */
#define MPU6000_SPI_READ_FLAG       0x80U

/**
 * @brief  Raw integer sensor readings.
 */
typedef struct {
  int16_t accel_raw[3];  /* X, Y, Z */
  int16_t temp_raw;
  int16_t gyro_raw[3];   /* X, Y, Z */
} mpu6000_raw_data_t;

/**
 * @brief  Scaled physical sensor readings (SI Units).
 */
typedef struct {
  float accel_m_s2[3];   /* X, Y, Z in m/s^2 (1g ~ 9.80665 m/s^2) */
  float temp_deg_c;      /* Temperature in degrees Celsius */
  float gyro_rad_s[3];   /* X, Y, Z in rad/s (for AHRS & PID) */
  float gyro_dps[3];     /* X, Y, Z in deg/s (for Human & CLI monitoring) */
  uint32_t timestamp_us; /* System microsecond timestamp */
} mpu6000_data_t;

/*
 * Public API
 */

/**
 * @brief  Reads the WHO_AM_I register over SPI1 to verify hardware connectivity.
 * @return 8-bit identity byte (Expected: 0x68), or 0x00/0xFF on error.
 */
uint8_t mpu6000_read_whoami(void);

/**
 * @brief  Initializes SPI1 and configures MPU-6000 registers.
 * @return MSG_OK on success, MSG_RESET on device not found / error.
 */
msg_t mpu6000_init(void);

/**
 * @brief  Performs high-speed 15-byte burst read of raw accelerometer, temperature, and gyro data.
 * @param  raw Pointer to destination raw data struct.
 * @return MSG_OK on success.
 */
msg_t mpu6000_read_raw(mpu6000_raw_data_t *raw);

/**
 * @brief  Reads and converts raw sensor data into physical SI units (m/s^2, deg/s, rad/s, °C).
 * @param  data Pointer to destination scaled data struct.
 * @return MSG_OK on success.
 */
msg_t mpu6000_read(mpu6000_data_t *data);

/**
 * @brief  Calibrates gyroscope zero-rate offset while the board is held stationary.
 * @param  num_samples Number of samples to average (typically 500).
 * @return MSG_OK on success.
 */
msg_t mpu6000_calibrate_gyro(uint16_t num_samples);

#ifdef __cplusplus
}
#endif

#endif /* MPU6000_H */

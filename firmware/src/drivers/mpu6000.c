/**
 * @file    mpu6000.c
 * @brief   MPU-6000 6-DOF IMU (SPI1) Driver Implementation for Pixhawk 2.4.8.
 */

#include <string.h>
#include "mpu6000.h"

/*
 * SPI1 Configuration for MPU-6000 (Initial / Low-Speed Probe):
 * - Clock: APB2 (84MHz) / 128 = 656.25 kHz (Safe for register config, max 1MHz during init)
 * - Mode: SPI Mode 3 (CPOL=1, CPHA=1)
 * - Chip Select: PC2 (LINE_SPI1_CS_MPU)
 */
static const SPIConfig mpu6000_spicfg_lowspeed = {
  .circular = false,
  .end_cb   = NULL,
  .ssport   = GPIOC,
  .sspad    = GPIOC_SPI1_CS_MPU,
  .cr1      = SPI_CR1_BR_2 | SPI_CR1_BR_1 | /* Prescaler /128 */
              SPI_CR1_CPOL | SPI_CR1_CPHA,  /* Mode 3 */
  .cr2      = 0
};

/*
 * SPI1 Configuration for MPU-6000 High-Speed Burst Reading:
 * - Clock: APB2 (84MHz) / 8 = 10.5 MHz (15-byte burst takes ~11.4 us)
 * - Mode: SPI Mode 3 (CPOL=1, CPHA=1)
 * - Chip Select: PC2 (LINE_SPI1_CS_MPU)
 */
static const SPIConfig mpu6000_spicfg_highspeed = {
  .circular = false,
  .end_cb   = NULL,
  .ssport   = GPIOC,
  .sspad    = GPIOC_SPI1_CS_MPU,
  .cr1      = SPI_CR1_BR_1 |               /* Prescaler /8 -> 10.5 MHz */
              SPI_CR1_CPOL | SPI_CR1_CPHA,  /* Mode 3 */
  .cr2      = 0
};

/*
 * Static Gyroscope Zero-Rate Bias Offset (deg/s)
 */
static float gyro_bias[3] = { 0.0f, 0.0f, 0.0f };
static bool gyro_calibrated = false;

/*
 * Helper: Read single register over SPI1
 */
static uint8_t mpu6000_read_reg(uint8_t reg) {
  uint8_t tx_buf[2];
  uint8_t rx_buf[2];

  tx_buf[0] = reg | MPU6000_SPI_READ_FLAG;
  tx_buf[1] = 0x00U;

  spiAcquireBus(&SPID1);
  spiStart(&SPID1, &mpu6000_spicfg_lowspeed);
  spiSelect(&SPID1);
  spiExchange(&SPID1, 2, tx_buf, rx_buf);
  spiUnselect(&SPID1);
  spiReleaseBus(&SPID1);

  return rx_buf[1];
}

/*
 * Helper: Write single register over SPI1
 */
static void mpu6000_write_reg(uint8_t reg, uint8_t val) {
  uint8_t tx_buf[2];

  tx_buf[0] = reg & ~MPU6000_SPI_READ_FLAG;
  tx_buf[1] = val;

  spiAcquireBus(&SPID1);
  spiStart(&SPID1, &mpu6000_spicfg_lowspeed);
  spiSelect(&SPID1);
  spiSend(&SPID1, 2, tx_buf);
  spiUnselect(&SPID1);
  spiReleaseBus(&SPID1);
}

/*
 * Read WHO_AM_I identity register (Expected: 0x68)
 */
uint8_t mpu6000_read_whoami(void) {
  return mpu6000_read_reg(MPU6000_REG_WHO_AM_I);
}

/*
 * Initialize MPU-6000
 */
msg_t mpu6000_init(void) {
  /* Step 1: Probe WhoAmI register */
  uint8_t whoami = mpu6000_read_whoami();
  if (whoami != MPU6000_WHO_AM_I_VAL) {
    return MSG_RESET;
  }

  /* Step 2: Device Reset */
  mpu6000_write_reg(MPU6000_REG_PWR_MGMT_1, 0x80U);
  chThdSleepMilliseconds(100);

  /* Step 3: Disable I2C interface and reset signal path */
  mpu6000_write_reg(MPU6000_REG_USER_CTRL, 0x11U); /* I2C_IF_DIS + SIG_COND_RESET */
  chThdSleepMilliseconds(100);

  /* Step 4: Clock source selection (PLL with Z-gyro reference) */
  mpu6000_write_reg(MPU6000_REG_PWR_MGMT_1, 0x03U);
  chThdSleepMilliseconds(5);

  /* Step 5: Confirm I2C interface is disabled */
  mpu6000_write_reg(MPU6000_REG_USER_CTRL, 0x10U); /* I2C_IF_DIS */
  chThdSleepMilliseconds(5);

  /* Step 6: Sample Rate Divider (1000Hz sampling: 1kHz / (1 + 0) = 1kHz) */
  mpu6000_write_reg(MPU6000_REG_SMPLRT_DIV, 0x00U);

  /* Step 7: Digital Low Pass Filter (DLPF_CFG = 1: 188Hz Gyro bandwidth, 1.9ms delay) */
  mpu6000_write_reg(MPU6000_REG_CONFIG, 0x01U);

  /* Step 8: Gyroscope Full Scale (±2000 deg/s -> 16.4 LSB/dps) */
  mpu6000_write_reg(MPU6000_REG_GYRO_CONFIG, 0x18U);

  /* Step 9: Accelerometer Full Scale (±16g -> 2048 LSB/g) */
  mpu6000_write_reg(MPU6000_REG_ACCEL_CONFIG, 0x18U);

  /* Step 10: Re-verify WhoAmI after configuration */
  whoami = mpu6000_read_whoami();
  if (whoami != MPU6000_WHO_AM_I_VAL) {
    return MSG_RESET;
  }

  return MSG_OK;
}

/*
 * High-speed 15-byte burst read of raw accelerometer, temperature, and gyro data
 */
msg_t mpu6000_read_raw(mpu6000_raw_data_t *raw) {
  uint8_t tx_buf[15];
  uint8_t rx_buf[15];

  memset(tx_buf, 0, sizeof(tx_buf));
  tx_buf[0] = MPU6000_REG_ACCEL_XOUT_H | MPU6000_SPI_READ_FLAG; /* 0x3B | 0x80 */

  spiAcquireBus(&SPID1);
  spiStart(&SPID1, &mpu6000_spicfg_highspeed);
  spiSelect(&SPID1);
  spiExchange(&SPID1, 15, tx_buf, rx_buf);
  spiUnselect(&SPID1);
  spiReleaseBus(&SPID1);

  raw->accel_raw[0] = (int16_t)(((uint16_t)rx_buf[1]  << 8) | rx_buf[2]);
  raw->accel_raw[1] = (int16_t)(((uint16_t)rx_buf[3]  << 8) | rx_buf[4]);
  raw->accel_raw[2] = (int16_t)(((uint16_t)rx_buf[5]  << 8) | rx_buf[6]);
  raw->temp_raw     = (int16_t)(((uint16_t)rx_buf[7]  << 8) | rx_buf[8]);
  raw->gyro_raw[0]  = (int16_t)(((uint16_t)rx_buf[9]  << 8) | rx_buf[10]);
  raw->gyro_raw[1]  = (int16_t)(((uint16_t)rx_buf[11] << 8) | rx_buf[12]);
  raw->gyro_raw[2]  = (int16_t)(((uint16_t)rx_buf[13] << 8) | rx_buf[14]);

  return MSG_OK;
}

/*
 * Reads and converts raw sensor data into physical SI units (m/s^2, deg/s, rad/s, °C)
 */
msg_t mpu6000_read(mpu6000_data_t *data) {
  mpu6000_raw_data_t raw;
  msg_t status = mpu6000_read_raw(&raw);
  if (status != MSG_OK) {
    return status;
  }

  /* Scale Accelerometer (±16g -> 2048 LSB/g, 1g = 9.80665 m/s^2) */
  const float accel_scale = 9.80665f / 2048.0f;
  data->accel_m_s2[0] = (float)raw.accel_raw[0] * accel_scale;
  data->accel_m_s2[1] = (float)raw.accel_raw[1] * accel_scale;
  data->accel_m_s2[2] = (float)raw.accel_raw[2] * accel_scale;

  /* Scale Temperature (Datasheet formula: Temp = raw / 340.0 + 36.53) */
  data->temp_deg_c = ((float)raw.temp_raw) / 340.0f + 36.53f;

  /* Scale Gyroscope (±2000 dps -> 16.4 LSB/dps) and subtract zero-rate bias */
  const float gyro_dps_scale = 1.0f / 16.4f;
  const float deg2rad = 3.141592653589793f / 180.0f;

  float g_dps_x = (float)raw.gyro_raw[0] * gyro_dps_scale - gyro_bias[0];
  float g_dps_y = (float)raw.gyro_raw[1] * gyro_dps_scale - gyro_bias[1];
  float g_dps_z = (float)raw.gyro_raw[2] * gyro_dps_scale - gyro_bias[2];

  data->gyro_dps[0] = g_dps_x;
  data->gyro_dps[1] = g_dps_y;
  data->gyro_dps[2] = g_dps_z;

  data->gyro_rad_s[0] = g_dps_x * deg2rad;
  data->gyro_rad_s[1] = g_dps_y * deg2rad;
  data->gyro_rad_s[2] = g_dps_z * deg2rad;

  data->timestamp_us = (uint32_t)TIME_I2US(chVTGetSystemTime());

  return MSG_OK;
}

/*
 * Calibrates gyroscope zero-rate offset while the board is held stationary
 */
msg_t mpu6000_calibrate_gyro(uint16_t num_samples) {
  if (num_samples == 0) {
    num_samples = 500U;
  }

  float sum[3] = { 0.0f, 0.0f, 0.0f };
  const float gyro_dps_scale = 1.0f / 16.4f;

  for (uint16_t i = 0; i < num_samples; i++) {
    mpu6000_raw_data_t raw;
    msg_t status = mpu6000_read_raw(&raw);
    if (status != MSG_OK) {
      return status;
    }

    sum[0] += (float)raw.gyro_raw[0] * gyro_dps_scale;
    sum[1] += (float)raw.gyro_raw[1] * gyro_dps_scale;
    sum[2] += (float)raw.gyro_raw[2] * gyro_dps_scale;

    chThdSleepMilliseconds(2); /* 500 Hz sampling interval */
  }

  gyro_bias[0] = sum[0] / (float)num_samples;
  gyro_bias[1] = sum[1] / (float)num_samples;
  gyro_bias[2] = sum[2] / (float)num_samples;
  gyro_calibrated = true;

  return MSG_OK;
}

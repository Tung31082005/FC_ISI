/**
 * @file    lsm303d.c
 * @brief   STMicroelectronics LSM303D 3-Axis Digital Magnetometer (SPI1) Driver Implementation.
 */

#include "lsm303d.h"
#include "board.h"
#include <math.h>
#include <string.h>

/*
 * Low-Speed SPI1 Configuration for Register Probing (656.25 kHz)
 * - Mode: SPI Mode 3 (CPOL=1, CPHA=1)
 * - Chip Select: PC15 (LINE_SPI1_CS_LSM303)
 */
static const SPIConfig lsm303d_spicfg_lowspeed = {
  .circular = false,
  .end_cb   = NULL,
  .ssport   = GPIOC,
  .sspad    = GPIOC_SPI1_CS_LSM303,
  .cr1      = SPI_CR1_BR_2 | SPI_CR1_BR_1 |
              SPI_CR1_CPOL | SPI_CR1_CPHA,
  .cr2      = 0
};

/*
 * High-Speed SPI1 Configuration for Burst Reading (10.5 MHz)
 */
static const SPIConfig lsm303d_spicfg = {
  .circular = false,
  .end_cb   = NULL,
  .ssport   = GPIOC,
  .sspad    = GPIOC_SPI1_CS_LSM303,
  .cr1      = SPI_CR1_BR_1 |
              SPI_CR1_CPOL | SPI_CR1_CPHA,
  .cr2      = 0
};

static bool sensor_online = false;
static uint8_t detected_id = 0x00U;
static uint32_t sample_counter = 0U;
static float mag_offset[3] = { 0.0f, 0.0f, 0.0f };

static uint8_t lsm303d_read_reg(uint8_t reg) {
  uint8_t tx[2];
  uint8_t rx[2];

  tx[0] = reg | LSM303D_SPI_READ_FLAG;
  tx[1] = 0x00U;

  spiAcquireBus(&SPID1);
  spiStart(&SPID1, &lsm303d_spicfg_lowspeed);
  spiSelect(&SPID1);
  spiExchange(&SPID1, 2, tx, rx);
  spiUnselect(&SPID1);
  spiReleaseBus(&SPID1);

  return rx[1];
}

static void lsm303d_write_reg(uint8_t reg, uint8_t val) {
  uint8_t tx[2];

  tx[0] = reg & ~LSM303D_SPI_READ_FLAG;
  tx[1] = val;

  spiAcquireBus(&SPID1);
  spiStart(&SPID1, &lsm303d_spicfg_lowspeed);
  spiSelect(&SPID1);
  spiSend(&SPID1, 2, tx);
  spiUnselect(&SPID1);
  spiReleaseBus(&SPID1);
}

msg_t lsm303d_init(void) {
  palSetLine(LINE_SPI1_CS_LSM303);
  chThdSleepMilliseconds(10);

  uint8_t whoami = lsm303d_read_reg(LSM303D_REG_WHO_AM_I);
  detected_id = whoami;
  if (whoami != LSM303D_WHO_AM_I_VAL) {
    sensor_online = false;
    return MSG_RESET;
  }

  lsm303d_write_reg(LSM303D_REG_CTRL5, LSM303D_CTRL5_HIGHRES_50HZ);
  chThdSleepMilliseconds(2);
  lsm303d_write_reg(LSM303D_REG_CTRL6, LSM303D_CTRL6_4GAUSS);
  chThdSleepMilliseconds(2);
  lsm303d_write_reg(LSM303D_REG_CTRL7, LSM303D_CTRL7_CONTINUOUS);
  chThdSleepMilliseconds(5);

  uint8_t verify_id = lsm303d_read_reg(LSM303D_REG_WHO_AM_I);
  if (verify_id != LSM303D_WHO_AM_I_VAL) {
    sensor_online = false;
    return MSG_RESET;
  }

  sensor_online = true;
  return MSG_OK;
}

msg_t lsm303d_read(lsm303d_data_t *data) {
  if (!sensor_online || data == NULL) {
    return MSG_RESET;
  }

  uint8_t tx[7];
  uint8_t rx[7];

  memset(tx, 0, sizeof(tx));
  tx[0] = LSM303D_REG_OUT_X_L_M | LSM303D_SPI_READ_FLAG | LSM303D_SPI_AUTO_INC;

  spiAcquireBus(&SPID1);
  spiStart(&SPID1, &lsm303d_spicfg);
  spiSelect(&SPID1);
  spiExchange(&SPID1, 7, tx, rx);
  spiUnselect(&SPID1);
  spiReleaseBus(&SPID1);

  /* Reject all-zero or all-0xFF bus faults */
  bool all_zero = true;
  bool all_ff = true;
  for (int i = 1; i <= 6; i++) {
    if (rx[i] != 0x00U) all_zero = false;
    if (rx[i] != 0xFFU) all_ff = false;
  }
  if (all_zero || all_ff) {
    data->healthy = false;
    return MSG_RESET;
  }

  /* Little-endian 16-bit signed magnetometer counts */
  int16_t raw_x = (int16_t)(((uint16_t)rx[2] << 8) | rx[1]);
  int16_t raw_y = (int16_t)(((uint16_t)rx[4] << 8) | rx[3]);
  int16_t raw_z = (int16_t)(((uint16_t)rx[6] << 8) | rx[5]);

  /* Convert to Gauss */
  float sx = (float)raw_x * LSM303D_SCALE_GAUSS;
  float sy = (float)raw_y * LSM303D_SCALE_GAUSS;
  float sz = (float)raw_z * LSM303D_SCALE_GAUSS;

  /*
   * Pixhawk FMUv2/v3 Hardware Orientation Mapping (ROTATION_NONE):
   *   X_body = +X_sensor
   *   Y_body = +Y_sensor
   *   Z_body = +Z_sensor
   */
  float off[3];
  chSysLock();
  off[0] = mag_offset[0];
  off[1] = mag_offset[1];
  off[2] = mag_offset[2];
  chSysUnlock();

  data->mag_gauss[0] = sx - off[0];
  data->mag_gauss[1] = sy - off[1];
  data->mag_gauss[2] = sz - off[2];

  data->mag_ut[0] = data->mag_gauss[0] * 100.0f;
  data->mag_ut[1] = data->mag_gauss[1] * 100.0f;
  data->mag_ut[2] = data->mag_gauss[2] * 100.0f;

  data->field_norm = sqrtf(data->mag_gauss[0] * data->mag_gauss[0] +
                           data->mag_gauss[1] * data->mag_gauss[1] +
                           data->mag_gauss[2] * data->mag_gauss[2]);
  data->sample_count = ++sample_counter;
  data->healthy = isfinite(data->field_norm);

  return data->healthy ? MSG_OK : MSG_RESET;
}

bool lsm303d_is_online(void) {
  return sensor_online;
}

uint8_t lsm303d_get_device_id(void) {
  return detected_id;
}

uint32_t lsm303d_get_sample_count(void) {
  return sample_counter;
}

void lsm303d_set_offsets(float x_off, float y_off, float z_off) {
  chSysLock();
  mag_offset[0] = x_off;
  mag_offset[1] = y_off;
  mag_offset[2] = z_off;
  chSysUnlock();
}

void lsm303d_get_offsets(float *x_off, float *y_off, float *z_off) {
  chSysLock();
  float x = mag_offset[0];
  float y = mag_offset[1];
  float z = mag_offset[2];
  chSysUnlock();
  if (x_off) *x_off = x;
  if (y_off) *y_off = y;
  if (z_off) *z_off = z;
}

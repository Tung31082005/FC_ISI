/**
 * @file    ist8310.c
 * @brief   iSentek IST8310 3-Axis Digital Magnetometer Driver Implementation.
 */

#include "ist8310.h"
#include "i2c_bus.h"
#include <math.h>
#include <string.h>

static uint8_t        ist8310_device_id    = 0x00U;
static bool           ist8310_online       = false;
static uint32_t       ist8310_sample_count = 0;
static ist8310_diag_t ist_diag;

/*
 * Hard-Iron Bias Offset vector in Gauss [X0, Y0, Z0].
 * Configured from Layer 3 (Estimation / Calibration parameters) and subtracted in Layer 2.
 */
static float mag_offset[3] = {0.0f, 0.0f, 0.0f};

void ist8310_set_offsets(float x_off, float y_off, float z_off) {
  mag_offset[0] = x_off;
  mag_offset[1] = y_off;
  mag_offset[2] = z_off;
}

void ist8310_get_offsets(float *x_off, float *y_off, float *z_off) {
  if (x_off != NULL) *x_off = mag_offset[0];
  if (y_off != NULL) *y_off = mag_offset[1];
  if (z_off != NULL) *z_off = mag_offset[2];
}

const ist8310_diag_t *ist8310_get_diag(void) {
  return &ist_diag;
}

uint32_t ist8310_get_sample_count(void) {
  return ist8310_sample_count;
}

/*
 * Reads a single register from IST8310 over I2C2 with retries.
 */
static msg_t ist8310_read_reg(uint8_t reg, uint8_t *val) {
  msg_t status = MSG_RESET;

  for (uint8_t retry = 0; retry < 3; retry++) {
    i2cAcquireBus(&I2CD2);
    status = i2cMasterTransmitTimeout(&I2CD2, IST8310_I2C_ADDR,
                                      &reg, 1,
                                      val, 1,
                                      TIME_MS2I(50));
    if (status != MSG_OK) {
      ist_diag.i2c_err = i2cGetErrors(&I2CD2);
    }
    i2cReleaseBus(&I2CD2);

    if (status == MSG_OK) {
      break;
    }
    if (status == MSG_TIMEOUT) {
      i2c_bus_recover(&I2CD2);
    }
    chThdSleepMilliseconds(1);
  }

  return status;
}

/*
 * Writes a single register to IST8310 over I2C2 with retries.
 */
static msg_t ist8310_write_reg(uint8_t reg, uint8_t val) {
  uint8_t tx[2] = { reg, val };
  msg_t status = MSG_RESET;

  for (uint8_t retry = 0; retry < 3; retry++) {
    i2cAcquireBus(&I2CD2);
    status = i2cMasterTransmitTimeout(&I2CD2, IST8310_I2C_ADDR,
                                      tx, 2,
                                      NULL, 0,
                                      TIME_MS2I(50));
    if (status != MSG_OK) {
      ist_diag.i2c_err = i2cGetErrors(&I2CD2);
    }
    i2cReleaseBus(&I2CD2);

    if (status == MSG_OK) {
      break;
    }
    if (status == MSG_TIMEOUT) {
      i2c_bus_recover(&I2CD2);
    }
    chThdSleepMilliseconds(1);
  }

  return status;
}

/*
 * Reads multiple consecutive registers starting from 'reg' with retries.
 */
static msg_t ist8310_read_burst(uint8_t reg, uint8_t *rx_buf, size_t len) {
  msg_t status = MSG_RESET;

  for (uint8_t retry = 0; retry < 3; retry++) {
    i2cAcquireBus(&I2CD2);
    status = i2cMasterTransmitTimeout(&I2CD2, IST8310_I2C_ADDR,
                                      &reg, 1,
                                      rx_buf, len,
                                      TIME_MS2I(50));
    if (status != MSG_OK) {
      ist_diag.i2c_err = i2cGetErrors(&I2CD2);
    }
    i2cReleaseBus(&I2CD2);

    if (status == MSG_OK) {
      break;
    }
    if (status == MSG_TIMEOUT) {
      i2c_bus_recover(&I2CD2);
    }
    chThdSleepMilliseconds(1);
  }

  return status;
}

/*
 * Initializes the IST8310 magnetometer:
 * - Issues software reset
 * - Validates Device ID (0x00 == 0x10)
 * - Configures 16x oversampling (AVGCNTL) and pulse duration (PDCNTL)
 * - Triggers first sample conversion
 */
msg_t ist8310_init(void) {
  uint8_t id = 0x00U;
  memset(&ist_diag, 0, sizeof(ist_diag));

  /* Step 1: Issue software reset */
  ist_diag.stage = 1;
  ist_diag.err = ist8310_write_reg(IST8310_REG_CNTL2, IST8310_CNTL2_SRST);
  if (ist_diag.err != MSG_OK) {
    ist8310_online = false;
    return MSG_RESET;
  }
  chThdSleepMilliseconds(25);

  /* Step 2: Validate Device ID register WAI (0x00 == 0x10) */
  ist_diag.stage = 2;
  for (uint8_t retry = 0; retry < 10; retry++) {
    if (ist8310_read_reg(IST8310_REG_WAI, &id) == MSG_OK && id == IST8310_DEVICE_ID) {
      break;
    }
    chThdSleepMilliseconds(5);
  }

  ist8310_device_id = id;
  ist_diag.wai = id;
  if (id != IST8310_DEVICE_ID) {
    ist_diag.err = MSG_RESET;
    ist8310_online = false;
    return MSG_RESET;
  }

  /* Step 3: Wait until SRST bit clears */
  ist_diag.stage = 3;
  for (uint8_t retry = 0; retry < 10; retry++) {
    uint8_t cntl2 = 0xFF;
    if (ist8310_read_reg(IST8310_REG_CNTL2, &cntl2) == MSG_OK) {
      ist_diag.cntl2 = cntl2;
      if ((cntl2 & IST8310_CNTL2_SRST) == 0) {
        break;
      }
    }
    chThdSleepMilliseconds(5);
  }
  chThdSleepMilliseconds(10);

  /* Read default AVGCNTL (0x41) and PDCNTL (0x42) values */
  uint8_t avg_def = 0, pd_def = 0;
  ist8310_read_reg(IST8310_REG_AVGCNTL, &avg_def);
  ist8310_read_reg(IST8310_REG_PDCNTL, &pd_def);
  ist_diag.avg_val = avg_def;
  ist_diag.pd_val = pd_def;

  /* Step 4: Configure 16x average for X, Y, Z axes (AVGCNTL: 0x24) */
  ist_diag.stage = 4;
  msg_t avg_err = ist8310_write_reg(IST8310_REG_AVGCNTL, IST8310_AVGCNTL_Y_16 | IST8310_AVGCNTL_XZ_16);
  if (avg_err != MSG_OK) {
    ist_diag.err = avg_err;
    /* Do not abort on non-fatal tuning register error */
  }
  chThdSleepMilliseconds(5);

  /* Step 5: Configure pulse duration normal (PDCNTL: 0xC0) */
  ist_diag.stage = 5;
  msg_t pd_err = ist8310_write_reg(IST8310_REG_PDCNTL, IST8310_PDCNTL_NORMAL);
  if (pd_err != MSG_OK) {
    ist_diag.err = pd_err;
    /* Do not abort on non-fatal tuning register error */
  }
  chThdSleepMilliseconds(5);

  /* Step 6: Start first conversion so data is ready for the first read */
  ist_diag.stage = 6;
  ist_diag.err = ist8310_write_reg(IST8310_REG_CNTL1, IST8310_CNTL1_SINGLE);
  if (ist_diag.err != MSG_OK) {
    ist8310_online = false;
    return MSG_RESET;
  }

  ist_diag.stage = 7;
  ist_diag.err = MSG_OK;
  ist8310_online = true;
  return MSG_OK;
}

/*
 * Reads 3-axis calibrated magnetic field.
 * Burst reads 6 bytes starting from DATAX_L (0x03 to 0x08), exactly following
 * the proven ArduPilot AP_Compass_IST8310 architecture.
 * Triggers next asynchronous conversion before exiting.
 */
msg_t ist8310_read(ist8310_data_t *data) {
  if (!ist8310_online || data == NULL) {
    return MSG_RESET;
  }

  /*
   * Burst read 6 data registers starting from DATAX_L (0x03 to 0x08).
   * Reading registers automatically latches the data and clears DRDY.
   */
  uint8_t raw_bytes[6];
  msg_t status = ist8310_read_burst(IST8310_REG_DATAX_L, raw_bytes, sizeof(raw_bytes));

  if (status != MSG_OK) {
    data->err_stage = 2; /* I2C burst read failure */
    data->healthy = false;
    return MSG_RESET;
  }

  memcpy(data->raw_bytes, raw_bytes, 6);

  /* Combine into 16-bit signed integers (Little-Endian: Low byte first) */
  int16_t raw_x = (int16_t)(((uint16_t)raw_bytes[1] << 8) | raw_bytes[0]);
  int16_t raw_y = (int16_t)(((uint16_t)raw_bytes[3] << 8) | raw_bytes[2]);
  int16_t raw_z = (int16_t)(((uint16_t)raw_bytes[5] << 8) | raw_bytes[4]);

  /*
   * Board mounting alignment for onboard IST8310 on Pixhawk 2.4.8:
   * Raw IST8310 sensor axes are left-handed relative to Body FRD:
   *   - Raw X points Backward -> negate raw_x (+X Forward)
   *   - Raw Y already points Right (+Y Right)
   *   - Raw Z already points Down (+Z Down)
   * Empirically verified on COM38 across Pitch (-36.3 deg) and Roll (+39.0 deg).
   */
  raw_x = -raw_x;

  /*
   * Allow 2ms for internal state machine recovery after burst read,
   * then trigger the NEXT measurement.
   */
  chThdSleepMilliseconds(2);
  ist8310_write_reg(IST8310_REG_CNTL1, IST8310_CNTL1_SINGLE);

  /*
   * Defensive check: Check if all bytes are frozen 0x00 or 0xFF.
   */
  if ((raw_bytes[0] == 0x00 && raw_bytes[1] == 0x00 && raw_bytes[2] == 0x00 &&
       raw_bytes[3] == 0x00 && raw_bytes[4] == 0x00 && raw_bytes[5] == 0x00) ||
      (raw_bytes[0] == 0xFF && raw_bytes[1] == 0xFF && raw_bytes[2] == 0xFF &&
       raw_bytes[3] == 0xFF && raw_bytes[4] == 0xFF && raw_bytes[5] == 0xFF)) {
    data->err_stage = 3; /* Frozen all zeros or all 0xFF */
    data->healthy = false;
    return MSG_RESET;
  }

  /*
   * Convert raw counts to physical Gauss units in body frame and subtract configured offset.
   * Hard-iron bias offset is configured from Layer 3 (Estimation / Calibration).
   */
  float gx = ((float)raw_x * IST8310_SCALE_GAUSS) - mag_offset[0];
  float gy = ((float)raw_y * IST8310_SCALE_GAUSS) - mag_offset[1];
  float gz = ((float)raw_z * IST8310_SCALE_GAUSS) - mag_offset[2];

  data->mag_gauss[0] = gx;
  data->mag_gauss[1] = gy;
  data->mag_gauss[2] = gz;

  data->mag_ut[0] = gx * 100.0f;
  data->mag_ut[1] = gy * 100.0f;
  data->mag_ut[2] = gz * 100.0f;

  data->field_norm = sqrtf(gx * gx + gy * gy + gz * gz);

  data->err_stage = 0;
  data->healthy = true;
  ist8310_sample_count++;

  return MSG_OK;
}

bool ist8310_is_online(void) {
  return ist8310_online;
}

uint8_t ist8310_get_device_id(void) {
  return ist8310_device_id;
}

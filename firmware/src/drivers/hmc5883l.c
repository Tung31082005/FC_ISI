/**
 * @file    hmc5883l.c
 * @brief   Honeywell HMC5883L External Magnetometer Driver Implementation for Pixhawk 2.4.8.
 *          Operates on I2C1 (External GPS / I2C Port on PB8 SCL / PB9 SDA).
 */

#include "hmc5883l.h"
#include "i2c_bus.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

/*
 * Scale factor for +/- 1.3 Gauss range: 1090 LSB / Gauss
 */
#define HMC5883L_SENSITIVITY_GAUSS  (1.0f / 1090.0f)
#define HMC5883L_GAUSS_TO_UT        100.0f

static bool             hmc_online       = false;
static uint32_t         hmc_sample_count = 0;
static hmc5883l_diag_t  hmc_diag;
static hmc5883l_data_t  cached_data;

/*
 * Hard-Iron Bias Offset vector in Gauss [X0, Y0, Z0]
 */
static float mag_offset[3] = {0.0f, 0.0f, 0.0f};
static uint8_t mag_rotation = 1U; /* Default: ROTATION_ROLL_180 */

void hmc5883l_set_rotation(uint8_t rot) {
  mag_rotation = (rot <= 5U) ? rot : 1U;
}

void hmc5883l_set_offsets(float x_off, float y_off, float z_off) {
  mag_offset[0] = x_off;
  mag_offset[1] = y_off;
  mag_offset[2] = z_off;
}

void hmc5883l_get_offsets(float *x_off, float *y_off, float *z_off) {
  if (x_off != NULL) *x_off = mag_offset[0];
  if (y_off != NULL) *y_off = mag_offset[1];
  if (z_off != NULL) *z_off = mag_offset[2];
}

bool hmc5883l_is_online(void) {
  return hmc_online;
}

const hmc5883l_diag_t *hmc5883l_get_diag(void) {
  return &hmc_diag;
}

void hmc5883l_get_data(hmc5883l_data_t *data) {
  if (data != NULL) {
    chSysLock();
    *data = cached_data;
    chSysUnlock();
  }
}

/*
 * Internal register write helper on I2C1
 */
static msg_t hmc_write_reg(uint8_t reg, uint8_t val) {
  uint8_t tx[2] = { reg, val };
  msg_t status = MSG_RESET;

  for (uint8_t retry = 0; retry < 3; retry++) {
    i2cAcquireBus(&I2CD1);
    status = i2cMasterTransmitTimeout(&I2CD1, HMC5883L_I2C_ADDR,
                                      tx, 2, NULL, 0,
                                      TIME_MS2I(20));
    if (status != MSG_OK) {
      hmc_diag.i2c_err = i2cGetErrors(&I2CD1);
    }
    i2cReleaseBus(&I2CD1);

    if (status == MSG_OK) {
      break;
    }
    if (status == MSG_TIMEOUT) {
      i2c_bus_recover(&I2CD1);
    }
    chThdSleepMilliseconds(1);
  }

  return status;
}

/*
 * Internal register read helper on I2C1
 */
static msg_t hmc_read_reg(uint8_t reg, uint8_t *val) {
  msg_t status = MSG_RESET;

  for (uint8_t retry = 0; retry < 3; retry++) {
    i2cAcquireBus(&I2CD1);
    status = i2cMasterTransmitTimeout(&I2CD1, HMC5883L_I2C_ADDR,
                                      &reg, 1, val, 1,
                                      TIME_MS2I(20));
    if (status != MSG_OK) {
      hmc_diag.i2c_err = i2cGetErrors(&I2CD1);
    }
    i2cReleaseBus(&I2CD1);

    if (status == MSG_OK) {
      break;
    }
    if (status == MSG_TIMEOUT) {
      i2c_bus_recover(&I2CD1);
    }
    chThdSleepMilliseconds(1);
  }

  return status;
}

msg_t hmc5883l_init(void) {
  memset(&hmc_diag, 0, sizeof(hmc_diag));
  memset(&cached_data, 0, sizeof(cached_data));
  hmc_online = false;

  /*
   * 1. Check ID Registers (0x0A, 0x0B, 0x0C) -> Expected 'H' (0x48), '4' (0x34), '3' (0x33)
   */
  uint8_t id_a = 0, id_b = 0, id_c = 0;
  hmc_read_reg(HMC5883L_REG_ID_A, &id_a);
  hmc_read_reg(HMC5883L_REG_ID_B, &id_b);
  hmc_read_reg(HMC5883L_REG_ID_C, &id_c);

  hmc_diag.id_a = id_a;
  hmc_diag.id_b = id_b;
  hmc_diag.id_c = id_c;

  if (id_a != 0x48U || id_b != 0x34U || id_c != 0x33U) {
    return MSG_RESET;
  }

  /*
   * 2. Configure Configuration Register A (0x00):
   *    MA[1:0] = 11 (8 samples averaged)
   *    DO[2:0] = 110 (75 Hz output rate)
   *    MS[1:0] = 00 (Normal measurement mode)
   *    -> Value = 0x78
   */
  msg_t status = hmc_write_reg(HMC5883L_REG_CONFIG_A, 0x78U);
  if (status != MSG_OK) {
    return MSG_RESET;
  }

  /*
   * 3. Configure Configuration Register B (0x01):
   *    GN[2:0] = 001 (+/- 1.3 Gauss, 1090 LSB/Gauss)
   *    -> Value = 0x20
   */
  status = hmc_write_reg(HMC5883L_REG_CONFIG_B, 0x20U);
  if (status != MSG_OK) {
    return MSG_RESET;
  }

  /*
   * 4. Configure Mode Register (0x02):
   *    MD[1:0] = 00 (Continuous-measurement mode)
   *    -> Value = 0x00
   */
  status = hmc_write_reg(HMC5883L_REG_MODE, 0x00U);
  if (status != MSG_OK) {
    return MSG_RESET;
  }

  chThdSleepMilliseconds(15); /* Wait for first measurement */

  hmc_online = true;
  hmc_diag.online = true;
  return MSG_OK;
}

msg_t hmc5883l_read(hmc5883l_data_t *data) {
  if (!hmc_online) {
    return MSG_RESET;
  }

  uint8_t reg_start = HMC5883L_REG_DATA_X_MSB;
  uint8_t rx[6];
  msg_t status = MSG_RESET;

  for (uint8_t retry = 0; retry < 3; retry++) {
    i2cAcquireBus(&I2CD1);
    status = i2cMasterTransmitTimeout(&I2CD1, HMC5883L_I2C_ADDR,
                                      &reg_start, 1,
                                      rx, 6,
                                      TIME_MS2I(20));
    if (status != MSG_OK) {
      hmc_diag.i2c_err = i2cGetErrors(&I2CD1);
    }
    i2cReleaseBus(&I2CD1);

    if (status == MSG_OK) {
      break;
    }
    if (status == MSG_TIMEOUT) {
      i2c_bus_recover(&I2CD1);
    }
    chThdSleepMilliseconds(1);
  }

  if (status != MSG_OK) {
    hmc_diag.read_err_count++;
    chSysLock();
    cached_data.healthy = false;
    chSysUnlock();
    if (data != NULL) {
      data->healthy = false;
    }
    return status;
  }

  /*
   * HMC5883L Byte Layout:
   *   rx[0]: X MSB, rx[1]: X LSB
   *   rx[2]: Z MSB, rx[3]: Z LSB  <-- Note Z comes before Y!
   *   rx[4]: Y MSB, rx[5]: Y LSB
   */
  int16_t x_raw = (int16_t)(((uint16_t)rx[0] << 8) | rx[1]);
  int16_t z_raw = (int16_t)(((uint16_t)rx[2] << 8) | rx[3]);
  int16_t y_raw = (int16_t)(((uint16_t)rx[4] << 8) | rx[5]);

  /* Reject ADC overflow (-4096 = 0xF000) */
  if (x_raw == -4096 || y_raw == -4096 || z_raw == -4096) {
    chSysLock();
    cached_data.healthy = false;
    chSysUnlock();
    if (data != NULL) {
      data->healthy = false;
    }
    return MSG_RESET;
  }

  float xs = (float)x_raw * HMC5883L_SENSITIVITY_GAUSS;
  float ys = (float)y_raw * HMC5883L_SENSITIVITY_GAUSS;
  float zs = (float)z_raw * HMC5883L_SENSITIVITY_GAUSS;
  float xb, yb, zb;

  /* Apply configured external compass board rotation (PARAM_CAL_MAG_ROT) */
  switch (mag_rotation) {
    case 0U: /* ROTATION_NONE */
      xb = xs;  yb = ys;  zb = zs;  break;
    case 2U: /* ROTATION_ROLL_180_YAW_90 */
      xb = ys;  yb = xs;  zb = -zs; break;
    case 3U: /* ROTATION_YAW_90 */
      xb = -ys; yb = xs;  zb = zs;  break;
    case 4U: /* ROTATION_YAW_180 */
      xb = -xs; yb = -ys; zb = zs;  break;
    case 5U: /* ROTATION_YAW_270 */
      xb = ys;  yb = -xs; zb = zs;  break;
    case 1U: /* ROTATION_ROLL_180 (Default GPS Mast) */
    default:
      xb = xs;  yb = -ys; zb = -zs; break;
  }

  float x_gauss = xb - mag_offset[0];
  float y_gauss = yb - mag_offset[1];
  float z_gauss = zb - mag_offset[2];

  /* Calculate 2D horizontal magnetic azimuth heading */
  float heading_rad = atan2f(-y_gauss, x_gauss);
  float heading_deg = heading_rad * (180.0f / (float)M_PI);
  if (heading_deg < 0.0f) {
    heading_deg += 360.0f;
  }

  chSysLock();
  cached_data.mag_gauss[0] = x_gauss;
  cached_data.mag_gauss[1] = y_gauss;
  cached_data.mag_gauss[2] = z_gauss;

  cached_data.mag_uT[0] = x_gauss * HMC5883L_GAUSS_TO_UT;
  cached_data.mag_uT[1] = y_gauss * HMC5883L_GAUSS_TO_UT;
  cached_data.mag_uT[2] = z_gauss * HMC5883L_GAUSS_TO_UT;

  cached_data.heading_deg = heading_deg;

  hmc_sample_count++;
  cached_data.sample_count = hmc_sample_count;
  cached_data.healthy = true;

  if (data != NULL) {
    *data = cached_data;
  }
  chSysUnlock();

  return MSG_OK;
}

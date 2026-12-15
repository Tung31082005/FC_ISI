/**
 * @file    px4flow.c
 * @brief   PX4FLOW Optical Flow & Ultrasonic Sonar Smart Camera Driver Implementation.
 *          Operates on external I2C1 bus (PB8 SCL / PB9 SDA).
 */

#include "px4flow.h"
#include "i2c_bus.h"
#include "hrt.h"
#include <string.h>

#define PX4FLOW_MIN_QUALITY         50U
#define PX4FLOW_SONAR_MIN_M         0.31f
#define PX4FLOW_SONAR_MAX_M         5.00f
#define PX4FLOW_SONAR_MAX_AGE_US    1000000U

static bool           flow_online       = false;
static uint32_t       flow_sample_count = 0;
static px4flow_diag_t flow_diag;
static px4flow_data_t cached_data;

/*
 * Safe little-endian byte unpacking helpers (avoids unaligned pointer casts)
 */
static uint16_t unpack_u16_le(const uint8_t *p) {
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static int16_t unpack_i16_le(const uint8_t *p) {
  return (int16_t)unpack_u16_le(p);
}

static uint32_t unpack_u32_le(const uint8_t *p) {
  return (uint32_t)p[0] |
         ((uint32_t)p[1] << 8) |
         ((uint32_t)p[2] << 16) |
         ((uint32_t)p[3] << 24);
}

/*
 * Internal burst register read helper on I2C1
 */
static msg_t px4flow_read_regs(uint8_t addr, uint8_t reg, uint8_t *rx, size_t len) {
  msg_t status = MSG_RESET;

  for (uint8_t retry = 0; retry < 3U; retry++) {
    i2cAcquireBus(&I2CD1);
    status = i2cMasterTransmitTimeout(&I2CD1, (i2caddr_t)addr,
                                      &reg, 1, rx, len,
                                      TIME_MS2I(20));
    if (status != MSG_OK) {
      flow_diag.i2c_err = i2cGetErrors(&I2CD1);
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

bool px4flow_is_online(void) {
  return flow_online;
}

const px4flow_diag_t *px4flow_get_diag(void) {
  return &flow_diag;
}

void px4flow_get_data(px4flow_data_t *data) {
  if (data != NULL) {
    chSysLock();
    *data = cached_data;
    chSysUnlock();
  }
}

msg_t px4flow_init(void) {
  memset(&flow_diag, 0, sizeof(flow_diag));
  memset(&cached_data, 0, sizeof(cached_data));
  flow_online = false;

  uint8_t rx[PX4FLOW_INTEGRAL_FRAME_LEN];

  for (uint8_t addr = PX4FLOW_I2C_ADDR_MIN; addr <= PX4FLOW_I2C_ADDR_MAX; addr++) {
    /* Prefer 25-byte integral frame (register 0x16) */
    if (px4flow_read_regs(addr, PX4FLOW_REG_INTEGRAL_FRAME, rx, PX4FLOW_INTEGRAL_FRAME_LEN) == MSG_OK) {
      flow_diag.i2c_addr      = addr;
      flow_diag.integral_mode = true;
      flow_diag.online        = true;
      flow_online             = true;
      return MSG_OK;
    }

    /* Fall back to 22-byte legacy frame (register 0x00) */
    if (px4flow_read_regs(addr, PX4FLOW_REG_FRAME, rx, PX4FLOW_FRAME_LEN) == MSG_OK) {
      flow_diag.i2c_addr      = addr;
      flow_diag.integral_mode = false;
      flow_diag.online        = true;
      flow_online             = true;
      return MSG_OK;
    }
  }

  return MSG_RESET;
}

msg_t px4flow_read(px4flow_data_t *data) {
  if (!flow_online) {
    return MSG_RESET;
  }

  uint8_t rx[PX4FLOW_INTEGRAL_FRAME_LEN];
  msg_t status;

  if (flow_diag.integral_mode) {
    status = px4flow_read_regs(flow_diag.i2c_addr, PX4FLOW_REG_INTEGRAL_FRAME, rx, PX4FLOW_INTEGRAL_FRAME_LEN);
  } else {
    status = px4flow_read_regs(flow_diag.i2c_addr, PX4FLOW_REG_FRAME, rx, PX4FLOW_FRAME_LEN);
  }

  if (status != MSG_OK) {
    flow_diag.read_err_count++;
    chSysLock();
    cached_data.healthy = false;
    chSysUnlock();
    if (data != NULL) {
      data->healthy = false;
    }
    return status;
  }

  px4flow_data_t next;
  memset(&next, 0, sizeof(next));

  if (flow_diag.integral_mode) {
    next.frame_count             = unpack_u16_le(&rx[0]);
    int16_t flow_x_int           = unpack_i16_le(&rx[2]);
    int16_t flow_y_int           = unpack_i16_le(&rx[4]);
    int16_t gyro_x_int           = unpack_i16_le(&rx[6]);
    int16_t gyro_y_int           = unpack_i16_le(&rx[8]);
    int16_t gyro_z_int           = unpack_i16_le(&rx[10]);
    next.integration_timespan_us = unpack_u32_le(&rx[12]);
    next.sonar_timestamp_us      = unpack_u32_le(&rx[16]);
    int16_t ground_dist_mm       = unpack_i16_le(&rx[20]);
    int16_t gyro_temp_cd         = unpack_i16_le(&rx[22]);
    next.quality                 = rx[24];

    next.flow_x_rad        = (float)flow_x_int * 1.0e-4f;
    next.flow_y_rad        = (float)flow_y_int * 1.0e-4f;
    next.gyro_x_rad        = (float)gyro_x_int * 1.0e-4f;
    next.gyro_y_rad        = (float)gyro_y_int * 1.0e-4f;
    next.gyro_z_rad        = (float)gyro_z_int * 1.0e-4f;
    next.ground_distance_m = (float)ground_dist_mm * 0.001f;
    next.gyro_temp_c       = (float)gyro_temp_cd * 0.01f;
    next.sonar_valid       = (next.ground_distance_m >= PX4FLOW_SONAR_MIN_M &&
                              next.ground_distance_m <= PX4FLOW_SONAR_MAX_M &&
                              next.sonar_timestamp_us < PX4FLOW_SONAR_MAX_AGE_US);

    if (next.frame_count > 0U && next.integration_timespan_us > 0U) {
      float dt_s = (float)next.integration_timespan_us * 1.0e-6f;
      next.flow_rate_x_rad_s = next.flow_x_rad / dt_s;
      next.flow_rate_y_rad_s = next.flow_y_rad / dt_s;

      if (next.sonar_valid && next.quality >= PX4FLOW_MIN_QUALITY) {
        float gyro_rate_x = next.gyro_x_rad / dt_s;
        float gyro_rate_y = next.gyro_y_rad / dt_s;
        next.flow_comp_m_x =  (next.flow_rate_y_rad_s - gyro_rate_y) * next.ground_distance_m;
        next.flow_comp_m_y = -(next.flow_rate_x_rad_s - gyro_rate_x) * next.ground_distance_m;
      }
    }
  } else {
    next.frame_count             = unpack_u16_le(&rx[0]);
    next.flow_comp_m_x           = (float)unpack_i16_le(&rx[6]) * 0.001f;
    next.flow_comp_m_y           = (float)unpack_i16_le(&rx[8]) * 0.001f;
    int16_t qual_raw             = unpack_i16_le(&rx[10]);
    if (qual_raw < 0) {
      next.quality = 0U;
    } else if (qual_raw > 255) {
      next.quality = 255U;
    } else {
      next.quality = (uint8_t)qual_raw;
    }
    next.sonar_timestamp_us      = (uint32_t)rx[19] * 1000U;
    next.ground_distance_m       = (float)unpack_i16_le(&rx[20]) * 0.001f;
    next.sonar_valid             = (next.ground_distance_m >= PX4FLOW_SONAR_MIN_M &&
                                    next.ground_distance_m <= PX4FLOW_SONAR_MAX_M &&
                                    next.sonar_timestamp_us < PX4FLOW_SONAR_MAX_AGE_US);
    next.integration_timespan_us = 0U;
  }

  next.timestamp_us = (uint32_t)hrt_micros();
  next.healthy      = true;

  chSysLock();
  flow_sample_count++;
  next.sample_count = flow_sample_count;
  cached_data       = next;
  if (data != NULL) {
    *data = cached_data;
  }
  chSysUnlock();

  return MSG_OK;
}

msg_t px4flow_read_legacy(px4flow_legacy_frame_t *frame) {
  if (!flow_online || frame == NULL) {
    return MSG_RESET;
  }

  uint8_t rx[PX4FLOW_FRAME_LEN];
  msg_t status = px4flow_read_regs(flow_diag.i2c_addr, PX4FLOW_REG_FRAME, rx, PX4FLOW_FRAME_LEN);
  if (status != MSG_OK) {
    return status;
  }

  frame->frame_count        = unpack_u16_le(&rx[0]);
  frame->pixel_flow_x_sum   = unpack_i16_le(&rx[2]);
  frame->pixel_flow_y_sum   = unpack_i16_le(&rx[4]);
  frame->flow_comp_m_x      = unpack_i16_le(&rx[6]);
  frame->flow_comp_m_y      = unpack_i16_le(&rx[8]);
  frame->qual               = unpack_i16_le(&rx[10]);
  frame->gyro_x_rate        = unpack_i16_le(&rx[12]);
  frame->gyro_y_rate        = unpack_i16_le(&rx[14]);
  frame->gyro_z_rate        = unpack_i16_le(&rx[16]);
  frame->gyro_range         = rx[18];
  frame->sonar_timestamp_ms = rx[19];
  frame->ground_distance_mm = unpack_i16_le(&rx[20]);

  return MSG_OK;
}

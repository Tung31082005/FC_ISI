/**
 * @file    px4flow.h
 * @brief   PX4FLOW Optical Flow & Ultrasonic Sonar Smart Camera Driver.
 *          Operates on external I2C1 bus (PB8 SCL / PB9 SDA) at 7-bit addresses 0x42..0x49.
 */

#ifndef PX4FLOW_H
#define PX4FLOW_H

#include "ch.h"
#include "hal.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * PX4FLOW 7-bit I2C Address Range and Register Offsets
 */
#define PX4FLOW_I2C_ADDR_MIN          0x42U
#define PX4FLOW_I2C_ADDR_MAX          0x49U
#define PX4FLOW_I2C_ADDR_DEFAULT      0x42U

#define PX4FLOW_REG_FRAME             0x00U  /* 22-byte legacy i2c_frame */
#define PX4FLOW_REG_INTEGRAL_FRAME    0x16U  /* 25-byte i2c_integral_frame */

#define PX4FLOW_FRAME_LEN             22U
#define PX4FLOW_INTEGRAL_FRAME_LEN    26U

/*
 * Sensor Output Structure in SI Units
 */
typedef struct {
  float    flow_x_rad;              /* Integrated optical flow around X axis (rad) */
  float    flow_y_rad;              /* Integrated optical flow around Y axis (rad) */
  float    flow_rate_x_rad_s;       /* Angular optical flow rate X (rad/s) */
  float    flow_rate_y_rad_s;       /* Angular optical flow rate Y (rad/s) */
  float    gyro_x_rad;              /* Integrated onboard gyro X (rad) */
  float    gyro_y_rad;              /* Integrated onboard gyro Y (rad) */
  float    gyro_z_rad;              /* Integrated onboard gyro Z (rad) */
  float    flow_comp_m_x;           /* Ground-compensated velocity X (m/s) */
  float    flow_comp_m_y;           /* Ground-compensated velocity Y (m/s) */
  float    ground_distance_m;       /* Sonar ground distance (m), < 0.0f if unknown */
  float    gyro_temp_c;             /* Onboard gyro temperature (deg C) */
  uint32_t integration_timespan_us; /* Accumulation timespan (us) */
  uint32_t sonar_timestamp_us;      /* Time since last sonar update (us) */
  uint16_t frame_count;             /* Frame count since last readout / cumulative */
  uint8_t  quality;                 /* 0 = bad, 255 = maximum quality */
  bool     sonar_valid;             /* True when ground_distance_m > 0 and sonar fresh */
  bool     healthy;                 /* Data validity flag */
  uint32_t sample_count;            /* Cumulative successful reads */
  uint32_t timestamp_us;            /* Local FMU HRT timestamp (us) */
} px4flow_data_t;

/*
 * Diagnostic Structure
 */
typedef struct {
  bool       online;
  bool       integral_mode;         /* true = 0x16 integral frame, false = 0x00 legacy */
  uint8_t    i2c_addr;              /* Detected 7-bit I2C address (0x42..0x49) */
  i2cflags_t i2c_err;
  uint32_t   read_err_count;
} px4flow_diag_t;

/*
 * Legacy 22-byte Frame (Register 0x00) for raw CLI diagnostics
 */
typedef struct {
  uint16_t frame_count;
  int16_t  pixel_flow_x_sum;
  int16_t  pixel_flow_y_sum;
  int16_t  flow_comp_m_x;
  int16_t  flow_comp_m_y;
  int16_t  qual;
  int16_t  gyro_x_rate;
  int16_t  gyro_y_rate;
  int16_t  gyro_z_rate;
  uint8_t  gyro_range;
  uint8_t  sonar_timestamp_ms;
  int16_t  ground_distance_mm;
} px4flow_legacy_frame_t;

/**
 * @brief Probe and initialize PX4FLOW on external I2C1 bus (0x42..0x49).
 *        Prefers 0x16 integral frame; falls back to 0x00 legacy frame.
 * @return MSG_OK if detected, MSG_RESET otherwise.
 */
msg_t px4flow_init(void);

/**
 * @brief Read latest optical flow and sonar frame from PX4FLOW over I2C1.
 * @param[out] data Optional output pointer (may be NULL; updates internal cache)
 * @return MSG_OK on success, MSG_RESET or I2C error status on failure.
 */
msg_t px4flow_read(px4flow_data_t *data);

/**
 * @brief Get latest cached PX4FLOW reading atomically.
 */
void px4flow_get_data(px4flow_data_t *data);

/**
 * @brief Check if PX4FLOW is online.
 */
bool px4flow_is_online(void);

/**
 * @brief Get PX4FLOW diagnostic information.
 */
const px4flow_diag_t *px4flow_get_diag(void);

/**
 * @brief Read raw 22-byte legacy frame (register 0x00) for CLI diagnostics.
 */
msg_t px4flow_read_legacy(px4flow_legacy_frame_t *frame);

#ifdef __cplusplus
}
#endif

#endif /* PX4FLOW_H */

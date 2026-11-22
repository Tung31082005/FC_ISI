/**
 * @file    l3gd20.c
 * @brief   STMicroelectronics L3GD20 / L3GD20H 3-Axis Digital Gyroscope (SPI1) Driver Implementation.
 */

#include "l3gd20.h"
#include "board.h"
#include "hrt.h"
#include <string.h>

/*
 * SPI1 Configuration for L3GD20 / L3GD20H Gyroscope:
 * - Clock: APB2 (84MHz) / 8 = 10.5 MHz (Datasheet max is 10 MHz, 10.5 MHz runs reliably)
 * - Mode: SPI Mode 3 (CPOL=1, CPHA=1)
 * - Chip Select: PC13 (LINE_SPI1_CS_L3GD20)
 */
static const SPIConfig l3gd20_spicfg = {
  .circular = false,
  .end_cb   = NULL,
  .ssport   = GPIOC,
  .sspad    = GPIOC_SPI1_CS_L3GD20,
  .cr1      = SPI_CR1_BR_1 |               /* Prescaler /8 -> 10.5 MHz */
              SPI_CR1_CPOL | SPI_CR1_CPHA,  /* Mode 3 */
  .cr2      = 0
};

/*
 * Low-Speed SPI1 Configuration for Register Probing (656 kHz)
 */
static const SPIConfig l3gd20_spicfg_lowspeed = {
  .circular = false,
  .end_cb   = NULL,
  .ssport   = GPIOC,
  .sspad    = GPIOC_SPI1_CS_L3GD20,
  .cr1      = SPI_CR1_BR_2 | SPI_CR1_BR_1 | /* Prescaler /128 -> 656.25 kHz */
              SPI_CR1_CPOL | SPI_CR1_CPHA,  /* Mode 3 */
  .cr2      = 0
};

static l3g_type_t detected_model = L3G_TYPE_UNKNOWN;
static bool sensor_online = false;
static uint32_t sample_counter = 0;

/*
 * Zero-rate Gyroscope Bias Offset (dps)
 */
static float gyro_bias[3] = { 0.0f, 0.0f, 0.0f };
static bool bias_calibrated = false;

/*
 * Helper: Read single register over SPI1
 */
static uint8_t l3gd20_read_reg(uint8_t reg) {
  uint8_t tx[2];
  uint8_t rx[2];

  tx[0] = reg | L3GD20_SPI_READ_FLAG;
  tx[1] = 0x00U;

  spiAcquireBus(&SPID1);
  spiStart(&SPID1, &l3gd20_spicfg_lowspeed);
  spiSelect(&SPID1);
  spiExchange(&SPID1, 2, tx, rx);
  spiUnselect(&SPID1);
  spiReleaseBus(&SPID1);

  return rx[1];
}

/*
 * Helper: Write single register over SPI1
 */
static void l3gd20_write_reg(uint8_t reg, uint8_t val) {
  uint8_t tx[2];

  tx[0] = reg & ~L3GD20_SPI_READ_FLAG;
  tx[1] = val;

  spiAcquireBus(&SPID1);
  spiStart(&SPID1, &l3gd20_spicfg_lowspeed);
  spiSelect(&SPID1);
  spiSend(&SPID1, 2, tx);
  spiUnselect(&SPID1);
  spiReleaseBus(&SPID1);
}

/*
 * Reads the WHO_AM_I register (0x0F)
 */
uint8_t l3gd20_read_whoami(void) {
  return l3gd20_read_reg(L3GD20_REG_WHO_AM_I);
}

/*
 * Returns the detected hardware model
 */
l3g_type_t l3gd20_get_type(void) {
  return detected_model;
}

/*
 * Returns human-readable sensor model string
 */
const char* l3gd20_get_name(void) {
  switch (detected_model) {
    case L3G_TYPE_L3GD20H:
      return "L3GD20H";
    case L3G_TYPE_L3GD20:
      return "L3GD20";
    default:
      return "UNKNOWN";
  }
}

/*
 * Returns true if sensor is online and verified
 */
bool l3gd20_is_healthy(void) {
  return sensor_online;
}

/*
 * Probes and initializes the L3GD20 / L3GD20H Gyroscope on SPI1
 */
msg_t l3gd20_init(void) {
  /* Step 1: Ensure CS pin is HIGH initially */
  palSetLine(LINE_SPI1_CS_L3GD20);
  chThdSleepMilliseconds(10);

  /* Step 2: Probe WHO_AM_I register (0x0F) */
  uint8_t whoami = l3gd20_read_whoami();

  if (whoami == L3GD20H_WHO_AM_I_VAL) {
    detected_model = L3G_TYPE_L3GD20H;
  } else if (whoami == L3GD20_WHO_AM_I_VAL) {
    detected_model = L3G_TYPE_L3GD20;
  } else {
    /* Chip not found or different ID */
    detected_model = L3G_TYPE_UNKNOWN;
    sensor_online = false;
    return MSG_RESET;
  }

  sensor_online = true;

  /* Step 3: Configure CTRL_REG1
   * 0xFF = ODR: 760Hz, Cut-off: 100Hz, Normal Mode, X/Y/Z enabled
   */
  l3gd20_write_reg(L3GD20_REG_CTRL_REG1, L3GD20_CTRL_REG1_760HZ_BW100);
  chThdSleepMilliseconds(5);

  /* Step 4: Configure CTRL_REG2 (High-Pass Filter: Bypass) */
  l3gd20_write_reg(L3GD20_REG_CTRL_REG2, 0x00U);

  /* Step 5: Configure CTRL_REG3 (Interrupts: none initially) */
  l3gd20_write_reg(L3GD20_REG_CTRL_REG3, 0x00U);

  /* Step 6: Configure CTRL_REG4
   * 0x20 = Full Scale ±2000 dps (Sensitivity: 70 mdps/LSB), Continuous BDU, Little-endian
   */
  l3gd20_write_reg(L3GD20_REG_CTRL_REG4, L3GD20_CTRL_REG4_2000DPS);
  chThdSleepMilliseconds(5);

  /* Step 7: Configure CTRL_REG5 (FIFO disabled) */
  l3gd20_write_reg(L3GD20_REG_CTRL_REG5, 0x00U);

  /* Step 8: Re-verify WHO_AM_I to confirm communication integrity */
  uint8_t verify_id = l3gd20_read_whoami();
  if (verify_id != whoami) {
    sensor_online = false;
    return MSG_RESET;
  }

  /* Step 9: Calibrate static zero-rate bias (500 samples at rest) */
  bias_calibrated = false;
  gyro_bias[0] = 0.0f;
  gyro_bias[1] = 0.0f;
  gyro_bias[2] = 0.0f;

  float sum[3] = { 0.0f, 0.0f, 0.0f };
  const uint16_t cal_samples = 500;
  uint16_t valid_count = 0;

  for (uint16_t i = 0; i < cal_samples; i++) {
    l3gd20_data_t raw_sample;
    if (l3gd20_read(&raw_sample) == MSG_OK) {
      sum[0] += raw_sample.gyro_dps[0];
      sum[1] += raw_sample.gyro_dps[1];
      sum[2] += raw_sample.gyro_dps[2];
      valid_count++;
    }
    chThdSleepMilliseconds(2);
  }

  if (valid_count > 100) {
    gyro_bias[0] = sum[0] / (float)valid_count;
    gyro_bias[1] = sum[1] / (float)valid_count;
    gyro_bias[2] = sum[2] / (float)valid_count;
    bias_calibrated = true;
  }

  return MSG_OK;
}

/*
 * Reads raw 6-byte gyroscope rates, scales to SI (rad/s & deg/s), applies body frame rotation
 */
msg_t l3gd20_read(l3gd20_data_t *data) {
  if (!sensor_online) {
    return MSG_RESET;
  }

  /*
   * Multi-byte burst read starting at OUT_X_L (0x28)
   * Command byte: 0x80 (Read) | 0x40 (Auto-increment) | 0x28 = 0xC8
   */
  uint8_t tx[7];
  uint8_t rx[7];

  memset(tx, 0, sizeof(tx));
  tx[0] = L3GD20_REG_OUT_X_L | L3GD20_SPI_READ_FLAG | L3GD20_SPI_AUTO_INC;

  spiAcquireBus(&SPID1);
  spiStart(&SPID1, &l3gd20_spicfg);
  spiSelect(&SPID1);
  spiExchange(&SPID1, 7, tx, rx);
  spiUnselect(&SPID1);
  spiReleaseBus(&SPID1);

  /* Decode 16-bit signed angular velocity counts (Little-Endian: Low byte first) */
  int16_t raw_x = (int16_t)(((uint16_t)rx[2] << 8) | rx[1]);
  int16_t raw_y = (int16_t)(((uint16_t)rx[4] << 8) | rx[3]);
  int16_t raw_z = (int16_t)(((uint16_t)rx[6] << 8) | rx[5]);

  /* Scale to deg/s (Sensitivity at ±2000 dps is 70 mdps/LSB = 0.07 dps/LSB) */
  const float dps_scale = 0.070f;
  float dps_sensor_x = (float)raw_x * dps_scale;
  float dps_sensor_y = (float)raw_y * dps_scale;
  float dps_sensor_z = (float)raw_z * dps_scale;

  /*
   * Pixhawk FMUv2/v3 Hardware Orientation Mapping:
   * L3GD20 is rotated ROTATION_YAW_180 relative to the board forward axis:
   *   X_body = -X_sensor
   *   Y_body = -Y_sensor
   *   Z_body =  Z_sensor
   */
  float body_dps_x = -dps_sensor_x;
  float body_dps_y = -dps_sensor_y;
  float body_dps_z =  dps_sensor_z;

  /* Subtract static zero-rate bias */
  if (bias_calibrated) {
    body_dps_x -= gyro_bias[0];
    body_dps_y -= gyro_bias[1];
    body_dps_z -= gyro_bias[2];
  }

  /* Convert to rad/s */
  const float deg2rad = 3.14159265358979323846f / 180.0f;
  data->gyro_dps[0] = body_dps_x;
  data->gyro_dps[1] = body_dps_y;
  data->gyro_dps[2] = body_dps_z;

  data->gyro_rad_s[0] = body_dps_x * deg2rad;
  data->gyro_rad_s[1] = body_dps_y * deg2rad;
  data->gyro_rad_s[2] = body_dps_z * deg2rad;

  data->model = detected_model;
  data->timestamp_us = hrt_micros();
  data->sample_count = ++sample_counter;
  data->healthy = true;

  /* Optional: Read temperature register (0x26) */
  int8_t temp_raw = (int8_t)l3gd20_read_reg(L3GD20_REG_OUT_TEMP);
  data->temperature_c = (float)temp_raw;

  return MSG_OK;
}

/*
 * Low-level register read helper for diagnostics
 */
static uint8_t diag_probe_reg(const SPIConfig *cfg, uint8_t reg_cmd) {
  uint8_t tx[2];
  uint8_t rx[2];

  tx[0] = reg_cmd;
  tx[1] = 0x00U;
  rx[0] = 0x00U;
  rx[1] = 0x00U;

  spiAcquireBus(&SPID1);
  spiStart(&SPID1, cfg);
  spiSelect(&SPID1);
  spiExchange(&SPID1, 2, tx, rx);
  spiUnselect(&SPID1);
  spiReleaseBus(&SPID1);

  return rx[1];
}

/*
 * Executes low-level hardware diagnostics on SPI1 secondary sensor pins (PC13, PC15).
 */
void l3gd20_run_diag(l3g_diag_result_t *diag) {
  if (diag == NULL) return;

  memset(diag, 0, sizeof(*diag));

  /* Test 1: PC13 GPIO output toggling */
  palClearLine(LINE_SPI1_CS_L3GD20);
  chThdSleepMilliseconds(1);
  uint8_t low_c13 = palReadLine(LINE_SPI1_CS_L3GD20);
  palSetLine(LINE_SPI1_CS_L3GD20);
  chThdSleepMilliseconds(1);
  uint8_t high_c13 = palReadLine(LINE_SPI1_CS_L3GD20);
  diag->pc13_pin_toggles = (low_c13 == PAL_LOW && high_c13 == PAL_HIGH);

  /* Test 2: PC15 GPIO output toggling */
  palClearLine(LINE_SPI1_CS_LSM303);
  chThdSleepMilliseconds(1);
  uint8_t low_c15 = palReadLine(LINE_SPI1_CS_LSM303);
  palSetLine(LINE_SPI1_CS_LSM303);
  chThdSleepMilliseconds(1);
  uint8_t high_c15 = palReadLine(LINE_SPI1_CS_LSM303);
  diag->pc15_pin_toggles = (low_c15 == PAL_LOW && high_c15 == PAL_HIGH);

  /* Test 3: PC13 SPI Mode 3 (656 kHz) */
  static const SPIConfig cfg_c13_m3 = {
    .circular = false,
    .end_cb   = NULL,
    .ssport   = GPIOC,
    .sspad    = GPIOC_SPI1_CS_L3GD20,
    .cr1      = SPI_CR1_BR_2 | SPI_CR1_BR_1 | SPI_CR1_CPOL | SPI_CR1_CPHA,
    .cr2      = 0
  };
  diag->pc13_whoami_m3 = diag_probe_reg(&cfg_c13_m3, 0x8FU);

  /* Test 4: PC13 SPI Mode 0 (656 kHz) */
  static const SPIConfig cfg_c13_m0 = {
    .circular = false,
    .end_cb   = NULL,
    .ssport   = GPIOC,
    .sspad    = GPIOC_SPI1_CS_L3GD20,
    .cr1      = SPI_CR1_BR_2 | SPI_CR1_BR_1,
    .cr2      = 0
  };
  diag->pc13_whoami_m0 = diag_probe_reg(&cfg_c13_m0, 0x8FU);

  /* Test 5: PC15 SPI Mode 3 (LSM303D WHO_AM_I: 0x8F, expected 0x49) */
  static const SPIConfig cfg_c15_m3 = {
    .circular = false,
    .end_cb   = NULL,
    .ssport   = GPIOC,
    .sspad    = GPIOC_SPI1_CS_LSM303,
    .cr1      = SPI_CR1_BR_2 | SPI_CR1_BR_1 | SPI_CR1_CPOL | SPI_CR1_CPHA,
    .cr2      = 0
  };
  diag->pc15_whoami_m3 = diag_probe_reg(&cfg_c15_m3, 0x8FU);

  /* Test 6: PC15 SPI Mode 0 */
  static const SPIConfig cfg_c15_m0 = {
    .circular = false,
    .end_cb   = NULL,
    .ssport   = GPIOC,
    .sspad    = GPIOC_SPI1_CS_LSM303,
    .cr1      = SPI_CR1_BR_2 | SPI_CR1_BR_1,
    .cr2      = 0
  };
  diag->pc15_whoami_m0 = diag_probe_reg(&cfg_c15_m0, 0x8FU);
}

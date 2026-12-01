/**
 * @file    mpu6000.c
 * @brief   MPU-6000 6-DOF IMU (SPI1) Driver Implementation for Pixhawk 2.4.8.
 */

#include <string.h>
#include <stdbool.h>
#include "mpu6000.h"
#include "hrt.h"
#include "estimation/ahrs/mahony_ahrs.h"
#include "estimation/altitude/altitude_kf.h"
#include "estimation/position/position_kf.h"
#include "filters/filter_biquad.h"
#include "filters/filter_pt1.h"
#include "safety/safety.h"
#include "drivers/logger.h"
#include "control/flight_controller.h"
#include "comms/imu_stream.h"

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
 * Accelerometer Calibration Offsets (m/s^2) & Scale Factors
 */
static float accel_bias[3] = { 0.0f, 0.0f, 0.0f };
static float accel_scale_cal[3] = { 1.0f, 1.0f, 1.0f };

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

  /* Step 7: Digital Low Pass Filter (DLPF Profile from mpu6000.h) */
  mpu6000_write_reg(MPU6000_REG_CONFIG, MPU6000_DEFAULT_DLPF);

  /* Step 8: Gyroscope Full Scale (±2000 deg/s -> 16.4 LSB/dps) */
  mpu6000_write_reg(MPU6000_REG_GYRO_CONFIG, 0x18U);

  /* Step 9: Accelerometer Full Scale (±16g -> 2048 LSB/g) */
  mpu6000_write_reg(MPU6000_REG_ACCEL_CONFIG, 0x18U);

  /* Step 10: Configure INT pin (Push-Pull, Active High, Read-to-Clear) */
  mpu6000_write_reg(MPU6000_REG_INT_PIN_CFG, 0x10U);

  /* Step 11: Enable Data Ready (DRDY) interrupt generation */
  mpu6000_write_reg(MPU6000_REG_INT_ENABLE, 0x01U);

  /* Step 12: Re-verify WhoAmI after configuration */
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

  /* Snapshot calibration offsets/scales atomically */
  float g_bias[3], a_bias[3], a_scale[3];
  chSysLock();
  for (int i = 0; i < 3; i++) {
    g_bias[i]  = gyro_bias[i];
    a_bias[i]  = accel_bias[i];
    a_scale[i] = accel_scale_cal[i];
  }
  chSysUnlock();

  /* Scale Accelerometer (±16g -> 2048 LSB/g, 1g = 9.80665 m/s^2) */
  const float accel_raw_scale = 9.80665f / 2048.0f;
  data->accel_m_s2[0] = ((float)raw.accel_raw[0] * accel_raw_scale - a_bias[0]) * a_scale[0];
  data->accel_m_s2[1] = ((float)raw.accel_raw[1] * accel_raw_scale - a_bias[1]) * a_scale[1];
  data->accel_m_s2[2] = ((float)raw.accel_raw[2] * accel_raw_scale - a_bias[2]) * a_scale[2];

  /* Scale Temperature (Datasheet formula: Temp = raw / 340.0 + 36.53) */
  data->temp_deg_c = ((float)raw.temp_raw) / 340.0f + 36.53f;

  /* Scale Gyroscope (±2000 dps -> 16.4 LSB/dps) and subtract zero-rate bias */
  const float gyro_dps_scale = 1.0f / 16.4f;
  const float deg2rad = 3.141592653589793f / 180.0f;

  float g_dps_x = (float)raw.gyro_raw[0] * gyro_dps_scale - g_bias[0];
  float g_dps_y = (float)raw.gyro_raw[1] * gyro_dps_scale - g_bias[1];
  float g_dps_z = (float)raw.gyro_raw[2] * gyro_dps_scale - g_bias[2];

  data->gyro_dps[0] = g_dps_x;
  data->gyro_dps[1] = g_dps_y;
  data->gyro_dps[2] = g_dps_z;

  data->gyro_rad_s[0] = g_dps_x * deg2rad;
  data->gyro_rad_s[1] = g_dps_y * deg2rad;
  data->gyro_rad_s[2] = g_dps_z * deg2rad;

  data->timestamp_us = 0U;
  data->healthy = true;

  return MSG_OK;
}

/*
 * Calibrates gyroscope zero-rate offset while the board is held stationary (PX4 Stillness Check).
 * Rejects calibration with MSG_TIMEOUT if gyro or accel peak-to-peak spread exceeds threshold.
 */
msg_t mpu6000_calibrate_gyro(uint16_t num_samples) {
  if (num_samples == 0) {
    num_samples = 500U;
  }

  float sum[3] = { 0.0f, 0.0f, 0.0f };
  float g_min[3] = {  1e6f,  1e6f,  1e6f };
  float g_max[3] = { -1e6f, -1e6f, -1e6f };
  float a_min[3] = {  1e6f,  1e6f,  1e6f };
  float a_max[3] = { -1e6f, -1e6f, -1e6f };

  const float gyro_dps_scale = 1.0f / 16.4f;
  const float accel_ms2_scale = 9.80665f / 2048.0f;

  for (uint16_t i = 0; i < num_samples; i++) {
#if defined(HAL_USE_WDG) && (HAL_USE_WDG == TRUE)
    wdgReset(&WDGD1);
#endif
    mpu6000_raw_data_t raw;
    msg_t status = mpu6000_read_raw(&raw);
    if (status != MSG_OK) {
      return status;
    }

    for (int k = 0; k < 3; k++) {
      float gd = (float)raw.gyro_raw[k] * gyro_dps_scale;
      float am = (float)raw.accel_raw[k] * accel_ms2_scale;
      sum[k] += gd;
      if (gd < g_min[k]) g_min[k] = gd;
      if (gd > g_max[k]) g_max[k] = gd;
      if (am < a_min[k]) a_min[k] = am;
      if (am > a_max[k]) a_max[k] = am;
    }

    chThdSleepMilliseconds(2); /* 500 Hz sampling interval */
  }

  /* PX4 Stillness Gate: reject if board was moved or bumped during sampling */
  for (int k = 0; k < 3; k++) {
    if ((g_max[k] - g_min[k]) > 3.5f || (a_max[k] - a_min[k]) > 1.2f) {
      return MSG_TIMEOUT;
    }
  }

  chSysLock();
  gyro_bias[0] = sum[0] / (float)num_samples;
  gyro_bias[1] = sum[1] / (float)num_samples;
  gyro_bias[2] = sum[2] / (float)num_samples;
  gyro_calibrated = true;
  chSysUnlock();

  return MSG_OK;
}

void mpu6000_set_gyro_calib(const float bias_dps[3]) {
  if (bias_dps == NULL) {
    return;
  }
  chSysLock();
  gyro_bias[0] = bias_dps[0];
  gyro_bias[1] = bias_dps[1];
  gyro_bias[2] = bias_dps[2];
  gyro_calibrated = true;
  chSysUnlock();
}

void mpu6000_get_gyro_calib(float bias_dps[3]) {
  if (bias_dps == NULL) {
    return;
  }
  chSysLock();
  bias_dps[0] = gyro_bias[0];
  bias_dps[1] = gyro_bias[1];
  bias_dps[2] = gyro_bias[2];
  chSysUnlock();
}

bool mpu6000_is_gyro_calibrated(void) {
  return gyro_calibrated;
}

void mpu6000_set_accel_calib(const float bias[3], const float scale[3]) {
  if (bias != NULL) {
    accel_bias[0] = bias[0];
    accel_bias[1] = bias[1];
    accel_bias[2] = bias[2];
  }
  if (scale != NULL) {
    accel_scale_cal[0] = (scale[0] > 0.5f && scale[0] < 1.5f) ? scale[0] : 1.0f;
    accel_scale_cal[1] = (scale[1] > 0.5f && scale[1] < 1.5f) ? scale[1] : 1.0f;
    accel_scale_cal[2] = (scale[2] > 0.5f && scale[2] < 1.5f) ? scale[2] : 1.0f;
  }
}

/*
 * Global thread-safe latest IMU state updated at 1000 Hz
 */
static mpu6000_data_t latest_imu_data;
static volatile uint32_t imu_sample_counter = 0;

/*
 * Health Monitoring & Bus Diagnostics State
 */
static mpu6000_health_t imu_health = {
  .total_samples      = 0,
  .corrupted_packets  = 0,
  .timeouts           = 0,
  .bus_recoveries     = 0,
  .consecutive_errors = 0,
  .is_healthy         = true
};

/*
 * Hardware DRDY Interrupt State & Edge Timestamp (1 µs DWT resolution)
 */
static volatile uint32_t drdy_isr_timestamp_us = 0;
static volatile uint32_t drdy_event_counter = 0;

/*
 * EXTI15 Interrupt Service Routine Callback for MPU-6000 DRDY (PD15).
 * Called immediately upon physical rising edge by ChibiOS PAL interrupt handler.
 * Captures sub-microsecond timestamp via ARM Cortex-M4 DWT hardware cycle counter.
 */
static void mpu6000_drdy_cb(void *arg) {
  (void)arg;
  drdy_isr_timestamp_us = hrt_micros_isr();
  drdy_event_counter++;
}

/*
 * Automatic SPI1 Bus Recovery & Sensor Re-Initialization.
 * Executed at driver level when consecutive corrupted packets or timeouts exceed limit.
 */
static void mpu6000_recover_bus(void) {
  imu_health.bus_recoveries++;

  /* Step 1: Force de-assert chip select (Active LOW -> Set HIGH) */
  palSetLine(LINE_SPI1_CS_MPU);

  /* Step 2: Acquire bus to ensure no other thread is in-flight on SPI1 */
  spiAcquireBus(&SPID1);
  spiUnselect(&SPID1);
  spiStop(&SPID1);
  chThdSleepMilliseconds(2);

  /* Step 3: Re-start SPI1 with safe initial clock and release bus */
  spiStart(&SPID1, &mpu6000_spicfg_lowspeed);
  spiReleaseBus(&SPID1);

  /* Step 4: Issue software reset to MPU-6000 */
  mpu6000_write_reg(MPU6000_REG_PWR_MGMT_1, 0x80U);
  chThdSleepMilliseconds(50);

  /* Step 5: Check identity */
  uint8_t who = mpu6000_read_whoami();
  if (who == MPU6000_WHO_AM_I_VAL) {
    /* Step 6: Restore operational registers */
    mpu6000_write_reg(MPU6000_REG_USER_CTRL, 0x11U);
    chThdSleepMilliseconds(10);
    mpu6000_write_reg(MPU6000_REG_PWR_MGMT_1, 0x03U);
    chThdSleepMilliseconds(5);
    mpu6000_write_reg(MPU6000_REG_USER_CTRL, 0x10U);
    mpu6000_write_reg(MPU6000_REG_SMPLRT_DIV, 0x00U);
    mpu6000_write_reg(MPU6000_REG_CONFIG, MPU6000_DEFAULT_DLPF);
    mpu6000_write_reg(MPU6000_REG_GYRO_CONFIG, 0x18U);
    mpu6000_write_reg(MPU6000_REG_ACCEL_CONFIG, 0x18U);
    mpu6000_write_reg(MPU6000_REG_INT_PIN_CFG, 0x10U);
    mpu6000_write_reg(MPU6000_REG_INT_ENABLE, 0x01U);

    imu_health.consecutive_errors = 0;
    imu_health.is_healthy = true;
  }
}

/*
 * Dedicated Fast IMU Acquisition Thread (1000 Hz / HIGHPRIO).
 * Synchronized to physical MPU-6000 DRDY hardware interrupts on PD15 via palWaitLineTimeout.
 * Eliminates clock drift, filters corrupted frames, and executes automatic bus recovery.
 * Stack size increased to 1024 bytes to provide ample headroom for digital filtering.
 */
static THD_WORKING_AREA(waFastSensor, 2048);
static THD_FUNCTION(FastSensorThread, arg) {
  (void)arg;
  chRegSetThreadName("mpu6000_drdy");

  while (true) {
    /*
     * Wait for Hardware DRDY interrupt pulse on PD15 (LINE_MPU6000_DRDY).
     * With 1000 Hz DLPF, MPU-6000 asserts INT every 1.000 ms.
     * 3 ms watchdog timeout: if hardware DRDY fails, thread wakes up anyway.
     */
    msg_t res = palWaitLineTimeout(LINE_MPU6000_DRDY, TIME_MS2I(3));

    uint32_t edge_timestamp_us;
    if (res == MSG_OK) {
      /* Woken up by physical DRDY EXTI interrupt! Timestamp captured by DWT in ISR */
      edge_timestamp_us = drdy_isr_timestamp_us;
    } else {
      /* Timeout fallback: read DWT hardware microsecond clock directly */
      edge_timestamp_us = hrt_micros();
      imu_health.timeouts++;
      imu_health.consecutive_errors++;
    }

    mpu6000_data_t sample;
    msg_t read_status = mpu6000_read(&sample);

    /*
     * Layer 2 Physical Health & Sanity Verification:
     * Reject corrupted frames caused by loose wiring, SPI bus contention, or brownout.
     */
    bool packet_valid = (read_status == MSG_OK);
    if (packet_valid) {
      /* Detect All-Zeros (MISO shorted to GND or chip powered off) */
      if (sample.accel_m_s2[0] == 0.0f && sample.accel_m_s2[1] == 0.0f && sample.accel_m_s2[2] == 0.0f &&
          sample.gyro_dps[0] == 0.0f && sample.gyro_dps[1] == 0.0f && sample.gyro_dps[2] == 0.0f) {
        packet_valid = false;
      }
      /* Detect Temperature Out-of-Range (MPU-6000 rated: -40°C to +85°C) */
      if (sample.temp_deg_c < -40.0f || sample.temp_deg_c > 90.0f) {
        packet_valid = false;
      }
      /* Detect Acceleration Out-of-Range (> 20g / 200 m/s^2) */
      if (sample.accel_m_s2[0] > 200.0f || sample.accel_m_s2[0] < -200.0f ||
          sample.accel_m_s2[1] > 200.0f || sample.accel_m_s2[1] < -200.0f ||
          sample.accel_m_s2[2] > 200.0f || sample.accel_m_s2[2] < -200.0f) {
        packet_valid = false;
      }
    }

    if (packet_valid) {
      sample.timestamp_us = edge_timestamp_us;
      sample.healthy = true;

      imu_health.total_samples++;
      imu_health.consecutive_errors = 0;
      imu_health.is_healthy = true;

      /* Atomic Snapshot Copy (< 100 nanoseconds, zero race condition) */
      chSysLock();
      latest_imu_data = sample;
      imu_sample_counter++;
      chSysUnlock();

      /*
       * Layer 3: Mahony AHRS Attitude Estimation @ 1000 Hz.
       * Conforms to aviation NED/FRD standards and PX4 ROTATION_YAW_270.
       */
      static filter_biquad_t accel_biquad[3];
      static filter_pt1_t gyro_pt1[3];
      static bool biquad_init_done = false;
      static uint32_t last_ahrs_timestamp_us = 0;
      static bool ahrs_initialized = false;

      if (!biquad_init_done) {
        for (int i = 0; i < 3; i++) {
          filter_biquad_init_lowpass(&accel_biquad[i], 30.0f, 1000.0f);
          filter_pt1_init(&gyro_pt1[i], 80.0f, 1000.0f);
        }
        biquad_init_done = true;
      }

      /* Compute measured dt in seconds with sanity clamping [0.5ms, 5.0ms] */
      float dt;
      if (last_ahrs_timestamp_us == 0U) {
        dt = 0.001f;
      } else {
        uint32_t diff_us = edge_timestamp_us - last_ahrs_timestamp_us;
        dt = (float)diff_us * 1.0e-6f;
        if (dt < 0.0005f || dt > 0.005f) {
          dt = 0.001f;
        }
      }
      last_ahrs_timestamp_us = edge_timestamp_us;

      /*
       * Pixhawk 2.4.8 (FMUv2/v3) Physical IMU Mounting Orientation:
       * U506 MPU-6000 is rotated 270° clockwise / 90° CCW (PX4 ROTATION_YAW_270):
       *   Body X (Forward) = +Sensor Y
       *   Body Y (Right)   = -Sensor X
       *   Body Z (Down)    = +Sensor Z
       */
      const float gx_body =  sample.gyro_rad_s[1];
      const float gy_body = -sample.gyro_rad_s[0];
      const float gz_body =  sample.gyro_rad_s[2];

      const float ax_body_raw =  sample.accel_m_s2[1];
      const float ay_body_raw = -sample.accel_m_s2[0];
      const float az_body_raw =  sample.accel_m_s2[2];

      /*
       * Data Path Separation (Layer 3 Roadmap Mục 1.2 & Mục 3.1):
       * - Accel: 30Hz 2nd-order Butterworth Biquad (Transposed DF-II) rejects 180Hz blade vibration (>33dB)
       * - Gyro : Raw Gyro (with hardware 188Hz DLPF) without PT1/Notch to prevent phase lag in delta-theta integration.
       */
      const float ax_filt = filter_biquad_apply(&accel_biquad[0], ax_body_raw);
      const float ay_filt = filter_biquad_apply(&accel_biquad[1], ay_body_raw);
      const float az_filt = filter_biquad_apply(&accel_biquad[2], az_body_raw);

      if (!ahrs_initialized) {
        mahony_ahrs_init(NULL);
        mahony_ahrs_init_from_accel(ax_filt, ay_filt, az_filt, 0.0f);
        altitude_kf_init(NULL);
        ahrs_initialized = true;
      } else {
        mahony_ahrs_update_imu(gx_body, gy_body, gz_body,
                               ax_filt, ay_filt, az_filt,
                               dt);

        /* 1000Hz Inertial Prediction Step for Altitude & Position Estimators */
        ahrs_state_t ahrs_cur;
        bool ahrs_ok = mahony_ahrs_get_state(&ahrs_cur);

        /* Companion-computer IMU stream (micro-USB, Jetson VIO, replaces Xsens): calibrated,
         * unfiltered accel/gyro (body FRD) + Mahony attitude (FRD->NED Euler), averaged /
         * decimated inside imu_stream (no-op when streaming is off). */
        {
          const float acc_frd[3] = { ax_body_raw, ay_body_raw, az_body_raw };
          const float gyr_frd[3] = { gx_body, gy_body, gz_body };
          const float att_rpy[3] = { ahrs_cur.euler.roll, ahrs_cur.euler.pitch, ahrs_cur.euler.yaw };
          imu_stream_push(edge_timestamp_us, acc_frd, gyr_frd, sample.temp_deg_c,
                          true, gyro_calibrated,
                          (ahrs_ok && ahrs_cur.converged) ? att_rpy : NULL);
        }

        if (ahrs_ok) {
          altitude_kf_predict_imu(ax_filt, ay_filt, az_filt, &ahrs_cur.q, dt);
          position_kf_predict_imu(ax_filt, ay_filt, az_filt, &ahrs_cur.q, dt);

          /* Dynamic Crash / Flip-Over Safety Monitoring (Disabled in ACRO mode to allow inverted flight) */
          if (flight_controller_get_mode() != FLIGHT_MODE_ACRO) {
            safety_check_attitude_crash(ahrs_cur.roll_deg, ahrs_cur.pitch_deg,
                                        ahrs_cur.rates_deg,
                                        ahrs_cur.anomaly_detected,
                                        1);
          }
        }

        /* Layer 4: Master Fast Inner Loop (80Hz PT1 Gyro Filter + Rate PID + Quad-X Mixer -> AUX 1-4 @ 1000Hz) */
        const float gyro_filt[3] = {
          filter_pt1_apply(&gyro_pt1[0], gx_body),
          filter_pt1_apply(&gyro_pt1[1], gy_body),
          filter_pt1_apply(&gyro_pt1[2], gz_body)
        };
        flight_controller_update_fast_loop(gyro_filt, NULL);

        /* 1000Hz Dual Raw & Filtered Gyro Blackbox Logging (Non-blocking) */
        if (logger_is_active()) {
          log_fast_imu_packet_t fast_pkt;
          fast_pkt.timestamp_us = edge_timestamp_us;
          fast_pkt.gyro_raw[0] = gx_body;
          fast_pkt.gyro_raw[1] = gy_body;
          fast_pkt.gyro_raw[2] = gz_body;
          fast_pkt.gyro_filtered[0] = gyro_filt[0];
          fast_pkt.gyro_filtered[1] = gyro_filt[1];
          fast_pkt.gyro_filtered[2] = gyro_filt[2];
          logger_log_fast_imu(&fast_pkt);
        }
      }
    } else {
      imu_health.corrupted_packets++;
      imu_health.consecutive_errors++;

      /* Flag snapshot as unhealthy so AHRS/PID does not compute on corrupted data */
      chSysLock();
      latest_imu_data.healthy = false;
      chSysUnlock();

      /* If 5 consecutive failures occur, trigger SPI Bus Recovery */
      if (imu_health.consecutive_errors >= 5) {
        imu_health.is_healthy = false;
        mpu6000_recover_bus();
      }
    }
  }
}

/*
 * Spawns the dedicated high-priority IMU sampling thread running at 1000 Hz
 */
void mpu6000_start_thread(void) {
  /* Register EXTI callback and enable rising edge event on PD15 */
  palSetLineCallback(LINE_MPU6000_DRDY, mpu6000_drdy_cb, NULL);
  palEnableLineEvent(LINE_MPU6000_DRDY, PAL_EVENT_MODE_RISING_EDGE);

  chThdCreateStatic(waFastSensor, sizeof(waFastSensor), HIGHPRIO, FastSensorThread, NULL);
}

/*
 * Thread-safe atomic snapshot retrieval of the latest 1000 Hz IMU data
 */
void mpu6000_get_data(mpu6000_data_t *dest) {
  chSysLock();
  *dest = latest_imu_data;
  chSysUnlock();
}

/*
 * Returns the cumulative total number of 1000 Hz samples acquired
 */
uint32_t mpu6000_get_sample_count(void) {
  return imu_sample_counter;
}

/*
 * Returns the cumulative total number of hardware DRDY interrupts received
 */
uint32_t mpu6000_get_drdy_count(void) {
  return drdy_event_counter;
}

/*
 * Retrieves sensor health diagnostic counters and bus recovery status
 */
void mpu6000_get_health(mpu6000_health_t *dest) {
  chSysLock();
  *dest = imu_health;
  chSysUnlock();
}

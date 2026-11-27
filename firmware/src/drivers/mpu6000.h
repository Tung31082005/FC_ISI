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
#include "hrt.h"
#include <stdbool.h>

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

/*
 * MPU-6000 Digital Low-Pass Filter (DLPF) & Output Sampling Rate Options:
 *
 * MPU-6000 KHÔNG BỊ GIỚI HẠN Ở 1000 Hz. Con chip có thể chạy lên đến 8000 Hz (8 kHz)
 * ở con quay hồi chuyển (Gyro) tùy thuộc vào giá trị cấu hình thanh ghi CONFIG (0x1A):
 *
 * | DLPF_CFG | Gyro Output Rate | Gyro Bandwidth | Gyro Delay | Accel Rate | Accel Bandwidth | Ứng dụng khuyên dùng          |
 * |:--------:|:----------------:|:--------------:|:----------:|:----------:|:---------------:|:-----------------------------|
 * |    0     |     8000 Hz      |     256 Hz     |  0.98 ms   |  1000 Hz   |     260 Hz      | FPV Racing / Phản xạ siêu tốc|
 * |    1     |     1000 Hz      |     188 Hz     |  1.90 ms   |  1000 Hz   |     184 Hz      | UAV Tự hành (PX4/ArduPilot)  |
 * |    2     |     1000 Hz      |      98 Hz     |  2.80 ms   |  1000 Hz   |      94 Hz      | Khung máy bay rung động mạnh |
 * |    3     |     1000 Hz      |      42 Hz     |  4.80 ms   |  1000 Hz   |      44 Hz      | Khử rung cơ khí nặng         |
 * |    4     |     1000 Hz      |      20 Hz     |  8.30 ms   |  1000 Hz   |      21 Hz      | Lọc mềm dải thấp             |
 * |    5     |     1000 Hz      |      10 Hz     | 13.40 ms   |  1000 Hz   |      10 Hz      | Lọc chậm                     |
 * |    6     |     1000 Hz      |       5 Hz     | 18.60 ms   |  1000 Hz   |       5 Hz      | Băng thông hẹp tối đa        |
 */
#define MPU6000_DLPF_8KHZ_BW256     0x00U  /* 8 kHz Gyro (0.98ms delay) - FPV / Acro mode */
#define MPU6000_DLPF_1KHZ_BW188     0x01U  /* 1 kHz Gyro (1.9ms delay) - Chuẩn vàng Autonomous UAV */
#define MPU6000_DLPF_1KHZ_BW98      0x02U  /* 1 kHz Gyro (2.8ms delay) - Dành cho khung rung */
#define MPU6000_DLPF_1KHZ_BW42      0x03U  /* 1 kHz Gyro (4.8ms delay) - Khử rung sâu */
#define MPU6000_DLPF_1KHZ_BW20      0x04U  /* 1 kHz Gyro (8.3ms delay) */
#define MPU6000_DLPF_1KHZ_BW10      0x05U  /* 1 kHz Gyro (13.4ms delay) */
#define MPU6000_DLPF_1KHZ_BW5       0x06U  /* 1 kHz Gyro (18.6ms delay) */

/* Cấu hình DLPF mặc định khi khởi tạo */
#define MPU6000_DEFAULT_DLPF        MPU6000_DLPF_1KHZ_BW188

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
  uint32_t timestamp_us; /* True 1 µs hardware microsecond timestamp */
  bool healthy;          /* Validity flag (true = valid SI frame, false = corrupted/timeout) */
} mpu6000_data_t;

/**
 * @brief  Sensor health monitoring & diagnostic counters.
 */
typedef struct {
  uint32_t total_samples;      /* Total successfully read valid frames */
  uint32_t corrupted_packets;  /* Packets rejected (0x00, 0xFF, out-of-range) */
  uint32_t timeouts;           /* DRDY hardware interrupt timeouts */
  uint32_t bus_recoveries;     /* Number of SPI bus recovery reset cycles performed */
  uint8_t  consecutive_errors; /* Current consecutive error streak */
  bool     is_healthy;         /* Overall operational health flag */
} mpu6000_health_t;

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
 * @return MSG_OK on success, MSG_TIMEOUT if movement detected, MSG_RESET on SPI fault.
 */
msg_t mpu6000_calibrate_gyro(uint16_t num_samples);

/**
 * @brief  Sets/gets gyroscope zero-rate bias offsets (deg/s) and checks calibration state.
 */
void mpu6000_set_gyro_calib(const float bias_dps[3]);
void mpu6000_get_gyro_calib(float bias_dps[3]);
bool mpu6000_is_gyro_calibrated(void);

/**
 * @brief  Updates accelerometer bias (m/s^2) and scale factors dynamically.
 * @param  bias  Array of 3 zero-g offsets [X, Y, Z] in m/s^2.
 * @param  scale Array of 3 scale multipliers [X, Y, Z] (default 1.0f).
 */
void mpu6000_set_accel_calib(const float bias[3], const float scale[3]);

/**
 * @brief  Spawns the dedicated high-priority IMU sampling thread running at 1000 Hz.
 */
void mpu6000_start_thread(void);

/**
 * @brief  Thread-safe atomic snapshot retrieval of the latest 1000 Hz IMU data.
 * @param  dest Pointer to destination data struct.
 */
void mpu6000_get_data(mpu6000_data_t *dest);

/**
 * @brief  Returns the cumulative total number of 1000 Hz samples acquired.
 */
uint32_t mpu6000_get_sample_count(void);

/**
 * @brief  Returns the cumulative total number of hardware DRDY interrupts received.
 */
uint32_t mpu6000_get_drdy_count(void);

/**
 * @brief  Retrieves sensor health diagnostic counters and bus recovery status.
 * @param  dest Pointer to destination health struct.
 */
void mpu6000_get_health(mpu6000_health_t *dest);

#ifdef __cplusplus
}
#endif

#endif /* MPU6000_H */

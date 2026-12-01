/**
 * @file    lsm303d.h
 * @brief   STMicroelectronics LSM303D 3-Axis Digital Magnetometer (SPI1) Driver Header.
 *
 * Hardware connection on Pixhawk 2.4.8 (FMUv2/v3):
 *   - Bus: SPI1 (PA5 SCK, PA6 MISO, PA7 MOSI) - Shared with MPU-6000, MS5611, L3GD20
 *   - Chip Select (CS): PC15 (LINE_SPI1_CS_LSM303, Active-LOW)
 *   - Expected WHO_AM_I (0x0F): 0x49
 *   - Scale: ±4 Gauss -> 0.160 mgauss/LSB (0.000160 Gauss/LSB)
 */

#ifndef LSM303D_H
#define LSM303D_H

#include "ch.h"
#include "hal.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * LSM303D SPI Command Bitmasks
 */
#define LSM303D_SPI_READ_FLAG           0x80U
#define LSM303D_SPI_AUTO_INC            0x40U

/*
 * LSM303D Register Map
 */
#define LSM303D_REG_OUT_X_L_M           0x08U
#define LSM303D_REG_OUT_X_H_M           0x09U
#define LSM303D_REG_OUT_Y_L_M           0x0AU
#define LSM303D_REG_OUT_Y_H_M           0x0BU
#define LSM303D_REG_OUT_Z_L_M           0x0CU
#define LSM303D_REG_OUT_Z_H_M           0x0DU
#define LSM303D_REG_WHO_AM_I            0x0FU
#define LSM303D_REG_CTRL5               0x24U
#define LSM303D_REG_CTRL6               0x25U
#define LSM303D_REG_CTRL7               0x26U

#define LSM303D_WHO_AM_I_VAL            0x49U

/*
 * Configuration Values:
 * - CTRL5 (0x24): 0x70 -> TEMP_EN=0, M_RES=11 (High resolution, bits [6:5]), M_ODR=100 (50 Hz, bits [4:2])
 * - CTRL6 (0x25): 0x20 -> MFS = 01 (±4 Gauss)
 * - CTRL7 (0x26): 0x00 -> MD = 00 (Continuous-conversion mode)
 */
#define LSM303D_CTRL5_HIGHRES_50HZ      0x70U
#define LSM303D_CTRL6_4GAUSS            0x20U
#define LSM303D_CTRL7_CONTINUOUS        0x00U

#define LSM303D_SCALE_GAUSS             0.000160f
#define LSM303D_SCALE_UT                0.0160f

/**
 * @brief  LSM303D Physical Measurement Structure (Layer 2 Driver Output).
 */
typedef struct {
  float    mag_gauss[3];    /* Calibrated body frame magnetic field in Gauss [Bx, By, Bz] */
  float    mag_ut[3];       /* Calibrated body frame magnetic field in uT [Bx, By, Bz] */
  float    field_norm;      /* Total magnetic field magnitude in Gauss */
  uint32_t sample_count;    /* Total valid samples acquired */
  bool     healthy;         /* True if data conversion is valid */
} lsm303d_data_t;

msg_t lsm303d_init(void);
msg_t lsm303d_read(lsm303d_data_t *data);
bool lsm303d_is_online(void);
uint8_t lsm303d_get_device_id(void);
uint32_t lsm303d_get_sample_count(void);
void lsm303d_set_offsets(float x_off, float y_off, float z_off);
void lsm303d_get_offsets(float *x_off, float *y_off, float *z_off);

#ifdef __cplusplus
}
#endif

#endif /* LSM303D_H */

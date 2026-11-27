/**
 * @file    hmc5883l.h
 * @brief   Honeywell HMC5883L / QST QMC5883 / LIS3MDL External Compass Driver.
 *          Targeted for external GPS mast modules connected to I2C1 (PB8/PB9).
 */

#ifndef HMC5883L_H
#define HMC5883L_H

#include "ch.h"
#include "hal.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HMC5883L_I2C_ADDR           0x1EU

/*
 * Configuration and Status Registers
 */
#define HMC5883L_REG_CONFIG_A       0x00U
#define HMC5883L_REG_CONFIG_B       0x01U
#define HMC5883L_REG_MODE           0x02U
#define HMC5883L_REG_DATA_X_MSB     0x03U
#define HMC5883L_REG_DATA_X_LSB     0x04U
#define HMC5883L_REG_DATA_Z_MSB     0x05U
#define HMC5883L_REG_DATA_Z_LSB     0x06U
#define HMC5883L_REG_DATA_Y_MSB     0x07U
#define HMC5883L_REG_DATA_Y_LSB     0x08U
#define HMC5883L_REG_STATUS         0x09U
#define HMC5883L_REG_ID_A           0x0AU  /* Expected 'H' (0x48) */
#define HMC5883L_REG_ID_B           0x0BU  /* Expected '4' (0x34) */
#define HMC5883L_REG_ID_C           0x0CU  /* Expected '3' (0x33) */

/*
 * Sensor Output Structure in SI Units (Gauss and Microtesla)
 */
typedef struct {
  float mag_gauss[3];    /* [X, Y, Z] in Gauss */
  float mag_uT[3];       /* [X, Y, Z] in microTesla (uT) */
  float heading_deg;     /* Azimuth heading 0.0 .. 359.9 deg */
  bool  healthy;         /* Data validity flag */
  uint32_t sample_count; /* Cumulative sample count */
} hmc5883l_data_t;

/*
 * Diagnostic Structure
 */
typedef struct {
  bool     online;
  uint8_t  id_a;
  uint8_t  id_b;
  uint8_t  id_c;
  i2cflags_t i2c_err;
  uint32_t read_err_count;
} hmc5883l_diag_t;

/**
 * @brief Initialize HMC5883L on external I2C1 bus.
 *        Configures 8-sample average, 75Hz ODR, +/-1.3 Gauss range, continuous mode.
 * @return MSG_OK if device detected and initialized, MSG_RESET otherwise.
 */
msg_t hmc5883l_init(void);

/**
 * @brief Read 3-axis magnetic field from HMC5883L over I2C1.
 *        Note: Register order in HMC5883L is X, Z, Y.
 * @param[out] data Pointer to output data structure
 * @return MSG_OK on success, MSG_RESET on bus error.
 */
msg_t hmc5883l_read(hmc5883l_data_t *data);

/**
 * @brief Get latest cached magnetometer reading.
 */
void hmc5883l_get_data(hmc5883l_data_t *data);

/**
 * @brief Check if external HMC5883L is online and healthy.
 */
bool hmc5883l_is_online(void);

/**
 * @brief Get diagnostic information.
 */
const hmc5883l_diag_t *hmc5883l_get_diag(void);

/**
 * @brief Set Hard-Iron offset calibration (in Gauss).
 */
void hmc5883l_set_offsets(float x_off, float y_off, float z_off);

/**
 * @brief Get current Hard-Iron offsets.
 */
void hmc5883l_get_offsets(float *x_off, float *y_off, float *z_off);

/**
 * @brief Set physical mounting rotation (0=NONE, 1=ROLL_180, 2=ROLL_180_YAW_90, 3=YAW_90, 4=YAW_180, 5=YAW_270).
 */
void hmc5883l_set_rotation(uint8_t rot);

#ifdef __cplusplus
}
#endif

#endif /* HMC5883L_H */

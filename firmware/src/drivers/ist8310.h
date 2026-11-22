/**
 * @file    ist8310.h
 * @brief   iSentek IST8310 3-Axis Digital Magnetometer Driver Header.
 *
 * Hardware connection on Pixhawk 2.4.8:
 *   - Bus: I2C2 (PB10 SCL, PB11 SDA) - Shared with TCA62724 RGB LED
 *   - 7-bit Slave Address: 0x0E
 *   - Expected Device ID (WAI register 0x00): 0x10
 *   - Resolution: 0.3 µT/LSB (0.003 Gauss/LSB)
 */

#ifndef IST8310_H
#define IST8310_H

#include "ch.h"
#include "hal.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * IST8310 I2C 7-bit Slave Address
 */
#define IST8310_I2C_ADDR                0x0EU

/*
 * IST8310 Register Map per iSentek Datasheet
 */
#define IST8310_REG_WAI                 0x00U  /* Device ID Register (Expected: 0x10) */
#define IST8310_DEVICE_ID               0x10U

#define IST8310_REG_STAT1               0x02U  /* Status Register 1 (DRDY bit 0) */
#define IST8310_STAT1_DRDY              0x01U  /* Data Ready */
#define IST8310_STAT1_DOR               0x02U  /* Data Overrun */

#define IST8310_REG_DATAX_L             0x03U  /* Output Data X Low byte */
#define IST8310_REG_DATAX_H             0x04U  /* Output Data X High byte */
#define IST8310_REG_DATAY_L             0x05U  /* Output Data Y Low byte */
#define IST8310_REG_DATAY_H             0x06U  /* Output Data Y High byte */
#define IST8310_REG_DATAZ_L             0x07U  /* Output Data Z Low byte */
#define IST8310_REG_DATAZ_H             0x08U  /* Output Data Z High byte */
#define IST8310_REG_STAT2               0x09U  /* Status Register 2 */

#define IST8310_REG_CNTL1               0x0AU  /* Control Register 1 (Mode selection) */
#define IST8310_CNTL1_STANDBY           0x00U  /* Standby mode */
#define IST8310_CNTL1_SINGLE            0x01U  /* Single measurement mode */

#define IST8310_REG_CNTL2               0x0BU  /* Control Register 2 (Software Reset) */
#define IST8310_CNTL2_SRST              0x01U  /* Software reset flag */

#define IST8310_REG_STR                 0x0CU  /* Self-test register */

#define IST8310_REG_TEMPL               0x1CU  /* Temperature output Low */
#define IST8310_REG_TEMPH               0x1DU  /* Temperature output High */

#define IST8310_REG_AVGCNTL             0x41U  /* Average Control Register */
#define IST8310_AVGCNTL_XZ_16           (4U)        /* 16 times average for X and Z */
#define IST8310_AVGCNTL_Y_16            (4U << 3U)  /* 16 times average for Y */

#define IST8310_REG_PDCNTL              0x42U  /* Pulse Duration Control Register */
#define IST8310_PDCNTL_NORMAL           0xC0U  /* Pulse duration normal */

/*
 * Sensitivity & Scale:
 * IST8310 output is 16-bit signed integer.
 * Scale: 0.3 µT/LSB = 0.003 Gauss/LSB
 */
#define IST8310_SCALE_GAUSS             0.003f
#define IST8310_SCALE_UT                0.3f

/**
 * @brief  IST8310 Physical Measurement Structure (Layer 2 Driver Output).
 */
typedef struct {
  float   mag_gauss[3];    /* Calibrated body frame magnetic field in Gauss [Bx, By, Bz] */
  float   mag_ut[3];       /* Calibrated body frame magnetic field in µT [Bx, By, Bz] */
  float   field_norm;      /* Total magnetic field magnitude in Gauss */
  uint8_t stat1;           /* Status Register 1 value */
  uint8_t raw_bytes[6];    /* Raw data bytes (X_L, X_H, Y_L, Y_H, Z_L, Z_H) */
  uint8_t err_stage;       /* Diagnostic: 0=OK, 1=timeout, 2=read_fail, 3=zero/ff, 4=init_fail */
  bool    healthy;         /* True if data conversion is valid */
} ist8310_data_t;

/**
 * @brief  IST8310 Initialization Diagnostic Structure.
 */
typedef struct {
  uint8_t    stage;        /* Step reached during init (1..7) */
  msg_t      err;          /* Return code of failing call */
  i2cflags_t i2c_err;      /* ChibiOS I2C error flags */
  uint8_t    wai;          /* Value read from WAI register */
  uint8_t    cntl2;        /* Value read from CNTL2 register */
  uint8_t    avg_val;      /* Default value in AVGCNTL (0x41) */
  uint8_t    pd_val;       /* Default value in PDCNTL (0x42) */
} ist8310_diag_t;

/**
 * @brief  Initializes the IST8310 magnetometer on I2C2.
 * @return MSG_OK on success, MSG_RESET on failure.
 */
msg_t ist8310_init(void);

/**
 * @brief  Triggers a new conversion and reads physical 3-axis magnetic field.
 * @param  data Pointer to destination data structure.
 * @return MSG_OK on success, MSG_RESET on failure.
 */
msg_t ist8310_read(ist8310_data_t *data);

/**
 * @brief  Returns pointer to the initialization diagnostic information.
 */
const ist8310_diag_t *ist8310_get_diag(void);

/**
 * @brief  Returns total count of successfully acquired samples.
 */
uint32_t ist8310_get_sample_count(void);

/**
 * @brief  Returns true if the IST8310 chip is online and recognized.
 */
bool ist8310_is_online(void);

/**
 * @brief  Returns the raw device ID read from WAI register.
 */
uint8_t ist8310_get_device_id(void);

/**
 * @brief  Configures hard-iron bias offset vector [X0, Y0, Z0] in Gauss.
 *         Passed down from Layer 3 (Estimation / Calibration parameters).
 */
void ist8310_set_offsets(float x_off, float y_off, float z_off);

/**
 * @brief  Retrieves configured hard-iron bias offset vector [X0, Y0, Z0] in Gauss.
 */
void ist8310_get_offsets(float *x_off, float *y_off, float *z_off);

#ifdef __cplusplus
}
#endif

#endif /* IST8310_H */

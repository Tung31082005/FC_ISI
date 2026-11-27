/**
 * @file    i2c_bus.h
 * @brief   Unified I2C Bus Management and Auto-Scanner for Pixhawk 2.4.8.
 *          Manages:
 *            - I2C1 (External GPS / I2C Port on PB8 SCL / PB9 SDA)
 *            - I2C2 (Internal Sensors on PB10 SCL / PB11 SDA)
 */

#ifndef I2C_BUS_H
#define I2C_BUS_H

#include "ch.h"
#include "hal.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * External and Internal I2C Bus Driver Instances
 */
#define I2C_EXT_BUS                 I2CD1
#define I2C_INT_BUS                 I2CD2

/**
 * @brief Initialize all I2C buses (I2C1 External & I2C2 Internal).
 *        Configures GPIO open-drain pull-ups, performs bus recovery if lines stuck,
 *        and starts both ChibiOS I2C drivers at 100 kHz.
 */
void i2c_bus_init(void);

/**
 * @brief Clear I2C1 bus (9 clock pulses on PB8 SCL to free stuck slave).
 */
void i2c1_bus_clear(void);

/**
 * @brief Clear I2C2 bus (9 clock pulses on PB10 SCL to free stuck slave).
 */
void i2c2_bus_clear(void);

/**
 * @brief Recover a locked I2C bus (stop driver, pulse SCL 9x, restart driver).
 */
void i2c_bus_recover(I2CDriver *i2cp);

/**
 * @brief Probe a specific 7-bit I2C address on an I2C driver.
 * @param i2cp Pointer to I2CD1 or I2CD2
 * @param addr 7-bit slave address (0x03..0x77)
 * @return true if ACK received, false on NACK or timeout
 */
bool i2c_bus_probe(I2CDriver *i2cp, uint8_t addr);

/**
 * @brief Identify known UAV sensors from 7-bit I2C address.
 * @param addr 7-bit slave address
 * @return String description or "Unknown"
 */
const char *i2c_bus_device_name(uint8_t addr);

/**
 * @brief Scan an I2C bus and output formatted report to a stream (e.g. CLI).
 * @param chp Output stream pointer
 * @param bus_num 1 for I2C1 (External), 2 for I2C2 (Internal), 0 for both
 */
void i2c_bus_scan_and_print(BaseSequentialStream *chp, uint8_t bus_num);

#ifdef __cplusplus
}
#endif

#endif /* I2C_BUS_H */

/**
 * @file    i2c_bus.c
 * @brief   Unified I2C Bus Management and Auto-Scanner Implementation for Pixhawk 2.4.8.
 */

#include "i2c_bus.h"
#include "chprintf.h"
#include <string.h>

/*
 * I2C1 (External) Configuration: 100kHz standard mode
 */
static const I2CConfig i2c1_cfg = {
  OPMODE_I2C,
  100000,
  STD_DUTY_CYCLE
};

/*
 * I2C2 (Internal) Configuration: 100kHz standard mode
 */
static const I2CConfig i2c2_cfg = {
  OPMODE_I2C,
  100000,
  STD_DUTY_CYCLE
};

void i2c1_bus_clear(void) {
  /* Set PB8 (SCL) as Output Open-Drain, PB9 (SDA) as Input Pull-Up */
  palSetPadMode(GPIOB, 8, PAL_MODE_OUTPUT_OPENDRAIN | PAL_STM32_OSPEED_HIGHEST);
  palSetPadMode(GPIOB, 9, PAL_MODE_INPUT_PULLUP);
  chThdSleepMilliseconds(2);

  /* Send 9 clock pulses on SCL */
  for (int i = 0; i < 9; i++) {
    palClearPad(GPIOB, 8);
    chThdSleepMicroseconds(5);
    palSetPad(GPIOB, 8);
    chThdSleepMicroseconds(5);
  }

  /* Restore Alternate Function 4 for I2C1 */
  palSetPadMode(GPIOB, 8, PAL_MODE_ALTERNATE(4) | PAL_STM32_OTYPE_OPENDRAIN |
                          PAL_STM32_PUPDR_PULLUP | PAL_STM32_OSPEED_HIGHEST);
  palSetPadMode(GPIOB, 9, PAL_MODE_ALTERNATE(4) | PAL_STM32_OTYPE_OPENDRAIN |
                          PAL_STM32_PUPDR_PULLUP | PAL_STM32_OSPEED_HIGHEST);
}

void i2c2_bus_clear(void) {
  /* Set PB10 (SCL) as Output Open-Drain, PB11 (SDA) as Input Pull-Up */
  palSetPadMode(GPIOB, 10, PAL_MODE_OUTPUT_OPENDRAIN | PAL_STM32_OSPEED_HIGHEST);
  palSetPadMode(GPIOB, 11, PAL_MODE_INPUT_PULLUP);
  chThdSleepMilliseconds(2);

  /* Send 9 clock pulses on SCL */
  for (int i = 0; i < 9; i++) {
    palClearPad(GPIOB, 10);
    chThdSleepMicroseconds(5);
    palSetPad(GPIOB, 10);
    chThdSleepMicroseconds(5);
  }

  /* Restore Alternate Function 4 for I2C2 */
  palSetPadMode(GPIOB, 10, PAL_MODE_ALTERNATE(4) | PAL_STM32_OTYPE_OPENDRAIN |
                          PAL_STM32_PUPDR_PULLUP | PAL_STM32_OSPEED_HIGHEST);
  palSetPadMode(GPIOB, 11, PAL_MODE_ALTERNATE(4) | PAL_STM32_OTYPE_OPENDRAIN |
                          PAL_STM32_PUPDR_PULLUP | PAL_STM32_OSPEED_HIGHEST);
}

void i2c_bus_init(void) {
  /* Initialize External Bus (I2C1) */
  i2c1_bus_clear();
  i2cStart(&I2CD1, &i2c1_cfg);

  /* Initialize Internal Bus (I2C2) */
  i2c2_bus_clear();
  i2cStart(&I2CD2, &i2c2_cfg);
}

void i2c_bus_recover(I2CDriver *i2cp) {
  i2cAcquireBus(i2cp);
  i2cStop(i2cp);
  if (i2cp == &I2CD1) {
    i2c1_bus_clear();
    i2cStart(&I2CD1, &i2c1_cfg);
  } else if (i2cp == &I2CD2) {
    i2c2_bus_clear();
    i2cStart(&I2CD2, &i2c2_cfg);
  }
  i2cReleaseBus(i2cp);
}

bool i2c_bus_probe(I2CDriver *i2cp, uint8_t addr) {
  uint8_t rx_buf = 0;

  i2cAcquireBus(i2cp);
  msg_t status = i2cMasterReceiveTimeout(i2cp, (i2caddr_t)addr, &rx_buf, 1, TIME_MS2I(8));
  if (status != MSG_OK) {
    (void)i2cGetErrors(i2cp);
  }
  i2cReleaseBus(i2cp);

  if (status == MSG_TIMEOUT) {
    /* Reset driver and clear bus if transaction locked */
    i2c_bus_recover(i2cp);
    return false;
  }

  return (status == MSG_OK);
}

const char *i2c_bus_device_name(uint8_t addr) {
  switch (addr) {
    case 0x0D: return "QMC5883L (External Compass / Magnetometer)";
    case 0x0E: return "IST8310 (3-Axis Magnetometer)";
    case 0x1E: return "HMC5883L / LIS3MDL (External Compass / Magnetometer)";
    case 0x1C: return "LIS3MDL Alt (3-Axis Magnetometer)";
    case 0x42:
    case 0x43:
    case 0x44:
    case 0x45:
    case 0x46:
    case 0x47:
    case 0x48:
    case 0x49: return "PX4Flow (Optical Flow Smart Camera)";
    case 0x55: return "TCA62724FMG (RGB LED Notification Controller)";
    case 0x68: return "MPU-6050 / ICM-20608 (6-DOF IMU)";
    case 0x69: return "MPU-6000 / MPU-9250 (6/9-DOF IMU)";
    case 0x76: return "MS5611 / BMP280 / SPL06 (Barometer)";
    case 0x77: return "BMP180 / MS5611 Alt (Barometer)";
    case 0x20:
    case 0x21:
    case 0x22:
    case 0x23:
    case 0x24:
    case 0x25:
    case 0x26:
    case 0x27: return "PCF8574 / PCA9554 (I/O Expander)";
    case 0x50:
    case 0x51:
    case 0x52:
    case 0x53:
    case 0x54:
    case 0x56:
    case 0x57: return "AT24Cxx (Serial EEPROM)";
    default:   return "Unknown I2C Device";
  }
}

static void scan_single_bus(BaseSequentialStream *chp, I2CDriver *i2cp, const char *bus_name, const char *bus_desc) {
  chprintf(chp, "\r\n--- Scanning %s (%s) ---\r\n", bus_name, bus_desc);
  chprintf(chp, "     0  1  2  3  4  5  6  7  8  9  A  B  C  D  E  F\r\n");

  uint8_t found_count = 0;
  uint8_t found_addrs[16];

  for (uint8_t row = 0; row < 128; row += 16) {
    chprintf(chp, "%02X: ", row);
    for (uint8_t col = 0; col < 16; col++) {
      uint8_t addr = row + col;
      if (addr < 0x03 || addr > 0x77) {
        chprintf(chp, "   ");
        continue;
      }

      bool ack = i2c_bus_probe(i2cp, addr);
#if HAL_USE_WDG == TRUE
      wdgReset(&WDGD1);
#endif
      if (ack) {
        chprintf(chp, "%02X ", addr);
        if (found_count < (uint8_t)sizeof(found_addrs)) {
          found_addrs[found_count++] = addr;
        }
      } else {
        chprintf(chp, "-- ");
      }
      chThdSleepMilliseconds(1);
    }
    chprintf(chp, "\r\n");
  }

  if (found_count == 0) {
    chprintf(chp, "  --> No I2C devices responded on %s.\r\n", bus_name);
  } else {
    chprintf(chp, "  --> Detected %u device(s) on %s:\r\n", (unsigned int)found_count, bus_name);
    for (uint8_t i = 0; i < found_count; i++) {
      uint8_t a = found_addrs[i];
      chprintf(chp, "      * [0x%02X] %s\r\n", (unsigned int)a, i2c_bus_device_name(a));
    }
  }
}

void i2c_bus_scan_and_print(BaseSequentialStream *chp, uint8_t bus_num) {
  chprintf(chp, "\r\n============================================================\r\n");
  chprintf(chp, "          Pixhawk 2.4.8 I2C Hardware Bus Scanner            \r\n");
  chprintf(chp, "============================================================\r\n");

  if (bus_num == 0 || bus_num == 1) {
    scan_single_bus(chp, &I2CD1, "I2C1", "External GPS & I2C Port - PB8/PB9");
  }

  if (bus_num == 0 || bus_num == 2) {
    scan_single_bus(chp, &I2CD2, "I2C2", "Internal Sensors - PB10/PB11");
  }

  chprintf(chp, "============================================================\r\n\r\n");
}

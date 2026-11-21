/*
    ChibiOS - Copyright (C) 2006-2026 Giovanni Di Sirio.
    Adapted for Pixhawk 2.4.8 (STM32F427VIT6).
*/

#include "ch.h"
#include "hal.h"
#include "chprintf.h"
#include "usbcfg.h"
#include <string.h>
#include "rgbled.h"
#include "mpu6000.h"
#include "ms5611.h"
#include "hrt.h"

/*
 * FMU B/E LED Blinker Thread (PE12, Active LOW, Open-Drain).
 * Toggles at 1 Hz (500ms ON / 500ms OFF) to indicate system alive.
 */
static THD_WORKING_AREA(waBlinker, 256);
static THD_FUNCTION(BlinkerThread, arg) {
  (void)arg;
  chRegSetThreadName("blinker");

  while (true) {
    palSetLed();   /* Active LOW -> pulls pin LOW to turn LED ON */
    chThdSleepMilliseconds(500);
    palClearLed(); /* Pulls pin HIGH/Floating to turn LED OFF */
    chThdSleepMilliseconds(500);
  }
}

/*
 * Application entry point.
 * Acts as the master system supervisor and telemetry monitor.
 */
int main(void) {
  /*
   * System initializations.
   * - halInit: Sets up clock tree (HSE 24MHz -> SYSCLK 168MHz, 48MHz USB)
   *   and initializes GPIO ports based on board.h.
   * - chSysInit: Initializes the ChibiOS/RT kernel and starts the scheduler.
   */
  halInit();
  chSysInit();

  /*
   * Initialize ARM Cortex-M4 DWT High-Resolution Hardware Timer (1 µs resolution).
   */
  hrt_init();

  /*
   * Start FMU B/E LED blinker thread (PE12, Active LOW, 1 Hz heartbeat).
   */
  chThdCreateStatic(waBlinker, sizeof(waBlinker), NORMALPRIO + 10, BlinkerThread, NULL);

  /*
   * Initialize USB CDC ACM Serial Driver (SDU1 on OTG_FS PA11/PA12).
   */
  sduObjectInit(&SDU1);
  sduStart(&SDU1, &serusbcfg);

  /*
   * Force USB bus disconnection and reconnection so PC cleanly re-enumerates COM port.
   */
  usbDisconnectBus(serusbcfg.usbp);
  chThdSleepMilliseconds(1000);
  usbStart(serusbcfg.usbp, &usbcfg);
  usbConnectBus(serusbcfg.usbp);

  /*
   * Initialize Toshiba TCA62724 RGB LED Driver on I2C2 (PB10 SCL / PB11 SDA).
   * Spawns autonomous 50Hz animation thread and sets initial state to BOOTING.
   */
  if (rgbled_init() == MSG_OK) {
    rgbled_start_thread();
    rgbled_set_status(RGBLED_STATUS_BOOTING);
  }

  /*
   * Probe and initialize MPU-6000 IMU on SPI1 (PC2 CS).
   * If online, perform automatic Gyro zero-rate bias calibration,
   * then launch dedicated FastSensorThread running at 1000 Hz (HIGHPRIO).
   */
  msg_t mpu_status = mpu6000_init();
  if (mpu_status == MSG_OK) {
    rgbled_set_status(RGBLED_STATUS_CALIBRATING); /* Fast Yellow Blinking during calibration */
    mpu6000_calibrate_gyro(500);                  /* Sample 500 points (~1.0s) */
    mpu6000_start_thread();                       /* Start dedicated 1000 Hz thread! */
    rgbled_set_status(RGBLED_STATUS_DISARMED);    /* Transition to smooth Breathing Cyan */
  } else {
    rgbled_set_status(RGBLED_STATUS_FAILSAFE);   /* Fast Red Blinking if sensor fault */
  }

  /*
   * Probe and initialize MS5611 Barometer on SPI1 (PD7 CS).
   * Reads 8 calibration words from PROM and validates AN520 CRC4 checksum.
   * If online, calibrate ground reference pressure P0 from 10 initial samples.
   */
  msg_t baro_status = ms5611_init();
  const ms5611_prom_t *baro_prom = ms5611_get_prom();
  ms5611_data_t baro_data;
  memset(&baro_data, 0, sizeof(baro_data));

  if (baro_status == MSG_OK) {
    ms5611_calibrate_ground(50); /* Average 50 samples (~1.0s) for precise ground reference P0 */
    ms5611_start_thread();       /* Start autonomous 50 Hz AltitudeThread! */
  }

  /*
   * Main Telemetry & Supervisor Loop (10 Hz / 100ms):
   * Retrieves atomic snapshots from the 1000 Hz FastSensorThread and 50 Hz AltitudeThread
   * and streams physical SI data + actual sampling rates over USB CDC.
   */
  uint32_t last_sample_count = 0;
  uint32_t last_drdy_count = 0;
  uint32_t last_baro_count = 0;
  systime_t last_rate_time = chVTGetSystemTime();
  uint32_t imu_rate_hz = 0;
  uint32_t drdy_rate_hz = 0;
  uint32_t baro_rate_hz = 0;
  mpu6000_data_t imu;
  mpu6000_health_t health;

  while (true) {
    if (mpu_status == MSG_OK) {
      /* Thread-safe atomic snapshot retrieval (< 100ns) */
      mpu6000_get_data(&imu);
      mpu6000_get_health(&health);

      /* Check health and alert via RGB LED if hardware degraded */
      if (!health.is_healthy) {
        rgbled_set_status(RGBLED_STATUS_FAILSAFE);
      }
    }

    /* Thread-safe atomic snapshot retrieval from 50 Hz AltitudeThread (< 100ns) */
    if (baro_status == MSG_OK) {
      ms5611_get_data(&baro_data);
    }

    /* Measure actual thread rates once per second */
    systime_t now = chVTGetSystemTime();
    if (chTimeDiffX(last_rate_time, now) >= TIME_MS2I(1000)) {
      if (mpu_status == MSG_OK) {
        uint32_t cur_sample_count = mpu6000_get_sample_count();
        uint32_t cur_drdy_count = mpu6000_get_drdy_count();
        imu_rate_hz = cur_sample_count - last_sample_count;
        drdy_rate_hz = cur_drdy_count - last_drdy_count;
        last_sample_count = cur_sample_count;
        last_drdy_count = cur_drdy_count;
      }

      if (baro_status == MSG_OK) {
        uint32_t cur_baro_count = ms5611_get_sample_count();
        baro_rate_hz = cur_baro_count - last_baro_count;
        last_baro_count = cur_baro_count;
      }

      last_rate_time = now;
    }

    if (SDU1.config->usbp->state == USB_ACTIVE) {
      char msg_buf[256];
      int len;
      if (baro_status == MSG_OK && baro_data.healthy) {
        len = chsnprintf(msg_buf, sizeof(msg_buf),
                         "[1kHz-IMU] EXTI:%4uHz | THD:%4uHz | Acc:[%+6.2f, %+6.2f, %+6.2f] | %s@%2uHz:[P:%6.1fhPa, Alt:%+5.2fm, Raw:%+5.2fm, T:%4.1fC]\r\n",
                         (unsigned int)drdy_rate_hz,
                         (unsigned int)imu_rate_hz,
                         imu.accel_m_s2[0], imu.accel_m_s2[1], imu.accel_m_s2[2],
                         ms5611_get_type_name(),
                         (unsigned int)baro_rate_hz,
                         baro_data.pressure_hpa,
                         baro_data.altitude_m,
                         baro_data.raw_altitude_m,
                         baro_data.temperature_c);
      } else {
        len = chsnprintf(msg_buf, sizeof(msg_buf),
                         "[1kHz-IMU] EXTI:%4uHz | THD:%4uHz | Acc:[%+6.2f, %+6.2f, %+6.2f] | Baro:[%s, CRC:%u/%u]\r\n",
                         (unsigned int)drdy_rate_hz,
                         (unsigned int)imu_rate_hz,
                         imu.accel_m_s2[0], imu.accel_m_s2[1], imu.accel_m_s2[2],
                         (baro_status == MSG_OK) ? "ONLINE" : "FAULT",
                         (unsigned int)baro_prom->crc_read,
                         (unsigned int)baro_prom->crc_calc);
      }
      if (len > 0) {
        chnWriteTimeout(&SDU1, (const uint8_t *)msg_buf, (size_t)len, TIME_IMMEDIATE);
      }
    }

    chThdSleepMilliseconds(100); /* 10 Hz telemetry display refresh */
  }

  return 0;
}

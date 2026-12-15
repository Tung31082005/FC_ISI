/*
    ChibiOS - Copyright (C) 2006-2026 Giovanni Di Sirio.
    Adapted for Pixhawk 2.4.8 (STM32F427VIT6).
*/

#include "ch.h"
#include "hal.h"
#include "chprintf.h"
#include "usbcfg.h"
#include <string.h>
#include <math.h>
#include "rgbled.h"
#include "mpu6000.h"
#include "ms5611.h"
#include "ist8310.h"
#include "lsm303d.h"
#include "l3gd20.h"
#include "sdcard.h"
#include "fram.h"
#include "param_mgr.h"
#include "logger.h"
#include "cli.h"
#include "hrt.h"
#include "px4io.h"
#include "pwm_aux.h"
#include "ws2812b.h"
#include "telemetry.h"
#include "mavlink_service.h"
#include "crsf.h"
#include "rc_input.h"
#include "battery.h"
#include "gps.h"
#include "buzzer.h"
#include "safety.h"
#include "i2c_bus.h"
#include "hmc5883l.h"
#include "px4flow.h"
#include "estimation/ahrs/mahony_ahrs.h"
#include "estimation/altitude/altitude_kf.h"
#include "estimation/position/position_kf.h"
#include "filter_pt1.h"
#include "flight_controller.h"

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
 * Converts heading in degrees (0..360) to 8 cardinal/intercardinal direction names.
 */
static const char *get_heading_direction(float yaw_deg) {
  if (yaw_deg >= 337.5f || yaw_deg < 22.5f)  return "N ";
  if (yaw_deg >= 22.5f  && yaw_deg < 67.5f)  return "NE";
  if (yaw_deg >= 67.5f  && yaw_deg < 112.5f) return "E ";
  if (yaw_deg >= 112.5f && yaw_deg < 157.5f) return "SE";
  if (yaw_deg >= 157.5f && yaw_deg < 202.5f) return "S ";
  if (yaw_deg >= 202.5f && yaw_deg < 247.5f) return "SW";
  if (yaw_deg >= 247.5f && yaw_deg < 292.5f) return "W ";
  return "NW";
}

/*
 * Application entry point.
 * Acts as the master system supervisor and telemetry monitor.
 */
static THD_WORKING_AREA(waMavlink, 1024);
static THD_FUNCTION(MavlinkThread, arg) {
  (void)arg;
  chRegSetThreadName("mavlink_telem1");
  systime_t next_wake = chVTGetSystemTimeX();
  while (true) {
    next_wake = chTimeAddX(next_wake, TIME_MS2I(20)); /* 50 Hz fixed cadence */
    uint32_t uptime_ms = (uint32_t)(hrt_micros() / 1000ULL);
    mavlink_service_poll_50hz(uptime_ms);
    chThdSleepUntil(next_wake);
  }
}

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
   * Keep 3.3V sensor rail enabled via PE3 (LINE_VDD_3V3_SENSORS_EN) as set in boardInit().
   * Avoid blind off/on power-cycling at boot, which causes 3.3V LDO inrush brownout resets
   * on some Pixhawk 2.4.8 hardware revisions.
   */
  palSetLine(LINE_VDD_3V3_SENSORS_EN);   /* Ensure 3.3V sensor rail is enabled */
  chThdSleepMilliseconds(50);            /* Wait for internal sensor oscillator stabilization */

  /*
   * Initialize ARM Cortex-M4 DWT High-Resolution Hardware Timer (1 µs resolution).
   */
  hrt_init();

  /*
   * Initialize Piezo Buzzer / Alarm Driver on PA15 (TIM2_CH1).
   * Spawns background thread and plays ascending startup tune (C5-E5-G5-C6).
   */
  buzzer_init();
  buzzer_play_tune(BUZZER_TUNE_STARTUP);

  /*
   * Initialize Flight Safety & Arming Supervisor.
   */
  safety_init();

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
   * Initialize Unified I2C Buses:
   *  - I2C1: External GPS / I2C Port (PB8 SCL / PB9 SDA)
   *  - I2C2: Internal Sensors (PB10 SCL / PB11 SDA)
   */
  i2c_bus_init();

  /*
   * Initialize Toshiba TCA62724 RGB LED Driver on I2C2 (PB10 SCL / PB11 SDA).
   * Spawns autonomous 50Hz animation thread and sets initial state to BOOTING.
   */
  if (rgbled_init() == MSG_OK) {
    rgbled_start_thread();
    rgbled_set_status(RGBLED_STATUS_BOOTING);
  }

  /*
   * Probe and initialize Ramtron/Cypress FM25V02A FRAM on SPI2,
   * Parameter Manager, AUX PWM, and WS2812B strip early so BOOTING & CALIBRATING
   * LED effects are visible right from power-on.
   */
  bool fram_status = fram_init();
  bool param_status = false;
  if (fram_status) {
    param_status = param_mgr_init();
  }
  pwm_aux_init();
  ws2812b_init();
  chThdSleepMilliseconds(600); /* Allow BOOTING Comet Spin to be clearly visible */

  /*
   * Probe and initialize MPU-6000 IMU on SPI1 (PC2 CS).
   * If online, perform automatic Gyro zero-rate bias calibration,
   * then launch dedicated FastSensorThread running at 1000 Hz (HIGHPRIO).
   */
  msg_t mpu_status = mpu6000_init();
  if (mpu_status == MSG_OK) {
    rgbled_set_status(RGBLED_STATUS_CALIBRATING); /* Fast Yellow Blinking / Double Scanner during calibration */
    for (int attempt = 0; attempt < 2; attempt++) {
      if (mpu6000_calibrate_gyro(500) == MSG_OK) {
        break;
      }
      chThdSleepMilliseconds(200);
    }
    if (param_status) {
      const float acc_bias[3] = {
        param_get(PARAM_CAL_ACC0_XOFF),
        param_get(PARAM_CAL_ACC0_YOFF),
        param_get(PARAM_CAL_ACC0_ZOFF)
      };
      const float acc_scale[3] = {
        param_get(PARAM_CAL_ACC0_XSCALE),
        param_get(PARAM_CAL_ACC0_YSCALE),
        param_get(PARAM_CAL_ACC0_ZSCALE)
      };
      mpu6000_set_accel_calib(acc_bias, acc_scale);
      if (!mpu6000_is_gyro_calibrated()) {
        const float gyro_bias_fram[3] = {
          param_get(PARAM_CAL_GYRO0_XOFF),
          param_get(PARAM_CAL_GYRO0_YOFF),
          param_get(PARAM_CAL_GYRO0_ZOFF)
        };
        mpu6000_set_gyro_calib(gyro_bias_fram);
      }
    }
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
  ms5611_data_t baro_data;
  memset(&baro_data, 0, sizeof(baro_data));

  if (baro_status == MSG_OK) {
    ms5611_calibrate_ground(50); /* Average 50 samples (~1.0s) for precise ground reference P0 */
    ms5611_start_thread();       /* Start autonomous 50 Hz AltitudeThread! */
  }

  /*
   * Probe and initialize iSentek IST8310 3-Axis Magnetometer on I2C2 (Address 0x0E).
   * Verifies hardware existence via WAI register (expected 0x10).
   */
  msg_t ist_status = ist8310_init();
  uint8_t ist_id = ist8310_get_device_id();
  (void)ist_id;
  ist8310_data_t mag_data;
  memset(&mag_data, 0, sizeof(mag_data));

  /*
   * Probe and initialize ST LSM303D Internal Magnetometer on SPI1 (PC15 CS).
   * Used as automatic internal magnetometer fallback when IST8310 is offline.
   */
  msg_t lsm_status = lsm303d_init();
  lsm303d_data_t lsm_data;
  memset(&lsm_data, 0, sizeof(lsm_data));

  /*
   * Probe and initialize Honeywell HMC5883L External Magnetometer on I2C1 (Address 0x1E).
   * Typically mounted on external GPS mast with ROTATION_ROLL_180.
   */
  msg_t hmc_status = hmc5883l_init();
  hmc5883l_data_t hmc_data;
  memset(&hmc_data, 0, sizeof(hmc_data));

  /*
   * Probe and initialize PX4FLOW Optical Flow Smart Camera on I2C1 (Address 0x42..0x49).
   */
  msg_t flow_status = px4flow_init();
  px4flow_data_t flow_data;
  memset(&flow_data, 0, sizeof(flow_data));

  /*
   * Probe and initialize ST L3GD20 / L3GD20H Auxiliary Gyroscope on SPI1 (PC13 CS).
   * Verifies hardware existence via WHO_AM_I register (expected 0xD4 or 0xD7).
   * If not populated on the board (DNP), the driver safely remains offline.
   */
  msg_t l3g_status = l3gd20_init();
  l3gd20_data_t l3g_data;
  memset(&l3g_data, 0, sizeof(l3g_data));

  /*
   * Probe and initialize MicroSD Card Slot via SDIO 4-bit DMA.
   * If card detected and mounted, write boot record to /LOGS/BOOT.TXT.
   */
  msg_t sd_status = sdcard_init();
  if (sd_status == MSG_OK) {
    sdcard_test_write();
  }

  if (param_status) {
    float mx_off = param_get(PARAM_CAL_MAG0_XOFF);
    float my_off = param_get(PARAM_CAL_MAG0_YOFF);
    float mz_off = param_get(PARAM_CAL_MAG0_ZOFF);
    hmc5883l_set_offsets(mx_off, my_off, mz_off);
    hmc5883l_set_rotation((uint8_t)param_get(PARAM_CAL_MAG_ROT));
    ist8310_set_offsets(mx_off, my_off, mz_off);
    lsm303d_set_offsets(mx_off, my_off, mz_off);
  }

  /*
   * Probe and initialize High-Speed Blackbox Logger on MicroSD.
   * Uses a 16KB Lock-free Ring Buffer FIFO and an autonomous 50Hz consumer thread.
   */
  bool logger_status = false;
  if (sd_status == MSG_OK && sdcard_is_mounted()) {
    logger_status = logger_init();
    if (logger_status) {
      logger_start_thread();
      logger_log_event("SYSTEM_BOOT_COMPLETE");
    }
  }

  /*
   * Initialize Master Closed-Loop Flight Controller (Layer 4 Pipeline).
   */
  flight_controller_init();

  /*
   * Probe and initialize PX4IO Coprocessor (STM32F100) over USART6 at 1.5 Mbps.
   * Starts autonomous 50Hz PX4IO_Thread for non-blocking MAIN OUT and RC input handling.
   */
  bool io_status = px4io_init();
  if (io_status) {
    px4io_start_thread();
  }

  /*
   * Initialize Mini-CLI Command Parser over USB CDC.
   */
  cli_init();

  /*
   * Initialize Telemetry Ports (TELEM1 / USART2 & TELEM2 / USART3).
   * TELEM1 runs dedicated MAVLink v2 (TELEM1_LINK_BAUD, shared/telem1_link.h) in MavlinkThread @ NORMALPRIO - 1.
   */
  bool telem_status = telemetry_init();
  if (telem_status) {
    mavlink_service_init();
    chThdCreateStatic(waMavlink, sizeof(waMavlink), NORMALPRIO - 1, MavlinkThread, NULL);
  }

  /*
   * Initialize RC Input subsystem (decodes SBUS/PPM/DSM via PX4IO).
   */
  rc_input_init();

  /*
   * Initialize Battery & Power Module Monitor (STM32 ADC1 on PA2, PA3, PA4).
   */
  battery_init();

  /*
   * Initialize GPS / GNSS Receiver Driver on UART4 (PA0 TX / PA1 RX).
   * Background decoder thread parses UBX binary & NMEA ASCII @ 5Hz.
   */
  position_kf_init(NULL);
  gps_init();

  /*
   * Main Supervisor & Telemetry Loop (50 Hz / 20ms):
   * - At 50 Hz: Retrieves atomic snapshots from sensors and pushes 60-byte packets to Blackbox Logger.
   * - At 10 Hz (divided by 5): Streams human-readable telemetry over USB CDC.
   */
  uint32_t last_sample_count = 0;
  uint32_t last_baro_count = 0;
  uint32_t last_mag_count = 0;
  systime_t last_rate_time = chVTGetSystemTime();
  uint32_t imu_rate_hz = 0;
  uint32_t baro_rate_hz = 0;
  uint32_t mag_rate_hz = 0;
  mpu6000_data_t imu;
  mpu6000_health_t health;

#if HAL_USE_WDG == TRUE
  /* Independent Hardware Watchdog (~1.0s timeout @ ~32kHz LSI / 64 = 500Hz) */
  static const WDGConfig iwdg_cfg = {
    .pr  = STM32_IWDG_PR_64,
    .rlr = 499U
  };
  wdgStart(&WDGD1, &iwdg_cfg);
#endif

  while (true) {
#if HAL_USE_WDG == TRUE
    wdgReset(&WDGD1);
#endif
    /* Poll USB CDC for Mini-CLI commands */
    cli_poll();

    /* Update RC receiver inputs from PX4IO */
    rc_input_update();

    /* Update Flight Safety Supervisor & Arming State Machine */
    safety_update();

    /*
     * Apply parameters hot-tuned over MAVLink (ESP32 WiFi / GCS UDP) in THIS thread:
     * PID gains, ALT_HOLD gains, level trim and calibrations take effect immediately
     * without racing the outer-loop state. (FRAM persistence is handled by the
     * MAVLink service with a deferred, coalesced write.)
     */
    {
      uint64_t changed = mavlink_service_take_param_changes();
      for (int id = 0; changed != 0U && id < PARAM_COUNT; id++) {
        if ((changed & (1ULL << (uint32_t)id)) != 0U) {
          cli_apply_param(id);
          changed &= ~(1ULL << (uint32_t)id);
        }
      }
    }

    /*
     * Update Master Flight Controller Outer Loop (50Hz):
     * Reads RC sticks, runs Angle/Attitude P loop & Altitude Hold -> generates rates & thrust.
     * dt is measured: this loop also formats/prints USB telemetry and polls I2C, so its
     * real period is longer than the 20 ms sleep; a hard-coded 0.02 s skews yaw-rate
     * integration and the ALT_HOLD integrator / hover learning.
     */
    static systime_t last_outer_time = 0;
    systime_t outer_now = chVTGetSystemTime();
    float outer_dt = 0.02f;
    if (last_outer_time != 0) {
      outer_dt = (float)TIME_I2US(chTimeDiffX(last_outer_time, outer_now)) * 1e-6f;
      if (outer_dt < 0.005f || outer_dt > 0.1f) {
        outer_dt = 0.02f;
      }
    }
    last_outer_time = outer_now;

    rc_input_data_t rc_cur;
    rc_input_get_data(&rc_cur);
    ahrs_state_t ahrs_cur;
    bool ahrs_cur_ok = mahony_ahrs_get_state(&ahrs_cur);
    if (!safety_is_armed() && ahrs_cur_ok &&
        fabsf(ahrs_cur.rates_deg[0]) < 8.0f &&
        fabsf(ahrs_cur.rates_deg[1]) < 8.0f &&
        fabsf(ahrs_cur.rates_deg[2]) < 8.0f) {
      position_kf_track_bias_stationary(outer_dt);
    }
    altitude_state_t alt_cur;
    bool alt_cur_ok = altitude_kf_get_state(&alt_cur);
    position_state_t pos_cur;
    bool pos_cur_ok = position_kf_get_state(&pos_cur);
    flight_controller_update_outer_loop(&rc_cur,
                                        ahrs_cur_ok ? &ahrs_cur : NULL,
                                        alt_cur_ok ? &alt_cur : NULL,
                                        pos_cur_ok ? &pos_cur : NULL,
                                        safety_is_armed(),
                                        outer_dt);
    crsf_send_telemetry_50hz();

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

    /* Read External HMC5883L Magnetometer on I2C1 */
    if (hmc_status == MSG_OK) {
      static uint8_t hmc_fail_streak = 0;
      if (hmc5883l_read(&hmc_data) != MSG_OK) {
        if (++hmc_fail_streak >= 5U) {
          hmc_fail_streak = 0;
          hmc_status = MSG_RESET;
        }
      } else {
        hmc_fail_streak = 0;
      }
    } else {
      static uint8_t hmc_retry = 0;
      if (++hmc_retry >= 50) {
        hmc_retry = 0;
        hmc_status = hmc5883l_init();
      }
    }

    /* Read External PX4FLOW Optical Flow on I2C1 at ~16.7 Hz (60ms integration window) */
    {
      static uint8_t flow_div = 0;
      if (++flow_div >= 3U) {
        flow_div = 0;
        if (flow_status == MSG_OK) {
          static uint8_t flow_fail_streak = 0;
          if (px4flow_read(&flow_data) != MSG_OK) {
            if (++flow_fail_streak >= 5U) {
              flow_fail_streak = 0;
              flow_status = MSG_RESET;
            }
          } else {
            flow_fail_streak = 0;

            static uint32_t last_flow_us = 0;
            uint32_t now_flow_us = hrt_micros();
            float flow_dt = 0.06f;
            if (last_flow_us != 0U) {
              uint32_t elapsed = now_flow_us - last_flow_us;
              if (elapsed >= 10000U && elapsed <= 250000U) {
                flow_dt = (float)elapsed * 1.0e-6f;
              }
            }
            last_flow_us = now_flow_us;

            /* Feed tilt-compensated PX4FLOW sonar into global Altitude Estimator */
            if (flow_data.healthy && flow_data.ground_distance_m > 0.0f &&
                flow_data.ground_distance_m <= 5.0f &&
                flow_data.sonar_timestamp_us < 500000U) {
              float tilt_cos = 1.0f;
              if (ahrs_cur_ok) {
                float q1 = ahrs_cur.q.q1;
                float q2 = ahrs_cur.q.q2;
                tilt_cos = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
                if (tilt_cos < 0.5f) tilt_cos = 0.5f;
                if (tilt_cos > 1.0f) tilt_cos = 1.0f;
              }
              altitude_kf_update_sonar(flow_data.ground_distance_m * tilt_cos, flow_dt);
            }

            if (flow_data.healthy && flow_data.sonar_valid &&
                flow_data.quality >= 50U && flow_data.frame_count > 0U &&
                flow_data.integration_timespan_us > 0U && ahrs_cur_ok) {
              /* Use already-filtered altitude_kf height instead of raw sonar */
              altitude_state_t alt_f;
              bool alt_f_ok = altitude_kf_get_state(&alt_f);
              float h_est = (alt_f_ok && alt_f.height_m >= 0.31f && alt_f.height_m <= 5.0f)
                            ? alt_f.height_m
                            : flow_data.ground_distance_m;

              float dt_int = (float)flow_data.integration_timespan_us * 1.0e-6f;
              float gyro_rate_x = flow_data.gyro_x_rad / dt_int;
              float gyro_rate_y = flow_data.gyro_y_rad / dt_int;
              float vx_body =  (flow_data.flow_rate_y_rad_s - gyro_rate_y) * h_est;
              float vy_body = -(flow_data.flow_rate_x_rad_s - gyro_rate_x) * h_est;

              static filter_pt1_t flow_vel_pt1[2];
              static bool flow_pt1_init = false;
              if (!flow_pt1_init) {
                filter_pt1_init(&flow_vel_pt1[0], 5.0f, 16.7f);
                filter_pt1_init(&flow_vel_pt1[1], 5.0f, 16.7f);
                flow_pt1_init = true;
              }
              filter_pt1_update_cutoff(&flow_vel_pt1[0], 5.0f, flow_dt);
              filter_pt1_update_cutoff(&flow_vel_pt1[1], 5.0f, flow_dt);
              vx_body = filter_pt1_apply(&flow_vel_pt1[0], vx_body);
              vy_body = filter_pt1_apply(&flow_vel_pt1[1], vy_body);

              if (fabsf(vx_body) < 0.02f) vx_body = 0.0f;
              if (fabsf(vy_body) < 0.02f) vy_body = 0.0f;

              float cos_y = cosf(ahrs_cur.euler.yaw);
              float sin_y = sinf(ahrs_cur.euler.yaw);
              float vx_ned = vx_body * cos_y - vy_body * sin_y;
              float vy_ned = vx_body * sin_y + vy_body * cos_y;
              position_kf_update_optical_flow(vx_ned, vy_ned, flow_data.quality, flow_dt);
            }
          }
        } else {
          static uint8_t flow_retry = 0;
          if (++flow_retry >= 17U) { /* Retry every ~1.0s at 16.7Hz */
            flow_retry = 0;
            flow_status = px4flow_init();
          }
        }
      }
    }

    /* Read IST8310 3-Axis Magnetometer on I2C2 */
    if (ist_status == MSG_OK) {
      static uint8_t ist_fail_streak = 0;
      if (ist8310_read(&mag_data) != MSG_OK) {
        if (++ist_fail_streak >= 5U) {
          ist_fail_streak = 0;
          ist_status = MSG_RESET;
        }
      } else {
        ist_fail_streak = 0;
      }
    } else {
      /* Retry initialization every 1.0s (50 cycles @ 50Hz) if failed */
      static uint8_t ist_retry = 0;
      if (++ist_retry >= 50) {
        ist_retry = 0;
        ist_status = ist8310_init();
        ist_id = ist8310_get_device_id();
      }
    }

    /* Read ST LSM303D Internal Magnetometer on SPI1 (Fallback when IST8310 is offline) */
    if (lsm_status == MSG_OK) {
      static uint8_t lsm_fail_streak = 0;
      if (lsm303d_read(&lsm_data) != MSG_OK) {
        if (++lsm_fail_streak >= 5U) {
          lsm_fail_streak = 0;
          lsm_status = MSG_RESET;
        }
      } else {
        lsm_fail_streak = 0;
      }
    } else {
      static uint8_t lsm_retry = 0;
      if (++lsm_retry >= 50) {
        lsm_retry = 0;
        lsm_status = lsm303d_init();
      }
    }

    /* Read ST L3GD20 / L3GD20H Auxiliary Gyroscope on SPI1 if populated */
    if (l3g_status == MSG_OK) {
      l3gd20_read(&l3g_data);
    }

    /*
     * High-Speed Blackbox Logging (50 Hz):
     * Push 60-byte binary packet into 16KB Ring Buffer. Non-blocking (< 0.5 µs).
     */
    if (logger_status && logger_is_active()) {
      log_sensor_packet_t pkt;
      memset(&pkt, 0, sizeof(pkt));
      pkt.timestamp_us = (uint32_t)hrt_micros();
      pkt.accel[0] = imu.accel_m_s2[0];
      pkt.accel[1] = imu.accel_m_s2[1];
      pkt.accel[2] = imu.accel_m_s2[2];
      pkt.gyro[0] = imu.gyro_rad_s[0];
      pkt.gyro[1] = imu.gyro_rad_s[1];
      pkt.gyro[2] = imu.gyro_rad_s[2];
      if (hmc_status == MSG_OK && hmc_data.healthy) {
        pkt.mag[0] = hmc_data.mag_gauss[0];
        pkt.mag[1] = hmc_data.mag_gauss[1];
        pkt.mag[2] = hmc_data.mag_gauss[2];
      } else if (ist_status == MSG_OK && mag_data.healthy) {
        pkt.mag[0] = mag_data.mag_gauss[0];
        pkt.mag[1] = mag_data.mag_gauss[1];
        pkt.mag[2] = mag_data.mag_gauss[2];
      } else {
        pkt.mag[0] = lsm_data.mag_gauss[0];
        pkt.mag[1] = lsm_data.mag_gauss[1];
        pkt.mag[2] = lsm_data.mag_gauss[2];
      }
      pkt.pressure = baro_data.pressure_hpa;
      pkt.altitude = baro_data.altitude_m;
      pkt.temperature = baro_data.temperature_c;
      pkt.loop_rate_hz = (uint16_t)imu_rate_hz;
      logger_log_sensor(&pkt);
    }

    /* Measure actual thread rates once per second */
    systime_t now = chVTGetSystemTime();
    if (chTimeDiffX(last_rate_time, now) >= TIME_MS2I(1000)) {
      if (mpu_status == MSG_OK) {
        uint32_t cur_sample_count = mpu6000_get_sample_count();
        imu_rate_hz = cur_sample_count - last_sample_count;
        last_sample_count = cur_sample_count;
      }

      if (baro_status == MSG_OK) {
        uint32_t cur_baro_count = ms5611_get_sample_count();
        baro_rate_hz = cur_baro_count - last_baro_count;
        last_baro_count = cur_baro_count;
      }

      if (hmc_status == MSG_OK && hmc_data.healthy) {
        uint32_t cur_mag_count = hmc_data.sample_count;
        mag_rate_hz = cur_mag_count - last_mag_count;
        last_mag_count = cur_mag_count;
      } else if (ist_status == MSG_OK) {
        uint32_t cur_mag_count = ist8310_get_sample_count();
        mag_rate_hz = cur_mag_count - last_mag_count;
        last_mag_count = cur_mag_count;
      } else if (lsm_status == MSG_OK) {
        uint32_t cur_mag_count = lsm303d_get_sample_count();
        mag_rate_hz = cur_mag_count - last_mag_count;
        last_mag_count = cur_mag_count;
      }

      last_rate_time = now;
    }

    /* Full 50 Hz High-Speed Telemetry Streaming (Every 20ms cycle - PX4 Native USB Rate) */
    if (!cli_is_dumping()) {
      static char msg_buf[1024];
      char l3g_str[64];
      char sd_str[32];
      char fram_str[32];
      char log_str[36];
      char io_str[36];
      char telem_str[36];
      char batt_str[36];
      char rc_str[128];
      char gps_str[36];
      char flow_str[48];
      char safety_str[32];
      char att_str[48];
      char alt_str[36];
      int len;

      /* AHRS 1000Hz Attitude Snapshot */
      ahrs_state_t ahrs;
      bool ahrs_valid = mahony_ahrs_get_state(&ahrs);
      if (ahrs_valid) {
        chsnprintf(att_str, sizeof(att_str), "ATT:[R:%+5.1f,P:%+5.1f,Y:%5.1f]",
                   (double)ahrs.roll_deg, (double)ahrs.pitch_deg, (double)ahrs.yaw_deg);
      } else {
        chsnprintf(att_str, sizeof(att_str), "ATT:[ALIGNING]");
      }

      /*
       * Control-loop tuning snapshot for the GCS "TUN" tab (setpoint vs response):
       * CTL:[sp_roll,sp_pitch,sp_yaw ; rate_sp p,q,r ; rate p,q,r ; M1..M4 ; thrust ; mode]
       * Angles in deg, rates in deg/s, motors in us, thrust 0..1, mode = flight_mode_t.
       * ';' separates groups because ' | ' is the top-level field separator.
       */
      char ctl_str[128];
      {
        flight_controller_status_t fc_dbg;
        flight_controller_get_status(&fc_dbg);
        const float r2d = 57.2957795f;
        chsnprintf(ctl_str, sizeof(ctl_str),
                   "CTL:[%d,%d,%d;%d,%d,%d;%d,%d,%d;%u,%u,%u,%u;%d;%u]",
                   (int)lroundf(fc_dbg.target_roll_deg * 10.0f),
                   (int)lroundf(fc_dbg.target_pitch_deg * 10.0f),
                   (int)lroundf(fc_dbg.target_yaw_deg * 10.0f),
                   (int)lroundf(fc_dbg.target_rate_sp[0] * r2d),
                   (int)lroundf(fc_dbg.target_rate_sp[1] * r2d),
                   (int)lroundf(fc_dbg.target_rate_sp[2] * r2d),
                   (int)lroundf(ahrs_valid ? ahrs.rates_deg[0] : 0.0f),
                   (int)lroundf(ahrs_valid ? ahrs.rates_deg[1] : 0.0f),
                   (int)lroundf(ahrs_valid ? ahrs.rates_deg[2] : 0.0f),
                   (unsigned int)fc_dbg.motor_pwm[0], (unsigned int)fc_dbg.motor_pwm[1],
                   (unsigned int)fc_dbg.motor_pwm[2], (unsigned int)fc_dbg.motor_pwm[3],
                   (int)lroundf(fc_dbg.target_thrust * 1000.0f),
                   (unsigned int)fc_dbg.mode);
      }

      /* Altitude Estimator 3-State Snapshot */
      altitude_state_t alt_st;
      if (altitude_kf_get_state(&alt_st)) {
        chsnprintf(alt_str, sizeof(alt_str), "ALT:[H:%+5.2fm,Vz:%+4.2fm/s]",
                   (double)alt_st.height_m, (double)alt_st.climb_rate_ms);
      } else {
        chsnprintf(alt_str, sizeof(alt_str), "ALT:[INIT]");
      }

      /* 4. Position & Velocity State Snapshot */
      char pos_str[72];
      position_state_t pos_st;
      if (position_kf_get_state(&pos_st) && (pos_st.home_set || pos_st.local_pos_valid)) {
        chsnprintf(pos_str, sizeof(pos_str), "POS:[N:%+6.2fm,E:%+6.2fm,Vx:%+5.2f,Vy:%+5.2f,Spd:%4.2f]",
                   (double)pos_st.x, (double)pos_st.y,
                   (double)pos_st.vx, (double)pos_st.vy,
                   (double)pos_st.ground_speed_m_s);
      } else {
        chsnprintf(pos_str, sizeof(pos_str), "POS:[WAIT_HOME]");
      }

        /* Flight Safety Status Snapshot */
        safety_status_t safety;
        safety_get_status(&safety);
        if (safety.is_armed) {
          chsnprintf(safety_str, sizeof(safety_str), "SAFETY:[ARMED,%us]",
                     (unsigned int)(safety.armed_time_ms / 1000U));
        } else {
          chsnprintf(safety_str, sizeof(safety_str), "SAFETY:[%s]",
                     safety_get_state_name(safety.state));
        }

        /* GPS Receiver Snapshot */
        gps_data_t gps;
        gps_get_data(&gps);
        if (gps.connected) {
          if (gps.fix_ok) {
            chsnprintf(gps_str, sizeof(gps_str), "GPS:[%s,%usat,%.0fm]",
                       gps_get_fix_name(gps.fix_type),
                       (unsigned int)gps.satellites_used,
                       gps.altitude_msl_m);
          } else {
            chsnprintf(gps_str, sizeof(gps_str), "GPS:[NO_FIX,%usat]",
                       (unsigned int)gps.satellites_used);
          }
        } else {
          chsnprintf(gps_str, sizeof(gps_str), "GPS:[NO_SIGNAL]");
        }

        /* PX4FLOW Optical Flow Snapshot */
        if (flow_status == MSG_OK && flow_data.healthy) {
          chsnprintf(flow_str, sizeof(flow_str), "FLOW:[Q:%u,D:%.2fm,Vx:%+.2f,Vy:%+.2f]",
                     (unsigned int)flow_data.quality,
                     (double)flow_data.ground_distance_m,
                     (double)flow_data.flow_comp_m_x,
                     (double)flow_data.flow_comp_m_y);
        } else {
          chsnprintf(flow_str, sizeof(flow_str), "FLOW:[N/A]");
        }

        /* Battery Monitor Snapshot */
        battery_data_t batt;
        battery_get_data(&batt);
        if (batt.connected && batt.cell_count > 0) {
          chsnprintf(batt_str, sizeof(batt_str), "BATT:[%.1fV,%.1fA,%uS,%u%%]",
                     batt.voltage_v, batt.current_a,
                     (unsigned int)batt.cell_count,
                     (unsigned int)batt.percentage);
        } else {
          chsnprintf(batt_str, sizeof(batt_str), "BATT:[USB,%.1fV]", batt.vdd_5v);
        }

        /* RC Receiver Input Snapshot */
        rc_input_data_t rc;
        rc_input_get_data(&rc);
        if (rc.active) {
          chsnprintf(rc_str, sizeof(rc_str), "RC:[%s,%uCH,%u,%u,%u,%u,%u,%u,%u,%u]",
                     rc_input_get_protocol_name(rc.protocol),
                     (unsigned int)rc.channel_count,
                     (unsigned int)rc.raw_pwm[0], (unsigned int)rc.raw_pwm[1],
                     (unsigned int)rc.raw_pwm[2], (unsigned int)rc.raw_pwm[3],
                     (unsigned int)rc.raw_pwm[4], (unsigned int)rc.raw_pwm[5],
                     (unsigned int)rc.raw_pwm[6], (unsigned int)rc.raw_pwm[7]);
        } else if (rc.status == RC_STATUS_FAILSAFE) {
          chsnprintf(rc_str, sizeof(rc_str), "RC:[FAILSAFE]");
        } else if (rc.status == RC_STATUS_TIMEOUT) {
          chsnprintf(rc_str, sizeof(rc_str), "RC:[TIMEOUT]");
        } else {
          chsnprintf(rc_str, sizeof(rc_str), "RC:[NO_SIGNAL]");
        }

        if (telem_status) {
          telemetry_stats_t tstats;
          telemetry_get_stats(&tstats);
          chsnprintf(telem_str, sizeof(telem_str), "TELEM:[T1:%uK,T2:%uK]",
                     (unsigned int)(tstats.baudrate_telem1 / 1000),
                     (unsigned int)(tstats.baudrate_telem2 / 1000));
        } else {
          chsnprintf(telem_str, sizeof(telem_str), "TELEM:[N/A]");
        }

        /* Retrieve PX4IO coprocessor status from autonomous 50Hz thread */
        if (io_status) {
          px4io_status_t io;
          px4io_get_status(&io);
          if (io.online) {
            chsnprintf(io_str, sizeof(io_str), "IO:[OK,v%u.%u,%s,%.1fV,%uHz]",
                       (unsigned int)io.protocol_version,
                       (unsigned int)io.protocol_version2,
                       io.safety_off ? "ARM" : "SAFE",
                       (float)io.vservo_mv / 1000.0f,
                       (unsigned int)io.rate_hz);
          } else {
            chsnprintf(io_str, sizeof(io_str), "IO:[LOST]");
          }
        } else {
          chsnprintf(io_str, sizeof(io_str), "IO:[N/A]");
        }

        if (l3g_status == MSG_OK && l3g_data.healthy) {
          chsnprintf(l3g_str, sizeof(l3g_str), "%s:[%+5.1f,%+5.1f,%+5.1f]dps",
                     l3gd20_get_name(),
                     l3g_data.gyro_dps[0], l3g_data.gyro_dps[1], l3g_data.gyro_dps[2]);
        } else {
          chsnprintf(l3g_str, sizeof(l3g_str), "L3G:N/A");
        }

        if (sd_status == MSG_OK && sdcard_is_mounted()) {
          const sdcard_info_t *sd = sdcard_get_info();
          chsnprintf(sd_str, sizeof(sd_str), "SD:[OK,%uMB]", (unsigned int)sd->total_mb);
        } else {
          chsnprintf(sd_str, sizeof(sd_str), "SD:[NO_CARD]");
        }

        if (fram_status && param_status) {
          chsnprintf(fram_str, sizeof(fram_str), "FRAM:[OK,Boot:%u]",
                     (unsigned int)param_mgr_get_boot_count());
        } else if (fram_status) {
          chsnprintf(fram_str, sizeof(fram_str), "FRAM:[OK,%s]", fram_get_name());
        } else {
          uint8_t fid[9];
          fram_get_id_raw(fid);
          if (fid[0] == 0xFF && fid[1] == 0xFF) {
            chsnprintf(fram_str, sizeof(fram_str), "FRAM:[0xFF,DNP]");
          } else if (fid[0] == 0x00 && fid[1] == 0x00) {
            chsnprintf(fram_str, sizeof(fram_str), "FRAM:[0x00,ERR]");
          } else {
            chsnprintf(fram_str, sizeof(fram_str), "FRAM:[ID:%02X%02X%02X,ERR]", fid[6], fid[7], fid[8]);
          }
        }

        if (logger_status && logger_is_active()) {
          logger_stats_t lstats;
          logger_get_stats(&lstats);
          chsnprintf(log_str, sizeof(log_str), "LOG:[OK,LOG%04u,%uKB,%udrp]",
                     (unsigned int)lstats.file_number,
                     (unsigned int)(lstats.bytes_written / 1024),
                     (unsigned int)lstats.dropped_packets);
        } else if (sd_status == MSG_OK) {
          chsnprintf(log_str, sizeof(log_str), "LOG:[STANDBY]");
        } else {
          chsnprintf(log_str, sizeof(log_str), "LOG:[NO_SD]");
        }

        float mag_prio = param_get(PARAM_CAL_MAG_PRIO);
        bool ext_en = (param_get(PARAM_CAL_MAG0_EN) >= 0.5f);
        bool int_en = (param_get(PARAM_CAL_MAG1_EN) >= 0.5f);

        bool ext_avail = (ext_en && hmc_status == MSG_OK && hmc_data.healthy);
        bool ist_avail = (int_en && ist_status == MSG_OK && mag_data.healthy);
        bool lsm_avail = (int_en && lsm_status == MSG_OK && lsm_data.healthy);
        bool int_avail = (ist_avail || lsm_avail);

        bool use_ext_mag = false;
        bool use_int_mag = false;

        if (mag_prio >= 0.9f && mag_prio <= 1.1f) {
          /* Force External HMC5883L (GPS Mast) */
          if (ext_avail) {
            use_ext_mag = true;
          } else if (int_avail) {
            /* PX4 Conformance: Auto-failover to internal backup compass if external is offline */
            use_int_mag = true;
          }
        } else if (mag_prio >= 1.9f && mag_prio <= 2.1f) {
          /* Force Internal IST8310 (Onboard) */
          if (int_avail) {
            use_int_mag = true;
          } else if (ext_avail) {
            use_ext_mag = true;
          }
        } else {
          /* Auto fallback (PX4 Default: Priority based on availability) */
          if (ext_avail) {
            use_ext_mag = true;
          } else if (int_avail) {
            use_int_mag = true;
          }
        }

        float active_mag_g[3] = {0.0f, 0.0f, 0.0f};
        float active_yaw_deg = 0.0f;
        char mag_field_str[72];

        static bool ahrs_mag_aligned = false;

        if (use_ext_mag) {
          active_mag_g[0] = hmc_data.mag_gauss[0];
          active_mag_g[1] = hmc_data.mag_gauss[1];
          active_mag_g[2] = hmc_data.mag_gauss[2];
          active_yaw_deg  = hmc_data.heading_deg;

          if (!ahrs_mag_aligned && ahrs_valid) {
            mahony_ahrs_init_from_accel_mag(imu.accel_m_s2[1], -imu.accel_m_s2[0], imu.accel_m_s2[2],
                                            active_mag_g[0], active_mag_g[1], active_mag_g[2]);
            ahrs_mag_aligned = true;
          }
          /* Feed Active 3D Magnetometer Vector into AHRS (Layer 3 Heading-Only Fusion) */
          mahony_ahrs_update_mag(active_mag_g[0], active_mag_g[1], active_mag_g[2]);

          const char *dir_str = get_heading_direction(active_yaw_deg);
          chsnprintf(mag_field_str, sizeof(mag_field_str),
                     "MAG:[EXT:HMC, B:[%+5.2f,%+5.2f,%+5.2f]G, Yaw:%5.1f deg %s]",
                     active_mag_g[0], active_mag_g[1], active_mag_g[2], active_yaw_deg, dir_str);
        } else if (use_int_mag) {
          const float *int_mag_g = ist_avail ? mag_data.mag_gauss : lsm_data.mag_gauss;
          const char *int_tag    = ist_avail ? "IST" : "LSM";
          active_mag_g[0] = int_mag_g[0];
          active_mag_g[1] = int_mag_g[1];
          active_mag_g[2] = int_mag_g[2];
          float heading_rad = atan2f(-active_mag_g[1], active_mag_g[0]);
          active_yaw_deg = heading_rad * (180.0f / 3.1415926535f);
          if (active_yaw_deg < 0.0f) active_yaw_deg += 360.0f;

          if (!ahrs_mag_aligned && ahrs_valid) {
            mahony_ahrs_init_from_accel_mag(imu.accel_m_s2[1], -imu.accel_m_s2[0], imu.accel_m_s2[2],
                                            active_mag_g[0], active_mag_g[1], active_mag_g[2]);
            ahrs_mag_aligned = true;
          }
          /* Feed Active 3D Magnetometer Vector into AHRS (Layer 3 Heading-Only Fusion) */
          mahony_ahrs_update_mag(active_mag_g[0], active_mag_g[1], active_mag_g[2]);

          const char *dir_str = get_heading_direction(active_yaw_deg);
          chsnprintf(mag_field_str, sizeof(mag_field_str),
                     "MAG:[INT:%s, B:[%+5.2f,%+5.2f,%+5.2f]G, Yaw:%5.1f deg %s]",
                     int_tag, active_mag_g[0], active_mag_g[1], active_mag_g[2], active_yaw_deg, dir_str);
        } else {
          chsnprintf(mag_field_str, sizeof(mag_field_str), "MAG:[FAULT]");
        }

        if (baro_status == MSG_OK && baro_data.healthy) {
          len = chsnprintf(msg_buf, sizeof(msg_buf),
                           "[%4uHz-IMU|%2uHz-Baro|%2uHz-Mag] Acc:[%+5.2f, %+5.2f, %+5.2f] | %s | %s | %s | %s | %s:[P:%6.1fhPa, Alt:%+5.2fm] | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s\r\n",
                           (unsigned int)imu_rate_hz,
                           (unsigned int)baro_rate_hz,
                           (unsigned int)mag_rate_hz,
                           imu.accel_m_s2[0], imu.accel_m_s2[1], imu.accel_m_s2[2],
                           att_str,
                           ctl_str,
                           alt_str,
                           pos_str,
                           ms5611_get_type_name(),
                           baro_data.pressure_hpa,
                           baro_data.altitude_m,
                           mag_field_str,
                           safety_str,
                           l3g_str,
                           sd_str,
                           fram_str,
                           log_str,
                           io_str,
                           telem_str,
                           batt_str,
                           rc_str,
                           gps_str,
                           flow_str);
        } else {
          len = chsnprintf(msg_buf, sizeof(msg_buf),
                           "[1k-IMU] Acc:[%+5.2f, %+5.2f, %+5.2f] | %s | %s | %s | %s | Baro:[FAULT] | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s\r\n",
                           imu.accel_m_s2[0], imu.accel_m_s2[1], imu.accel_m_s2[2],
                           att_str,
                           ctl_str,
                           alt_str,
                           pos_str,
                           mag_field_str,
                           safety_str,
                           l3g_str,
                           sd_str,
                           fram_str,
                           log_str,
                           io_str,
                           telem_str,
                           batt_str,
                           rc_str,
                           gps_str,
                           flow_str);
        }
        if (len > 0) {
          /* Stream ASCII telemetry to USB CDC at full 50 Hz rate (USB OTG FS 12 Mbps).
           * TELEM1 is dedicated to MAVLink v2 in MavlinkThread.
           */
          if (SDU1.config != NULL && SDU1.config->usbp != NULL &&
              SDU1.config->usbp->state == USB_ACTIVE) {
            chnWriteTimeout(&SDU1, (const uint8_t *)msg_buf, (size_t)len, TIME_MS2I(10));
          }
        }
      }

    chThdSleepMilliseconds(20); /* 50 Hz loop cycle */
  }

  return 0;
}

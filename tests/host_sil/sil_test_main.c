#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "ch.h"
#include "hal.h"
#include "param_mgr.h"
#include "rc_input.h"
#include "px4io.h"
#include "mpu6000.h"
#include "safety.h"
#include "cli.h"
#include "mahony_ahrs.h"
#include "estimation/altitude/altitude_kf.h"
#include "position_kf.h"
#include "flight_controller.h"
#include "mixer.h"
#include "fast_math.h"
#include "filter_biquad.h"
#include "pid.h"
#include "mavlink_v2.h"
#include "mavlink_service.h"

/* External simulation hooks from sil_stubs.c */
extern uint8_t sil_fram_mem[32768];
extern bool sil_fram_ok;
extern px4io_status_t sil_io_status;
extern uint16_t sil_io_pwm[8];
extern uint16_t sil_aux_pwm[6];
extern mpu6000_health_t sil_mpu_health;
extern uint32_t sil_mpu_samples;
extern bool sil_batt_critical;
extern bool sil_usb_stalled;
extern char sil_usb_tx_buf[65536];
extern size_t sil_usb_tx_len;

void sil_fram_reset(void);
void sil_usb_reset_io(void);
void sil_usb_rx_push(const char *str);

static int g_pass = 0;
static int g_fail = 0;

#define TEST_ASSERT(cond, msg) do { \
  if (!(cond)) { \
    printf("  [FAIL] %s (line %d): %s\n", __func__, __LINE__, msg); \
    g_fail++; \
    return; \
  } \
} while (0)

#define TEST_PASS(name) do { \
  printf("  [PASS] %s\n", name); \
  g_pass++; \
} while (0)

/* =========================================================================
 * TEST 1: FRAM & Param Manager Persistence + CRC32 Corruption Recovery
 * ========================================================================= */
static void test_fram_and_param_mgr(void) {
  sil_fram_reset();
  TEST_ASSERT(param_mgr_init(), "Fresh FRAM init failed");
  TEST_ASSERT(param_mgr_get_boot_count() == 1, "Boot count should be 1 on fresh format");

  /* Set RC and Actuator parameters */
  TEST_ASSERT(param_set(PARAM_RC_MAP_ARM_SW, 5.0f), "param_set ARM_SW");
  TEST_ASSERT(param_set(PARAM_RC_MAP_MODE_SW, 6.0f), "param_set MODE_SW");
  TEST_ASSERT(param_set(PARAM_CAL_MAG0_XOFF, -0.1013f), "param_set negative mag xoff");

  param_actuator_t *act = param_get_actuator();
  act->main_pins[0].min_us = 1050;
  act->main_pins[0].max_us = 1950;
  act->main_pins[0].disarm_us = 900;
  act->main_pins[0].func = 1;
  act->main_pins[0].reversed = 0;

  TEST_ASSERT(param_save_all(), "param_save_all failed");
  TEST_ASSERT(param_save_actuator(act), "param_save_actuator failed");

  /* Simulate MCU reboot: re-init from same FRAM */
  TEST_ASSERT(param_mgr_init(), "Reboot FRAM init failed");
  TEST_ASSERT(param_mgr_get_boot_count() == 2, "Boot count should increment to 2");
  TEST_ASSERT(fabsf(param_get(PARAM_RC_MAP_ARM_SW) - 5.0f) < 1e-5f, "ARM_SW not persisted");
  TEST_ASSERT(fabsf(param_get(PARAM_RC_MAP_MODE_SW) - 6.0f) < 1e-5f, "MODE_SW not persisted");
  TEST_ASSERT(fabsf(param_get(PARAM_CAL_MAG0_XOFF) - (-0.1013f)) < 1e-5f, "MAG0_XOFF not persisted");
  param_actuator_t *act2 = param_get_actuator();
  TEST_ASSERT(act2->main_pins[0].min_us == 1050 && act2->main_pins[0].func == 1, "Actuator pin not persisted");

  /* Adversarial: Corrupt 1 bit in FRAM Params Sector 2 */
  sil_fram_mem[FRAM_ADDR_PARAMS_TABLE + 12] ^= 0x01;
  TEST_ASSERT(param_mgr_init(), "Init should recover safely on CRC32 mismatch");
  TEST_ASSERT(fabsf(param_get(PARAM_CAL_MAG0_XOFF) - 0.0f) < 1e-5f, "Corrupted params should reset to default 0.0");

  TEST_PASS("FRAM & Param Manager Persistence + CRC32 Corruption Recovery");
}

/* =========================================================================
 * TEST 2: RC Input (FlySky FS-i6 6CH PPM + SBUS + Failsafe + Edge Cases)
 * ========================================================================= */
static void test_rc_input_flysky_and_adversarial(void) {
  sil_fram_reset();
  param_mgr_init();
  rc_input_init();

  /* Case A: FlySky FS-i6 6-channel PPM (protocol = 1, count = 6) */
  memset(&sil_io_status, 0, sizeof(sil_io_status));
  sil_io_status.online = true;
  sil_io_status.rc_ok = true;
  sil_io_status.rc_failsafe = false;
  sil_io_status.rc_protocol = 1; /* PPM */
  sil_io_status.rc_count = 6;
  sil_io_status.rc_pwm[0] = 1500; /* Roll center */
  sil_io_status.rc_pwm[1] = 2000; /* Pitch max */
  sil_io_status.rc_pwm[2] = 1000; /* Throttle min */
  sil_io_status.rc_pwm[3] = 1510; /* Yaw inside deadband (+/-20us) */
  sil_io_status.rc_pwm[4] = 1950; /* CH5 Arm Switch HIGH */
  sil_io_status.rc_pwm[5] = 1500; /* CH6 Mode Switch MID */

  param_set(PARAM_RC_MAP_ARM_SW, 5.0f);
  param_set(PARAM_RC_MAP_MODE_SW, 6.0f);
  rc_input_update();

  rc_input_data_t rc;
  rc_input_get_data(&rc);
  TEST_ASSERT(rc.active == true, "RC should be active");
  TEST_ASSERT(strcmp(rc_input_get_protocol_name(rc.protocol), "PPM") == 0, "Protocol should be PPM");
  TEST_ASSERT(fabsf(rc.roll - 0.0f) < 1e-4f, "Roll center should be 0");
  TEST_ASSERT(fabsf(rc.pitch - 1.0f) < 1e-4f, "Pitch max should be +1.0");
  TEST_ASSERT(fabsf(rc.throttle - 0.0f) < 1e-4f, "Throttle min should be 0.0");
  TEST_ASSERT(fabsf(rc.yaw - 0.0f) < 1e-4f, "Yaw inside 20us deadband should be 0.0");
  TEST_ASSERT(rc.arm_switch == RC_SWITCH_HIGH, "CH5 HIGH should decode as RC_SWITCH_HIGH");
  TEST_ASSERT(rc.mode_switch == RC_SWITCH_MID, "CH6 MID should decode as RC_SWITCH_MID");
  TEST_ASSERT(rc.aux3_switch == RC_SWITCH_LOW && rc.aux4_switch == RC_SWITCH_LOW,
              "Out-of-range aux channels on 6CH RX must be LOW");

  /* Case B: Failsafe triggered by PX4IO (must stay RC_STATUS_FAILSAFE even if frame counter freezes >500ms) */
  sil_io_status.rc_failsafe = true;
  rc_input_update();
  rc_input_get_data(&rc);
  TEST_ASSERT(rc.active == false && rc.failsafe == true && rc.status == RC_STATUS_FAILSAFE,
              "Failsafe must deactivate RC");
  TEST_ASSERT(rc.throttle == 0.0f && rc.roll == 0.0f && rc.arm_switch == RC_SWITCH_LOW && rc.mode_switch == RC_SWITCH_LOW,
              "Failsafe must zero sticks and reset switches to LOW");
  sil_advance_time_ms(600);
  rc_input_update();
  rc_input_get_data(&rc);
  TEST_ASSERT(rc.active == false && rc.failsafe == true && rc.status == RC_STATUS_FAILSAFE,
              "Active FAILSAFE must not downgrade to TIMEOUT after 600ms");

  /* Case C: Receiver disconnected (rc_ok = false) */
  sil_io_status.rc_failsafe = false;
  sil_io_status.rc_ok = false;
  rc_input_update();
  rc_input_get_data(&rc);
  TEST_ASSERT(rc.active == false && rc.failsafe == true, "Disconnected RX must trigger failsafe");

  /* Case D: Stale frame counter frozen at 9429 for >500ms while rc_ok stays true */
  sil_io_status.rc_ok = true;
  sil_io_status.rc_failsafe = false;
  sil_io_status.rc_frame_count = 9429;
  rc_input_update();
  rc_input_get_data(&rc);
  TEST_ASSERT(rc.active == true, "Fresh frame 9429 should be active");
  sil_advance_time_ms(600);
  rc_input_update();
  rc_input_get_data(&rc);
  TEST_ASSERT(rc.active == false && rc.failsafe == true && rc.status == RC_STATUS_TIMEOUT,
              "Frozen frame_count >500ms must trigger RC_STATUS_TIMEOUT");
  sil_advance_time_ms(20);
  rc_input_update();
  rc_input_get_data(&rc);
  TEST_ASSERT(rc.active == false && rc.status == RC_STATUS_TIMEOUT,
              "Frozen frame_count must NOT oscillate back to active after 20ms");

  /* Case E: Simultaneous rc_ok=false && rc_failsafe=true must report RC_STATUS_FAILSAFE (not TIMEOUT) */
  sil_io_status.online = true;
  sil_io_status.rc_ok = false;
  sil_io_status.rc_failsafe = true;
  rc_input_update();
  rc_input_get_data(&rc);
  TEST_ASSERT(rc.active == false && rc.failsafe == true && rc.status == RC_STATUS_FAILSAFE,
              "Simultaneous rc_ok=false and rc_failsafe=true must report RC_STATUS_FAILSAFE");

  /* Case F: PX4IO offline (online=false) after previous valid frames must report RC_STATUS_TIMEOUT */
  sil_io_status.online = false;
  rc_input_update();
  rc_input_get_data(&rc);
  TEST_ASSERT(rc.active == false && rc.failsafe == true && rc.status == RC_STATUS_TIMEOUT,
              "PX4IO offline must report RC_STATUS_TIMEOUT");

  TEST_PASS("RC Input (FlySky 6CH PPM, Deadband, Out-of-bounds Switch Guard, Failsafe, Stale Watchdog)");
}

/* =========================================================================
 * TEST 3: Safety Supervisor (5 Pre-Arm Checks, RC Loss, Crash Tilt vs Flip)
 * ========================================================================= */
static void test_safety_supervisor(void) {
  sil_fram_reset();
  param_mgr_init();
  rc_input_init();
  safety_init();
  param_set(PARAM_RC_MAP_ARM_SW, 5.0f);
  param_set(PARAM_CBRK_IO_SAFETY, 0.0f); /* Enforce physical safety switch for test */

  memset(&sil_io_status, 0, sizeof(sil_io_status));
  sil_io_status.online = true;
  sil_io_status.safety_off = false; /* Locked */
  sil_io_status.rc_ok = true;
  sil_io_status.rc_count = 6;
  sil_io_status.rc_pwm[0] = 1500;
  sil_io_status.rc_pwm[1] = 1500;
  sil_io_status.rc_pwm[2] = 1000; /* Throttle low */
  sil_io_status.rc_pwm[3] = 1500;
  sil_io_status.rc_pwm[4] = 1000; /* Arm switch LOW */
  sil_io_status.rc_pwm[5] = 1500;
  sil_mpu_health.is_healthy = true;
  sil_mpu_samples = 500;
  sil_batt_critical = false;
  rc_input_update();

  safety_prearm_error_t err = PREARM_OK;

  /* 1. Safety switch locked -> must fail arm */
  TEST_ASSERT(!safety_arm(&err), "Must reject arm when safety locked");
  TEST_ASSERT(err == PREARM_ERR_SAFETY_LOCKED, "Expected PREARM_ERR_SAFETY_LOCKED");

  /* 2. Unlock safety, break IMU -> must fail */
  sil_io_status.safety_off = true;
  sil_mpu_health.is_healthy = false;
  TEST_ASSERT(!safety_arm(&err), "Must reject arm when IMU unhealthy");
  TEST_ASSERT(err == PREARM_ERR_IMU_NOT_READY, "Expected PREARM_ERR_IMU_NOT_READY");
  sil_mpu_health.is_healthy = true;

  /* 3. High throttle -> must fail */
  sil_io_status.rc_pwm[2] = 1300; /* > 10% */
  rc_input_update();
  TEST_ASSERT(!safety_arm(&err), "Must reject arm when throttle > 10%");
  TEST_ASSERT(err == PREARM_ERR_THROTTLE_HIGH, "Expected PREARM_ERR_THROTTLE_HIGH");
  sil_io_status.rc_pwm[2] = 1000;
  rc_input_update();

  /* 4. Battery critical -> must fail */
  sil_batt_critical = true;
  TEST_ASSERT(!safety_arm(&err), "Must reject arm when battery critical");
  TEST_ASSERT(err == PREARM_ERR_BATTERY_CRITICAL, "Expected PREARM_ERR_BATTERY_CRITICAL");
  sil_batt_critical = false;

  /* 5. All checks pass -> ARM! */
  TEST_ASSERT(safety_arm(&err) && err == PREARM_OK, "Should arm when all prearm checks pass");
  TEST_ASSERT(safety_is_armed(), "safety_is_armed should be true");

  /* 6. Acro Flip Shield: Tilt 75 deg BUT gyro rate 400 deg/s -> must NOT disarm */
  float fast_rates[3] = { 400.0f, 0.0f, 0.0f };
  for (int i = 0; i < 6; i++) {
    sil_advance_time_ms(100);
    safety_check_attitude_crash(75.0f, 0.0f, fast_rates, false, 100);
  }
  TEST_ASSERT(safety_is_armed(), "Acro flip (>300 dps) must not trigger crash disarm");

  /* 7. Real Crash Tilt: Tilt 75 deg AND gyro rate 10 deg/s for >= 500ms -> MUST DISARM */
  float slow_rates[3] = { 10.0f, 0.0f, 0.0f };
  for (int i = 0; i < 7; i++) {
    sil_advance_time_ms(100);
    safety_check_attitude_crash(75.0f, 0.0f, slow_rates, false, 100);
  }
  TEST_ASSERT(!safety_is_armed(), "Sustained static >60 deg tilt must trigger crash disarm");

  TEST_PASS("Safety Supervisor (5 Prearm Checks, Flip Shield, Crash Tilt Disarm)");
}

/* =========================================================================
 * TEST 4: CLI Command Processor & Non-Blocking USB Stream Stress Test
 * ========================================================================= */
static void test_cli_and_nonblocking_usb(void) {
  sil_fram_reset();
  param_mgr_init();
  rc_input_init();
  sil_usb_reset_io();
  cli_init();

  /* Send real GCS command sequence */
  sil_usb_rx_push("param_set RC_MAP_ARM_SW 6\r\n");
  sil_usb_rx_push("param_set CAL_MAG0_XOFF -0.2500\r\n");
  sil_usb_rx_push("act_pin M 0 1 1000 2000 900 0\r\n");
  sil_usb_rx_push("param_save\r\n");
  sil_usb_rx_push("rc_info\r\n");
  sil_usb_rx_push("param_list\r\n");

  for (int i = 0; i < 500; i++) {
    cli_poll();
  }

  TEST_ASSERT(fabsf(param_get(PARAM_RC_MAP_ARM_SW) - 6.0f) < 1e-4f, "CLI param_set RC_MAP_ARM_SW failed");
  TEST_ASSERT(fabsf(param_get(PARAM_CAL_MAG0_XOFF) - (-0.25f)) < 1e-4f, "CLI negative float param_set failed");
  TEST_ASSERT(strstr(sil_usb_tx_buf, "saved to FRAM") != NULL, "CLI param_save confirmation missing");
  TEST_ASSERT(strstr(sil_usb_tx_buf, "RC_MAP_ARM_SW") != NULL, "CLI param_list output missing");

  /* Adversarial USB Stall Test: stall USB TX and run param_list -> must NOT hang! */
  sil_usb_reset_io();
  sil_usb_stalled = true;
  sil_usb_rx_push("param_list\r\n");
  for (int i = 0; i < 50; i++) {
    cli_poll();
  }
  sil_usb_stalled = false;
  TEST_ASSERT(sil_usb_tx_len == 0, "Stalled USB should drop output without blocking");

  /* Verify ESC Calibration on AUX 1-4 holds 2000us even while 1000Hz fast loop runs disarmed */
  sil_usb_reset_io();
  flight_controller_init();
  sil_usb_rx_push("esc_cal max\r\n");
  cli_poll();
  float zero_gyro[3] = {0.0f, 0.0f, 0.0f};
  for (int i = 0; i < 100; i++) {
    flight_controller_update_fast_loop(zero_gyro, NULL);
  }
  TEST_ASSERT(sil_aux_pwm[0] == 2000 && sil_aux_pwm[3] == 2000, "AUX 1-4 must hold 2000us during esc_cal max");

  sil_usb_rx_push("esc_cal stop\r\n");
  cli_poll();
  flight_controller_update_fast_loop(zero_gyro, NULL);
  TEST_ASSERT(sil_aux_pwm[0] == 900 && sil_aux_pwm[3] == 900, "AUX 1-4 must return to 900us after esc_cal stop");

  /* Verify Armed on Ground with 0% throttle + baro drift (+0.8m) + vibration stays at 1050us idle */
  rc_input_data_t gnd_rc;
  memset(&gnd_rc, 0, sizeof(gnd_rc));
  gnd_rc.active = true;
  gnd_rc.status = RC_STATUS_OK;
  gnd_rc.throttle = 0.0f;
  gnd_rc.mode_switch = RC_SWITCH_MID; /* ALT_HOLD */
  altitude_state_t drift_alt;
  memset(&drift_alt, 0, sizeof(drift_alt));
  drift_alt.height_m = 0.80f; /* Simulated +0.8m baro drift on desk */
  ahrs_state_t lvl_ahrs;
  memset(&lvl_ahrs, 0, sizeof(lvl_ahrs));
  lvl_ahrs.q.q0 = 1.0f;
  flight_controller_update_outer_loop(&gnd_rc, &lvl_ahrs, &drift_alt, true, 0.02f);
  float vib_gyro[3] = {0.5f, -0.5f, 0.2f};
  uint16_t gnd_pwm[4] = {0};
  flight_controller_update_fast_loop(vib_gyro, gnd_pwm);
  TEST_ASSERT(gnd_pwm[0] == PWM_PULSE_IDLE && gnd_pwm[1] == PWM_PULSE_IDLE &&
              gnd_pwm[2] == PWM_PULSE_IDLE && gnd_pwm[3] == PWM_PULSE_IDLE,
              "Armed on desk at 0% throttle must hold PWM_PULSE_IDLE even with baro drift & vibration");

  /* Verify Yaw setpoint integrates continuously in Angle mode (doesn't reset to current yaw each tick) */
  gnd_rc.mode_switch = RC_SWITCH_LOW; /* STABILIZE */
  gnd_rc.yaw = 0.5f;
  lvl_ahrs.euler.yaw = 0.0f;
  for (int i = 0; i < 10; i++) {
    flight_controller_update_outer_loop(&gnd_rc, &lvl_ahrs, &drift_alt, true, 0.02f);
  }
  flight_controller_status_t fc_diag;
  flight_controller_get_status(&fc_diag);
  TEST_ASSERT(fc_diag.target_yaw_deg > 15.0f && fc_diag.target_yaw_deg < 21.0f,
              "Angle mode yaw setpoint must integrate continuously (~18 deg after 10 steps)");

  TEST_PASS("CLI Command Processor & Non-Blocking USB Stall Resilience + AUX ESC Cal");
}

/* =========================================================================
 * TEST 5: Closed-Loop 6-DOF Flight Simulation (Real C Firmware Stack)
 * ========================================================================= */
static void test_closed_loop_flight_stack(void) {
  sil_fram_reset();
  param_mgr_init();
  mahony_ahrs_init(NULL);
  altitude_kf_init(NULL);
  flight_controller_init();

  float z_ned = 0.0f;    /* Down is positive */
  float vz_ned = 0.0f;
  float roll_rad = 0.0f, pitch_rad = 0.0f;
  float roll_rate = 0.0f, pitch_rate = 0.0f, yaw_rate = 0.0f;

  const float dt = 0.001f; /* 1000 Hz */
  const float g = 9.80665f;
  const float hover_thr = 0.50f;
  bool nan_detected = false;

  rc_input_data_t rc;
  memset(&rc, 0, sizeof(rc));
  rc.active = true;
  rc.status = RC_STATUS_OK;
  rc.mode_switch = RC_SWITCH_MID; /* FLIGHT_MODE_ALT_HOLD */

  bool armed = true;

  for (int step = 0; step < 6000; step++) {
    float t = step * dt;
    sil_advance_time_ms(1);

    if (t < 1.5f) {
      rc.throttle = 0.75f; /* Climb */
      rc.pitch = 0.0f;
    } else if (t < 3.0f) {
      rc.throttle = 0.50f; /* Hold */
      rc.pitch = 0.0f;
    } else if (t < 5.0f) {
      rc.throttle = 0.50f;
      rc.pitch = 0.35f;    /* Pitch forward */
    } else {
      rc.throttle = 0.50f;
      rc.pitch = 0.0f;
    }

    float cr = cosf(roll_rad), sr = sinf(roll_rad);
    float cp = cosf(pitch_rad), sp = sinf(pitch_rad);
    float acc_b[3] = {
      g * sp,
      -g * sr * cp,
      -g * cr * cp
    };
    float gyro_b[3] = { roll_rate, pitch_rate, yaw_rate };

    /* 1. Mahony AHRS @ 1000Hz */
    mahony_ahrs_update_imu(gyro_b[0], gyro_b[1], gyro_b[2],
                           acc_b[0], acc_b[1], acc_b[2], dt);
    ahrs_state_t ahrs;
    mahony_ahrs_get_state(&ahrs);

    /* 2. Altitude KF @ 1000Hz predict, 50Hz baro update */
    altitude_kf_predict_imu(acc_b[0], acc_b[1], acc_b[2], &ahrs.q, dt);
    if (step % 20 == 0) {
      altitude_kf_update_baro(-z_ned, 0.02f, false);
    }
    altitude_state_t alt;
    altitude_kf_get_state(&alt);

    /* 3. Outer Loop @ 50Hz (every 20ms) */
    if (step % 20 == 0) {
      flight_controller_update_outer_loop(&rc, &ahrs, &alt, armed, 0.02f);
    }

    /* 4. Inner Loop + Mixer @ 1000Hz */
    uint16_t motor_pwm[4] = {900, 900, 900, 900};
    flight_controller_update_fast_loop(gyro_b, motor_pwm);

    for (int m = 0; m < 4; m++) {
      if (isnan((float)motor_pwm[m]) || motor_pwm[m] < 900 || motor_pwm[m] > 2000) {
        nan_detected = true;
      }
    }

    /* 5. Rigid-Body Plant Dynamics (Quad-X: M1=FR, M2=RL, M3=FL, M4=RR) */
    float avg_norm = ((motor_pwm[0] + motor_pwm[1] + motor_pwm[2] + motor_pwm[3]) * 0.25f - 1000.0f) / 1000.0f;
    float thrust_acc = (avg_norm / hover_thr) * g;
    float roll_torque  = ((float)(motor_pwm[1] + motor_pwm[2]) - (float)(motor_pwm[0] + motor_pwm[3])) * 0.02f;
    float pitch_torque = ((float)(motor_pwm[0] + motor_pwm[2]) - (float)(motor_pwm[1] + motor_pwm[3])) * 0.02f;

    roll_rate  += (roll_torque - 2.0f * roll_rate) * dt;
    pitch_rate += (pitch_torque - 2.0f * pitch_rate) * dt;
    roll_rad   += roll_rate * dt;
    pitch_rad  += pitch_rate * dt;

    float az_true = g - thrust_acc * cosf(roll_rad) * cosf(pitch_rad);
    vz_ned += az_true * dt;
    z_ned  += vz_ned * dt;
    if (z_ned > 0.0f) { z_ned = 0.0f; vz_ned = 0.0f; }
  }

  float final_alt_m = -z_ned;
  printf("    [INFO] 6-DOF Sim Final Alt: %.2fm | Final Pitch: %.2f deg | NaN: %s\n",
         final_alt_m, pitch_rad * 57.29578f, nan_detected ? "YES" : "NO");

  TEST_ASSERT(!nan_detected, "NaN or out-of-range PWM detected in 6-DOF loop");
  TEST_ASSERT(final_alt_m > 0.1f && final_alt_m < 25.0f, "Altitude diverged in closed-loop flight");
  TEST_ASSERT(fabsf(pitch_rad * 57.29578f) < 2.0f, "Pitch failed to level back within 2 deg");

  TEST_PASS("Closed-Loop 6-DOF Flight Stack (AHRS + AltKF + Cascaded PID + Mixer)");
}

static void test_freeze_and_nan_regression(void) {
  /* 1. wrap_pi(INFINITY) and wrap_pi(1e9f) must return finite in O(1) without hanging */
  float w_inf = wrap_pi(INFINITY);
  float w_ninf = wrap_pi(-INFINITY);
  float w_huge = wrap_pi(1e9f);
  float w2_inf = wrap_2pi(INFINITY);
  TEST_ASSERT(isfinite(w_inf) && w_inf == 0.0f, "wrap_pi(INFINITY) did not return 0.0f");
  TEST_ASSERT(isfinite(w_ninf) && w_ninf == 0.0f, "wrap_pi(-INFINITY) did not return 0.0f");
  TEST_ASSERT(isfinite(w_huge) && fabsf(w_huge) <= M_PI_F + 1e-4f, "wrap_pi(1e9f) out of bounds");
  TEST_ASSERT(isfinite(w2_inf) && w2_inf == 0.0f, "wrap_2pi(INFINITY) did not return 0.0f");

  /* 2. pid_update() with NaN input must not poison internal state */
  pid_controller_t pid;
  pid_init(&pid, 1.0f, 0.5f, 0.1f, 0.0f, -1.0f, 1.0f, 0.5f, 30.0f);
  float out_ok = pid_update(&pid, 1.0f, 0.0f, 0.01f);
  TEST_ASSERT(isfinite(out_ok), "pid_update initial output not finite");
  float out_nan = pid_update(&pid, NAN, 0.0f, 0.01f);
  TEST_ASSERT(isfinite(out_nan) && out_nan == 0.0f, "pid_update(NaN) did not return 0.0f");
  float out_rec = pid_update(&pid, 1.0f, 0.0f, 0.01f);
  TEST_ASSERT(isfinite(out_rec) && isfinite(pid.integrator) && isfinite(pid.last_d),
              "pid_update state remained poisoned after NaN");

  /* 3. filter_biquad_apply() with NaN must recover cleanly */
  filter_biquad_t bq;
  filter_biquad_init_lowpass(&bq, 30.0f, 1000.0f);
  float bq_nan = filter_biquad_apply(&bq, NAN);
  TEST_ASSERT(isfinite(bq_nan) && bq_nan == 0.0f, "filter_biquad_apply(NaN) did not return 0.0f");
  float bq_rec = filter_biquad_apply(&bq, 1.0f);
  TEST_ASSERT(isfinite(bq_rec) && isfinite(bq.d1) && isfinite(bq.d2),
              "filter_biquad_apply remained poisoned after NaN");

  /* 4. altitude_kf_predict_imu(NULL, ...) must not crash */
  altitude_kf_init(NULL);
  altitude_kf_predict_imu(0.0f, 0.0f, -9.80665f, NULL, 0.001f);
  altitude_state_t alt_st;
  TEST_ASSERT(altitude_kf_get_state(&alt_st) && isfinite(alt_st.z),
              "altitude_kf_predict_imu(NULL) corrupted state");

  TEST_PASS("Freeze & NaN Regression (wrap_pi Inf/1e9, PID NaN, Biquad NaN, AltKF NULL)");
}

static void test_compass_drift_regression(void) {
  /* 1. Initial alignment facing East (+90 deg): body mag = [0.0, -0.38, +0.22] G (total ~0.44G) */
  mahony_ahrs_init(NULL);
  bool aligned = mahony_ahrs_init_from_accel_mag(0.0f, 0.0f, -9.80665f, 0.0f, -0.38f, 0.22f);
  TEST_ASSERT(aligned, "mahony_ahrs_init_from_accel_mag failed");

  ahrs_state_t st;
  TEST_ASSERT(mahony_ahrs_get_state(&st), "mahony_ahrs_get_state failed after align");
  TEST_ASSERT(fabsf(st.yaw_deg - 90.0f) < 2.0f, "Initial mag alignment did not snap to +90 deg East");

  /* 2. Distorted indoor field (~0.90G, norm > 0.704G gate) + 0.015 rad/s (~0.86 deg/s) uncalibrated Z gyro drift
   * Must NOT drop weight to 0.0 and let Yaw run away indefinitely over 5s (4.3 deg uncorrected drift) */
  float gz_drift = 0.015f;
  for (int i = 0; i < 5000; i++) {
    if ((i % 20) == 0) {
      mahony_ahrs_update_mag(0.0f, -0.78f, 0.45f); /* norm = 0.900G (> 1.6 * 0.44G) */
    }
    mahony_ahrs_update_imu(0.0f, 0.0f, gz_drift, 0.0f, 0.0f, -9.80665f, 0.001f);
  }
  TEST_ASSERT(mahony_ahrs_get_state(&st), "mahony_ahrs_get_state failed after indoor drift test");
  TEST_ASSERT(fabsf(st.yaw_deg - 90.0f) < 5.0f, "AHRS yaw drifted under distorted indoor field");

  /* 3. Verify 180-deg anti-gimbal convergence (PX4 atan2f method has no sin(180)=0 lockup) */
  mahony_ahrs_init_from_accel(0.0f, 0.0f, -9.80665f, 0.0f); /* Start at 0 deg North */
  for (int i = 0; i < 12000; i++) {
    if ((i % 20) == 0) {
      mahony_ahrs_update_mag(-0.38f, 0.0f, 0.22f); /* True heading = 180 deg South */
    }
    mahony_ahrs_update_imu(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, -9.80665f, 0.001f);
  }
  TEST_ASSERT(mahony_ahrs_get_state(&st), "mahony_ahrs_get_state failed after 180-deg test");
  TEST_ASSERT(fabsf(fabsf(st.yaw_deg) - 180.0f) < 5.0f, "PX4 atan2f method stuck at 180 deg singularity");

  /* 4. Pitch nose down -36 deg while holding +158 deg heading (Northern Hemisphere +Z Down):
   * Verifies tilt-compensated NED heading does not drift when Pitch != 0 */
  const float yaw0 = 158.0f * (3.14159265f / 180.0f);
  const float bn = 0.32f, bd = 0.29f; /* Northern Hemisphere (+Down) */
  const float bx0 = bn * cosf(yaw0), by0 = -bn * sinf(yaw0), bz0 = bd;
  mahony_ahrs_init_from_accel_mag(0.0f, 0.0f, -9.80665f, bx0, by0, bz0);
  const float pitch_rad = -36.0f * (3.14159265f / 180.0f);
  const float cp = cosf(pitch_rad), sp = sinf(pitch_rad);
  const float ax_p = -9.80665f * (-sp);
  const float az_p = -9.80665f * cp;
  const float bx_p = bx0 * cp - bz0 * sp;
  const float bz_p = bx0 * sp + bz0 * cp;
  mahony_ahrs_init_from_accel(ax_p, 0.0f, az_p, yaw0);
  for (int i = 0; i < 3000; i++) {
    if ((i % 20) == 0) {
      mahony_ahrs_update_mag(bx_p, by0, bz_p);
    }
    mahony_ahrs_update_imu(0.0f, 0.0f, 0.0f, ax_p, 0.0f, az_p, 0.001f);
  }
  TEST_ASSERT(mahony_ahrs_get_state(&st), "mahony_ahrs_get_state failed after pitch-down test");
  TEST_ASSERT(fabsf(st.yaw_deg - 158.0f) < 1.5f, "Heading drifted during -36 deg pitch-down with +Z Down");

  TEST_PASS("Compass Anti-Drift Regression (Boot Mag Align + PX4 atan2f Indoor Lock)");
}

static void test_gps_no_runaway_regression(void) {
  position_kf_init(NULL);
  quaternion_t q_id = {1.0f, 0.0f, 0.0f, 0.0f};

  /* 1. Without Home / GPS connected: 5 seconds of accel residual must NOT drift away */
  for (int i = 0; i < 5000; i++) {
    position_kf_predict_imu(0.15f, -0.10f, -9.80665f, &q_id, 0.001f);
  }
  position_state_t pos;
  TEST_ASSERT(position_kf_get_state(&pos), "position_kf_get_state failed");
  TEST_ASSERT(fabsf(pos.x) < 0.01f && fabsf(pos.y) < 0.01f && fabsf(pos.vx) < 0.01f,
              "Position KF drifted without GPS/Home!");

  /* 2. With Home set and GPS lost (>3s): velocity must damp instead of quadratic runaway */
  position_kf_set_home(210000000, 1058000000);
  position_kf_update_gps(210000000, 1058000000, 0.0f, 0.0f, 1.5f, 0.2f, 0.2f);
  position_kf_predict_imu(0.0f, 0.0f, -9.80665f, &q_id, 0.001f);
  sil_advance_time_ms(3500);
  for (int i = 0; i < 2000; i++) {
    position_kf_predict_imu(0.20f, 0.20f, -9.80665f, &q_id, 0.001f);
  }
  TEST_ASSERT(position_kf_get_state(&pos), "position_kf_get_state failed after GPS loss");
  TEST_ASSERT(pos.gps_lost == true && fabsf(pos.vx) < 0.1f && fabsf(pos.x) < 1.0f,
              "Position KF ran away after GPS timeout");

  TEST_PASS("GPS / Position KF Zero-Runaway & Failsafe Damping Regression");
}

/* =========================================================================
 * TEST 9: ALT_HOLD Hands-Off Hold with Unknown Hover Throttle + Board Tilt
 * Reproduces field report: "STABILIZE flies but height is not held and the
 * pilot must keep correcting throttle". The plant hovers at 62% motor command
 * (heavier than the 45% default). Pilot flies STABILIZE to ~2 m, then flips to
 * ALT_HOLD with the throttle stick centred and lets go for 14 s.
 * ========================================================================= */
static void test_alt_hold_hover_mismatch(void) {
  sil_fram_reset();
  param_mgr_init();
  mahony_ahrs_init(NULL);
  altitude_kf_init(NULL);
  flight_controller_init();

  const float dt = 0.001f;
  const float g = 9.80665f;
  const float plant_hover_cmd = 0.62f; /* normalized PWM (above 1000us) needed to hover */
  float z_ned = 0.0f, vz_ned = 0.0f;
  float roll_rad = 0.0f, pitch_rad = 0.0f, roll_rate = 0.0f, pitch_rate = 0.0f;
  bool nan_detected = false;
  float thrust_acc_prev = 0.0f; /* accelerometer measures specific force (thrust / mass) */

  rc_input_data_t rc;
  memset(&rc, 0, sizeof(rc));
  rc.active = true;
  rc.status = RC_STATUS_OK;
  rc.mode_switch = RC_SWITCH_LOW; /* STABILIZE */
  float stick = 0.0f;

  float entry_alt = 0.0f, max_dev = 0.0f;
  for (int step = 0; step < 20000; step++) {
    float t = step * dt;
    sil_advance_time_ms(1);
    float h = -z_ned;

    if (t < 6.0f) {
      /* Human pilot model in STABILIZE: chase 2.0 m with throttle stick */
      if (step % 20 == 0) {
        stick += (0.04f * (2.0f - h) + 0.08f * (0.0f - (-vz_ned))) * 0.2f;
        if (stick < 0.0f) stick = 0.0f;
        if (stick > 1.0f) stick = 1.0f;
      }
      rc.throttle = (t < 0.3f) ? 0.0f : stick;
    } else {
      rc.mode_switch = RC_SWITCH_MID; /* ALT_HOLD, hands off */
      rc.throttle = 0.50f;
      if (entry_alt == 0.0f) entry_alt = h;
      if (t > 8.0f) {
        float dev = fabsf(h - entry_alt);
        if (dev > max_dev) max_dev = dev;
      }
    }

    /* On the ground the IMU reads -1 g; in the air it reads the rotor thrust along body -Z */
    float acc_b[3] = { 0.0f, 0.0f, (z_ned >= 0.0f && thrust_acc_prev < g) ? -g : -thrust_acc_prev };
    float gyro_b[3] = { roll_rate, pitch_rate, 0.0f };

    mahony_ahrs_update_imu(gyro_b[0], gyro_b[1], gyro_b[2], acc_b[0], acc_b[1], acc_b[2], dt);
    ahrs_state_t ahrs;
    mahony_ahrs_get_state(&ahrs);
    altitude_kf_predict_imu(acc_b[0], acc_b[1], acc_b[2], &ahrs.q, dt);
    if (step % 20 == 0) {
      altitude_kf_update_baro(-z_ned, 0.02f, false);
    }
    altitude_state_t alt;
    altitude_kf_get_state(&alt);
    if (step % 20 == 0) {
      flight_controller_update_outer_loop(&rc, &ahrs, &alt, true, 0.02f);
    }

    uint16_t motor_pwm[4] = {900, 900, 900, 900};
    flight_controller_update_fast_loop(gyro_b, motor_pwm);
    for (int m = 0; m < 4; m++) {
      if (motor_pwm[m] < 900 || motor_pwm[m] > 2000) nan_detected = true;
    }

    float avg_norm = ((motor_pwm[0] + motor_pwm[1] + motor_pwm[2] + motor_pwm[3]) * 0.25f - 1000.0f) / 1000.0f;
    float thrust_acc = (avg_norm / plant_hover_cmd) * g;
    thrust_acc_prev = thrust_acc;
    float roll_torque  = ((float)(motor_pwm[1] + motor_pwm[2]) - (float)(motor_pwm[0] + motor_pwm[3])) * 0.02f;
    float pitch_torque = ((float)(motor_pwm[0] + motor_pwm[2]) - (float)(motor_pwm[1] + motor_pwm[3])) * 0.02f;
    roll_rate  += (roll_torque - 2.0f * roll_rate) * dt;
    pitch_rate += (pitch_torque - 2.0f * pitch_rate) * dt;
    roll_rad   += roll_rate * dt;
    pitch_rad  += pitch_rate * dt;

    float az_true = g - thrust_acc * cosf(roll_rad) * cosf(pitch_rad);
    vz_ned += az_true * dt;
    z_ned  += vz_ned * dt;
    if (z_ned > 0.0f) { z_ned = 0.0f; vz_ned = 0.0f; }
  }

  float final_alt = -z_ned;
  /* Disarm -> learned hover throttle must be persisted (PX4 MPC_THR_HOVER behaviour) */
  flight_controller_update_outer_loop(&rc, NULL, NULL, false, 0.02f);
  printf("    [INFO] ALT_HOLD entry %.2fm -> final %.2fm | max dev %.2fm | learned MPC_THR_HOVER %.3f\n",
         entry_alt, final_alt, max_dev, param_get(PARAM_MPC_THR_HOVER));
  TEST_ASSERT(param_get(PARAM_MPC_THR_HOVER) > 0.52f && param_get(PARAM_MPC_THR_HOVER) < 0.66f,
              "Hover throttle was not learned/saved on disarm");
  TEST_ASSERT(!nan_detected, "Out-of-range PWM in ALT_HOLD hover-mismatch sim");
  TEST_ASSERT(entry_alt > 1.0f, "Pilot model failed to climb in STABILIZE");
  TEST_ASSERT(max_dev < 0.5f, "ALT_HOLD failed to hold height hands-off (>0.5 m deviation)");
  TEST_PASS("ALT_HOLD Hands-Off Hold with Unknown Hover Throttle (62%)");
}

/* =========================================================================
 * TEST 10: FRAM Parameter Table Upgrade Keeps Existing Values
 * Older firmware stored fewer parameters. Booting the new firmware must keep
 * the user's tuned PID / calibration values and only default the new entries.
 * ========================================================================= */
static uint32_t sil_crc32(const uint8_t *p, size_t len) {
  uint32_t crc = 0xFFFFFFFFU;
  for (size_t i = 0; i < len; i++) {
    crc ^= p[i];
    for (int j = 0; j < 8; j++) crc = (crc & 1U) ? ((crc >> 1) ^ 0xEDB88320U) : (crc >> 1);
  }
  return ~crc;
}

static void test_param_table_upgrade(void) {
  sil_fram_reset();
  param_mgr_init();
  param_set(PARAM_MC_ROLLRATE_P, 0.321f);
  param_set(PARAM_FLT_MODE3, 1.0f);
  param_save_all();

  /* Rewrite the stored table as if written by the previous firmware (fewer entries) */
  const uint16_t old_count = (uint16_t)PARAM_MPC_THR_HOVER;
  uint8_t *tbl = &sil_fram_mem[FRAM_ADDR_PARAMS_TABLE];
  memcpy(&tbl[4], &old_count, 2);
  size_t body = 8U + (size_t)old_count * 4U;
  uint32_t crc = sil_crc32(tbl, body);
  memcpy(&tbl[body], &crc, 4);

  param_set(PARAM_MC_ROLLRATE_P, 0.999f); /* RAM garbage that must be overwritten by FRAM */
  param_mgr_init();
  TEST_ASSERT(fabsf(param_get(PARAM_MC_ROLLRATE_P) - 0.321f) < 1e-5f, "Old MC_RR_P lost on upgrade");
  TEST_ASSERT(fabsf(param_get(PARAM_FLT_MODE3) - 1.0f) < 1e-5f, "Old FLT_MODE3 lost on upgrade");
  TEST_ASSERT(fabsf(param_get(PARAM_MPC_Z_VEL_P) - 4.0f) < 1e-5f, "New param did not take default");

  /* Upgraded table must now be stored with the full count */
  param_mgr_init();
  TEST_ASSERT(fabsf(param_get(PARAM_MC_ROLLRATE_P) - 0.321f) < 1e-5f, "Upgraded table not persisted");
  TEST_PASS("FRAM Param Table Upgrade (old count -> new count, values preserved)");
}

/* =========================================================================
 * TEST 11: MAVLink PARAM_SET persistence + MAV_CMD_PREFLIGHT_STORAGE
 * Field bug: PARAM_SET from WiFi/GCS only changed RAM, values were lost on
 * reboot, and PREFLIGHT_STORAGE was answered UNSUPPORTED.
 * ========================================================================= */
extern uint8_t sil_telem_rx[2048]; extern size_t sil_telem_rx_len, sil_telem_rx_pos;
extern uint8_t sil_telem_tx[16384]; extern size_t sil_telem_tx_len;

static void sil_mav_push(uint32_t msgid, const uint8_t *pl, uint8_t len) {
  static uint8_t gcs_seq = 0;
  uint8_t pkt[MAVLINK_V2_MAX_PACKET_LEN];
  size_t n = mavlink_v2_pack(pkt, 255, 190, &gcs_seq, msgid, pl, len);
  memcpy(&sil_telem_rx[sil_telem_rx_len], pkt, n);
  sil_telem_rx_len += n;
}
static void sil_mav_param_set(const char *name, float v) {
  uint8_t p[23]; memset(p, 0, sizeof(p));
  memcpy(&p[0], &v, 4); p[4] = 1; p[5] = 1; strncpy((char *)&p[6], name, 16); p[22] = 9;
  sil_mav_push(MAV_MSG_ID_PARAM_SET, p, sizeof(p));
}
static void sil_mav_storage(float action) {
  uint8_t p[33]; memset(p, 0, sizeof(p));
  memcpy(&p[0], &action, 4); uint16_t cmd = MAV_CMD_PREFLIGHT_STORAGE; memcpy(&p[28], &cmd, 2); p[30] = 1; p[31] = 1;
  sil_mav_push(MAV_MSG_ID_COMMAND_LONG, p, sizeof(p));
}
/* Polls the service for `ms` and returns the last COMMAND_ACK result (-1 if none) */
static int sil_mav_run(uint32_t ms) {
  int ack = -1;
  for (uint32_t t = 0; t < ms; t += 20) {
    sil_telem_tx_len = 0;
    mavlink_service_poll_50hz(sil_sim_time_ms);
    mavlink_v2_parser_t pr; mavlink_v2_parser_init(&pr); mavlink_v2_msg_t m;
    for (size_t i = 0; i < sil_telem_tx_len; i++) {
      if (mavlink_v2_parse_char(&pr, sil_telem_tx[i], &m) && m.msgid == MAV_MSG_ID_COMMAND_ACK) ack = m.payload[2];
    }
    sil_advance_time_ms(20);
  }
  return ack;
}

static void test_mavlink_param_persistence(void) {
  sil_fram_reset();
  param_mgr_init();
  mavlink_service_init();
  sil_telem_rx_len = sil_telem_rx_pos = 0;

  /* 1. PARAM_SET -> RAM immediately, live-apply bit set, FRAM written after debounce */
  sil_mav_param_set("MC_RR_P", 0.234f);
  sil_mav_run(20);
  TEST_ASSERT(fabsf(param_get(PARAM_MC_ROLLRATE_P) - 0.234f) < 1e-6f, "PARAM_SET not applied in RAM");
  uint64_t chg = mavlink_service_take_param_changes();
  TEST_ASSERT((chg & (1ULL << PARAM_MC_ROLLRATE_P)) != 0U, "PARAM_SET not flagged for live apply (main loop)");
  sil_mav_run(800);
  mavlink_service_stats_t st; mavlink_service_get_stats(&st);
  TEST_ASSERT(st.param_save_ok >= 1U && !st.param_save_pending, "Deferred FRAM save did not run");

  /* 2. Reboot -> value survives */
  param_set(PARAM_MC_ROLLRATE_P, 0.999f);
  param_mgr_init();
  TEST_ASSERT(fabsf(param_get(PARAM_MC_ROLLRATE_P) - 0.234f) < 1e-6f, "PARAM_SET lost after reboot");

  /* 3. Burst of 20 PARAM_SETs (slider drag) -> coalesced into very few FRAM writes */
  mavlink_service_get_stats(&st); uint32_t saves_before = st.param_save_ok;
  for (int i = 0; i < 20; i++) { sil_mav_param_set("MC_PR_P", 0.10f + 0.005f * (float)i); sil_mav_run(40); }
  sil_mav_run(800);
  mavlink_service_get_stats(&st);
  TEST_ASSERT(st.param_save_ok - saves_before <= 2U, "PARAM_SET burst not coalesced");
  TEST_ASSERT(fabsf(param_get(PARAM_MC_PITCHRATE_P) - 0.195f) < 1e-5f, "Last PARAM_SET of burst not kept");

  /* 4. Out-of-range value is clamped and the clamped value is what is stored */
  sil_mav_param_set("MC_RR_P", 50.0f); sil_mav_run(800);
  TEST_ASSERT(fabsf(param_get(PARAM_MC_ROLLRATE_P) - 1.0f) < 1e-6f, "PARAM_SET not clamped to max");

  /* 5. PREFLIGHT_STORAGE 0 (read): discards unsaved RAM edit */
  param_set(PARAM_MC_YAW_P, 7.7f);  /* RAM-only change (e.g. CLI param_set without save) */
  sil_mav_storage(0.0f);
  TEST_ASSERT(sil_mav_run(20) == MAV_RESULT_ACCEPTED, "STORAGE read not ACCEPTED");
  TEST_ASSERT(fabsf(param_get(PARAM_MC_YAW_P) - 2.5f) < 1e-6f, "STORAGE read did not reload FRAM");

  /* 6. PREFLIGHT_STORAGE 1 (write): immediate save */
  param_set(PARAM_MC_YAW_P, 3.3f);
  sil_mav_storage(1.0f);
  TEST_ASSERT(sil_mav_run(20) == MAV_RESULT_ACCEPTED, "STORAGE write not ACCEPTED");
  param_set(PARAM_MC_YAW_P, 9.9f); param_mgr_init();
  TEST_ASSERT(fabsf(param_get(PARAM_MC_YAW_P) - 3.3f) < 1e-6f, "STORAGE write not persisted");

  /* 7. PREFLIGHT_STORAGE 0/2 refused while armed (no gain jumps in flight) */
  safety_init();
  TEST_ASSERT(safety_force_arm() && safety_is_armed(), "SIL could not arm for the armed-guard check");
  sil_mav_storage(2.0f);
  int ack_armed = sil_mav_run(20);
  safety_disarm();
  TEST_ASSERT(ack_armed == MAV_RESULT_DENIED, "STORAGE reset must be DENIED while armed");
  TEST_ASSERT(fabsf(param_get(PARAM_MC_YAW_P) - 3.3f) < 1e-6f, "Params changed despite DENIED");

  /* 8. PREFLIGHT_STORAGE 2 (reset defaults) when disarmed */
  sil_mav_storage(2.0f);
  TEST_ASSERT(sil_mav_run(20) == MAV_RESULT_ACCEPTED, "STORAGE reset not ACCEPTED");
  param_mgr_init();
  TEST_ASSERT(fabsf(param_get(PARAM_MC_YAW_P) - 2.5f) < 1e-6f, "STORAGE reset not persisted");

  /* 9. FRAM failure -> FAILED ack, never ACCEPTED */
  sil_fram_ok = false;
  sil_mav_storage(1.0f);
  int ack_fail = sil_mav_run(20);
  sil_fram_ok = true;
  TEST_ASSERT(ack_fail == MAV_RESULT_FAILED, "STORAGE write with dead FRAM must report FAILED");

  TEST_PASS("MAVLink PARAM_SET -> FRAM persistence + PREFLIGHT_STORAGE (read/write/reset, armed guard)");
}

int main(void) {
  printf("================================================================\n");
  printf("  PIXHAWK 2.4.8 FIRMWARE HOST-SIL ADVERSARIAL VERIFICATION\n");
  printf("================================================================\n");

  test_fram_and_param_mgr();
  test_rc_input_flysky_and_adversarial();
  test_safety_supervisor();
  test_cli_and_nonblocking_usb();
  test_closed_loop_flight_stack();
  test_freeze_and_nan_regression();
  test_compass_drift_regression();
  test_gps_no_runaway_regression();
  test_alt_hold_hover_mismatch();
  test_param_table_upgrade();
  test_mavlink_param_persistence();

  printf("================================================================\n");
  printf("  SUMMARY: %d PASSED, %d FAILED\n", g_pass, g_fail);
  printf("================================================================\n");
  return (g_fail == 0) ? 0 : 1;
}

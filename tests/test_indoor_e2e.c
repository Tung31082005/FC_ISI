#include <stdio.h>
#include <assert.h>
#include <math.h>
#include <string.h>

#include "ch.h"
#include "hal.h"
#include "param_mgr.h"
#include "rc_input.h"
#include "px4io.h"
#include "mpu6000.h"
#include "safety.h"
#include "flight_controller.h"
#include "mahony_ahrs.h"
#include "estimation/altitude/altitude_kf.h"

extern void sil_advance_time_ms(uint32_t ms);
extern px4io_status_t sil_io_status;
extern mpu6000_data_t sil_mpu_data;

static rc_input_data_t sil_rc_data;
void rc_input_get_data(rc_input_data_t *out) {
  if (out != NULL) *out = sil_rc_data;
}

/* Minimal battery stub check */
static void setup_healthy_system(void) {
  param_mgr_init();
  param_set(PARAM_CBRK_IO_SAFETY, 22027.0f);
  sil_io_status.online = true;
  sil_io_status.safety_off = true;
  sil_mpu_data.healthy = true;
  memset(&sil_rc_data, 0, sizeof(sil_rc_data));
  sil_rc_data.active = true;
  sil_rc_data.status = RC_STATUS_OK;
  sil_rc_data.throttle = 0.0f;
  sil_rc_data.arm_switch = RC_SWITCH_HIGH;
  sil_rc_data.mode_switch = RC_SWITCH_LOW; /* STABILIZE */

  safety_init();
  flight_controller_init();
}

int main(void) {
  ahrs_state_t ahrs;
  memset(&ahrs, 0, sizeof(ahrs));
  ahrs.q.q0 = 1.0f;

  altitude_state_t alt;
  memset(&alt, 0, sizeof(alt));
  alt.height_m = 1.5f;
  alt.climb_rate_ms = 0.0f;
  alt.accel_z_ned = 0.0f;
  alt.healthy = true;

  /* Scenario A: RC Lost on Ground -> Disarm immediately */
  setup_healthy_system();
  assert(safety_force_arm() && safety_is_armed());
  flight_controller_update_outer_loop(&sil_rc_data, &ahrs, &alt, safety_is_armed(), 0.02f);
  assert(flight_controller_is_landed());

  sil_rc_data.active = false;
  sil_rc_data.status = RC_STATUS_FAILSAFE;
  safety_update();
  assert(!safety_is_armed());
  assert(safety_get_state() == SAFETY_STATE_FAILSAFE);
  printf("[PASS] E2E Scenario A: RC Lost on Ground -> Immediate Disarm\n");

  /* Scenario B: RC Lost In-Air -> Auto-Land -> Touchdown Auto-Disarm */
  setup_healthy_system();
  assert(safety_force_arm() && safety_is_armed());
  sil_rc_data.throttle = 0.55f;
  for (int i = 0; i < 15; i++) {
    sil_advance_time_ms(20);
    flight_controller_update_outer_loop(&sil_rc_data, &ahrs, &alt, safety_is_armed(), 0.02f);
    safety_update();
  }
  assert(!flight_controller_is_landed());

  /* Drop RC in mid-air */
  sil_rc_data.active = false;
  sil_rc_data.status = RC_STATUS_TIMEOUT;
  sil_rc_data.throttle = 0.0f;
  sil_advance_time_ms(20);
  safety_update();
  assert(safety_is_armed());
  assert(safety_is_failsafe_landing());
  assert(safety_get_state() == SAFETY_STATE_FAILSAFE_LAND);

  flight_controller_update_outer_loop(&sil_rc_data, &ahrs, &alt, safety_is_armed(), 0.02f);
  flight_controller_status_t fc_st;
  flight_controller_get_status(&fc_st);
  assert(fc_st.target_thrust > 0.25f); /* Controlled descent, NOT 0.0 free-fall */

  /* Touch floor (vz = 0.0) and wait up to 6s for Auto-Disarm */
  for (int i = 0; i < 300 && safety_is_armed(); i++) {
    sil_advance_time_ms(20);
    flight_controller_update_outer_loop(&sil_rc_data, &ahrs, &alt, safety_is_armed(), 0.02f);
    safety_update();
  }
  assert(!safety_is_armed());
  assert(!safety_is_failsafe_landing());
  assert(safety_get_state() == SAFETY_STATE_FAILSAFE);
  printf("[PASS] E2E Scenario B: RC Lost In-Air -> Auto-Land -> Touchdown Auto-Disarm\n");

  /* Scenario C: RC Recovers Mid-Air with 400ms Hysteresis */
  setup_healthy_system();
  assert(safety_force_arm());
  sil_rc_data.throttle = 0.55f;
  for (int i = 0; i < 15; i++) {
    sil_advance_time_ms(20);
    flight_controller_update_outer_loop(&sil_rc_data, &ahrs, &alt, safety_is_armed(), 0.02f);
    safety_update();
  }
  sil_rc_data.active = false;
  sil_rc_data.status = RC_STATUS_FAILSAFE;
  sil_advance_time_ms(20);
  safety_update();
  assert(safety_is_failsafe_landing());

  /* RC returns for 200ms -> must STILL stay in Auto-Land (hysteresis < 400ms) */
  sil_rc_data.active = true;
  sil_rc_data.status = RC_STATUS_OK;
  for (int i = 0; i < 10; i++) {
    sil_advance_time_ms(20);
    safety_update();
  }
  assert(safety_is_failsafe_landing());

  /* Another 240ms (total 440ms >= 400ms) -> must recover to ARMED */
  for (int i = 0; i < 12; i++) {
    sil_advance_time_ms(20);
    safety_update();
  }
  assert(safety_is_armed());
  assert(!safety_is_failsafe_landing());
  assert(safety_get_state() == SAFETY_STATE_ARMED);
  printf("[PASS] E2E Scenario C: RC Recovery Mid-Air (400ms Hysteresis)\n");

  /* Scenario D: 20s Auto-Land Timeout Protection */
  sil_rc_data.active = false;
  sil_rc_data.status = RC_STATUS_TIMEOUT;
  sil_advance_time_ms(20);
  safety_update();
  assert(safety_is_failsafe_landing());
  alt.climb_rate_ms = -0.50f; /* Still descending, never touches floor */
  for (int i = 0; i < 1005 && safety_is_armed(); i++) {
    sil_advance_time_ms(20);
    flight_controller_update_outer_loop(&sil_rc_data, &ahrs, &alt, safety_is_armed(), 0.02f);
    safety_update();
  }
  assert(!safety_is_armed());
  assert(!safety_is_failsafe_landing());
  printf("[PASS] E2E Scenario D: 20s Auto-Land Timeout Disarm\n");

  printf("ALL 4 E2E SAFETY + FLIGHT_CONTROLLER TESTS PASSED!\n");
  return 0;
}

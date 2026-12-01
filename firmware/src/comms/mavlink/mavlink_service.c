/**
 * @file    mavlink_service.c
 * @brief   MAVLink v2 Telemetry & Command Service Implementation (Zero-Heap, Non-Blocking).
 */

#include "mavlink_service.h"
#include "mavlink_v2.h"
#include "telemetry.h"
#include "param_mgr.h"
#include "safety.h"
#include "flight_controller.h"
#include "mahony_ahrs.h"
#include "altitude_kf.h"
#include "gps.h"
#include "battery.h"
#include "rc_input.h"
#include "quaternion.h"
#include "ch.h"
#include "hal.h"
#include <math.h>
#include <string.h>

#define MAV_SYS_ID          1U
#define MAV_COMP_ID         1U
#define PARAMS_PER_CYCLE    2U      /* 2 x 37 B per 20 ms = 3.7 kB/s while listing */
#define PARAM_SAVE_DELAY_MS 500U    /* coalesce bursts of PARAM_SET into one FRAM write */
#define PARAM_SAVE_RETRY_MS 1000U

_Static_assert(PARAM_COUNT <= 64, "param change bitmask holds at most 64 parameters");

static mavlink_v2_parser_t parser;
static uint8_t             tx_seq = 0U;
static uint32_t            tick_50hz = 0U;
static uint32_t            tx_pkt_count = 0U;
static bool                param_stream_active = false;
static uint16_t            param_stream_idx = 0U;

/* --- Parameter persistence state ---
 * PARAM_SET only changes RAM immediately; the FRAM write is deferred so a GCS
 * slider that sends 20 PARAM_SETs per second costs one FRAM write, not 20.
 * The side effects (PID gains, calibration, trims) are applied by the main
 * loop via mavlink_service_take_param_changes() so flight-controller state is
 * only touched from its own thread. */
static uint64_t            param_changed_mask = 0U;   /* protected by chSysLock */
static bool                param_save_pending = false;
static systime_t           param_save_due = 0;
static uint32_t            param_save_ok = 0U;
static uint32_t            param_save_fail = 0U;
static uint32_t            tx_dropped = 0U;

static void mark_param_changed(uint16_t id) {
  chSysLock();
  param_changed_mask |= (1ULL << id);
  chSysUnlock();
}

static void mark_all_params_changed(void) {
  chSysLock();
  param_changed_mask = (PARAM_COUNT >= 64) ? ~0ULL : ((1ULL << PARAM_COUNT) - 1ULL);
  chSysUnlock();
}

static void schedule_param_save(uint32_t delay_ms) {
  param_save_pending = true;
  param_save_due = chTimeAddX(chVTGetSystemTimeX(), TIME_MS2I(delay_ms));
}

static void service_param_save(void) {
  if (!param_save_pending) return;
  if (chTimeDiffX(param_save_due, chVTGetSystemTimeX()) > TIME_MS2I(60000)) {
    return; /* deadline not reached yet (diff wrapped => due is in the future) */
  }
  if (param_save_all()) {
    param_save_pending = false;
    param_save_ok++;
  } else {
    param_save_fail++;
    schedule_param_save(PARAM_SAVE_RETRY_MS); /* FRAM busy/absent: retry later */
  }
}

static void send_pkt(const uint8_t *buf, size_t len) {
  if (len == 0U) return;
  /* Never queue a partial frame: if the TELEM1 TX queue cannot take the whole
   * packet, drop it entirely. A truncated frame desynchronises the receiver
   * (ESP32 / GCS) and corrupts the following packets as well. */
  chSysLock();
  size_t room = (size_t)oqGetEmptyI(&SD2.oqueue);
  chSysUnlock();
  if (room < len) {
    tx_dropped++;
    return;
  }
  telemetry_write(TELEM_PORT_1, buf, len);
  tx_pkt_count++;
}

static void handle_param_set(const mavlink_v2_msg_t *msg) {
  mavlink_param_set_t ps;
  if (!mavlink_v2_decode_param_set(msg, &ps)) {
    return;
  }
  if (ps.target_system != 0U && ps.target_system != MAV_SYS_ID) {
    return;
  }
  if (!isfinite(ps.param_value)) {
    return;
  }

  int idx = param_find_by_name(ps.param_id);
  if (idx < 0 || idx >= (int)PARAM_COUNT) {
    return; /* unknown name: no reply, GCS will time out (MAVLink param protocol) */
  }

  /* 1. RAM: param_set() clamps to [min, max] */
  param_set((param_id_t)idx, ps.param_value);
  /* 2. Live effect: applied by the main loop (cli_apply_param) */
  mark_param_changed((uint16_t)idx);
  /* 3. Persistence: deferred FRAM write (coalesced) */
  schedule_param_save(PARAM_SAVE_DELAY_MS);

  /* 4. Echo the value actually stored (after clamping) - required by the protocol */
  uint8_t tx_buf[MAVLINK_V2_MAX_PACKET_LEN];
  size_t n = mavlink_v2_encode_param_value(
      tx_buf, MAV_SYS_ID, MAV_COMP_ID, &tx_seq,
      param_get_name((param_id_t)idx), param_get((param_id_t)idx), MAV_PARAM_TYPE_REAL32,
      (uint16_t)PARAM_COUNT, (uint16_t)idx);
  send_pkt(tx_buf, n);
}

/**
 * MAV_CMD_PREFLIGHT_STORAGE (245), param1:
 *   0 = read all parameters from FRAM (discard unsaved RAM changes)
 *   1 = write all parameters to FRAM now
 *   2 = reset all parameters to factory defaults and write them
 * Read/reset are refused while armed (they would change gains mid-flight).
 */
static uint8_t handle_preflight_storage(float param1) {
  int action = (int)lroundf(param1);
  bool armed = safety_is_armed();

  if (action == 1) {
    param_save_pending = false;
    if (param_save_all()) {
      param_save_ok++;
      return MAV_RESULT_ACCEPTED;
    }
    param_save_fail++;
    return MAV_RESULT_FAILED;
  }
  if (action == 0 || action == 2) {
    if (armed) {
      return MAV_RESULT_DENIED;
    }
    bool ok = (action == 0) ? param_reload() : param_reset_defaults();
    if (!ok) {
      return MAV_RESULT_FAILED;
    }
    param_save_pending = false;
    mark_all_params_changed();
    param_stream_active = true; /* push the new values back to the GCS */
    param_stream_idx = 0U;
    return MAV_RESULT_ACCEPTED;
  }
  return MAV_RESULT_UNSUPPORTED;
}

static void handle_command_long(const mavlink_v2_msg_t *msg) {
  mavlink_command_long_t cmd;
  if (!mavlink_v2_decode_command_long(msg, &cmd)) {
    return;
  }

  uint8_t result = MAV_RESULT_UNSUPPORTED;

  if (cmd.command == MAV_CMD_PREFLIGHT_STORAGE) {
    result = handle_preflight_storage(cmd.param[0]);
  } else if (cmd.command == MAV_CMD_COMPONENT_ARM_DISARM) {
    if (cmd.param[0] > 0.5f) {
      safety_prearm_error_t err = PREARM_OK;
      if (safety_arm(&err)) {
        result = MAV_RESULT_ACCEPTED;
      } else {
        result = MAV_RESULT_TEMPORARILY_REJECTED;
      }
    } else {
      safety_disarm();
      result = MAV_RESULT_ACCEPTED;
    }
  } else if (cmd.command == MAV_CMD_NAV_LAND) {
    if (safety_request_autoland()) {
      result = MAV_RESULT_ACCEPTED;
    } else {
      result = MAV_RESULT_TEMPORARILY_REJECTED;
    }
  }

  uint8_t tx_buf[MAVLINK_V2_MAX_PACKET_LEN];
  size_t n = mavlink_v2_encode_command_ack(
      tx_buf, MAV_SYS_ID, MAV_COMP_ID, &tx_seq, cmd.command, result);
  send_pkt(tx_buf, n);
}

static void process_rx(void) {
  uint8_t rx_buf[64];
  size_t n = telemetry_read(TELEM_PORT_1, rx_buf, sizeof(rx_buf), TIME_IMMEDIATE);
  mavlink_v2_msg_t msg;

  for (size_t i = 0U; i < n; i++) {
    if (mavlink_v2_parse_char(&parser, rx_buf[i], &msg)) {
      if (msg.msgid == MAV_MSG_ID_PARAM_REQUEST_LIST) {
        param_stream_active = true;
        param_stream_idx = 0U;
      } else if (msg.msgid == MAV_MSG_ID_PARAM_SET) {
        handle_param_set(&msg);
      } else if (msg.msgid == MAV_MSG_ID_COMMAND_LONG) {
        handle_command_long(&msg);
      }
    }
  }
}

static void step_param_stream(void) {
  if (!param_stream_active) return;

  uint8_t tx_buf[MAVLINK_V2_MAX_PACKET_LEN];
  for (uint8_t k = 0U; k < PARAMS_PER_CYCLE; k++) {
    if (param_stream_idx >= (uint16_t)PARAM_COUNT) {
      param_stream_active = false;
      break;
    }
    const param_entry_t *entry = param_get_entry((param_id_t)param_stream_idx);
    if (entry != NULL && entry->name != NULL) {
      size_t n = mavlink_v2_encode_param_value(
          tx_buf, MAV_SYS_ID, MAV_COMP_ID, &tx_seq,
          entry->name, entry->val, MAV_PARAM_TYPE_REAL32,
          (uint16_t)PARAM_COUNT, param_stream_idx);
      send_pkt(tx_buf, n);
    }
    param_stream_idx++;
    if (param_stream_idx >= (uint16_t)PARAM_COUNT) {
      param_stream_active = false;
      break;
    }
  }
}

void mavlink_service_init(void) {
  mavlink_v2_parser_init(&parser);
  tx_seq = 0U;
  tick_50hz = 0U;
  tx_pkt_count = 0U;
  param_stream_active = false;
  param_stream_idx = 0U;
}

void mavlink_service_poll_50hz(uint32_t uptime_ms) {
  uint8_t tx_buf[MAVLINK_V2_MAX_PACKET_LEN];

  /* 1. Non-blocking RX & Command handling */
  process_rx();

  /* 2. Paced Parameter Streaming (2 params / 20ms) */
  step_param_stream();

  /* 2b. Deferred FRAM write of hot-tuned parameters */
  service_param_save();

  /* 25 Hz (phase 0/2): ATTITUDE_TARGET (#83) - setpoints for GCS tuning plots */
  if ((tick_50hz % 2U) == 0U) {
    flight_controller_status_t fc;
    flight_controller_get_status(&fc);
    quaternion_t qsp;
    quat_from_euler(&qsp, fc.target_roll_deg * 0.0174532925f,
                    fc.target_pitch_deg * 0.0174532925f,
                    fc.target_yaw_deg * 0.0174532925f);
    const float q[4] = {qsp.q0, qsp.q1, qsp.q2, qsp.q3};
    size_t n = mavlink_v2_encode_attitude_target(
        tx_buf, MAV_SYS_ID, MAV_COMP_ID, &tx_seq, uptime_ms, q,
        fc.target_rate_sp[0], fc.target_rate_sp[1], fc.target_rate_sp[2],
        fc.target_thrust);
    send_pkt(tx_buf, n);
  }

  /* 10 Hz (phase 2): SERVO_OUTPUT_RAW (#36) - motor commands M1..M4 */
  if ((tick_50hz % 5U) == 2U) {
    flight_controller_status_t fc;
    flight_controller_get_status(&fc);
    size_t n = mavlink_v2_encode_servo_output_raw(
        tx_buf, MAV_SYS_ID, MAV_COMP_ID, &tx_seq, uptime_ms * 1000U, fc.motor_pwm);
    send_pkt(tx_buf, n);
  }

  /* 3. Tiered Rate Scheduler (Staggered phases to avoid UART TX bursts @ 57600 bps) */
  /* 1 Hz: HEARTBEAT (#0) */
  if ((tick_50hz % 50U) == 0U) {
    flight_controller_status_t fc;
    rc_input_data_t rc;
    flight_controller_get_status(&fc);
    rc_input_get_data(&rc);
    uint8_t base_mode = MAV_MODE_FLAG_CUSTOM_MODE_EN |
                        (rc.active ? MAV_MODE_FLAG_MANUAL_INPUT_EN : 0U) |
                        (fc.is_armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0U);
    uint8_t sys_state = fc.is_armed ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY;
    size_t n = mavlink_v2_encode_heartbeat(
        tx_buf, MAV_SYS_ID, MAV_COMP_ID, &tx_seq,
        (uint32_t)fc.mode, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_GENERIC,
        base_mode, sys_state);
    send_pkt(tx_buf, n);
  }

  /* 50 Hz: ATTITUDE (#30) */
  {
    ahrs_state_t ahrs;
    if (mahony_ahrs_get_state(&ahrs)) {
      size_t n = mavlink_v2_encode_attitude(
          tx_buf, MAV_SYS_ID, MAV_COMP_ID, &tx_seq, uptime_ms,
          ahrs.euler.roll, ahrs.euler.pitch, ahrs.euler.yaw,
          ahrs.rates_body[0], ahrs.rates_body[1], ahrs.rates_body[2]);
      send_pkt(tx_buf, n);
    }
  }

  /* 10 Hz (staggered phase 1): GLOBAL_POSITION_INT (#33) */
  if ((tick_50hz % 5U) == 1U) {
    gps_data_t gps;
    ahrs_state_t ahrs;
    altitude_state_t alt;
    gps_get_data(&gps);
    bool have_ahrs = mahony_ahrs_get_state(&ahrs);
    bool have_alt = altitude_kf_get_state(&alt);
    float hdg = have_ahrs ? ahrs.yaw_deg : 0.0f;
    while (hdg < 0.0f) hdg += 360.0f;
    while (hdg >= 360.0f) hdg -= 360.0f;
    uint16_t hdg_cdeg = have_ahrs ? (uint16_t)(hdg * 100.0f) : 65535U;
    int32_t rel_mm = have_alt ? (int32_t)(alt.height_m * 1000.0f) : 0;
    size_t n = mavlink_v2_encode_global_position_int(
        tx_buf, MAV_SYS_ID, MAV_COMP_ID, &tx_seq, uptime_ms,
        gps.lat_raw_1e7, gps.lon_raw_1e7,
        (int32_t)(gps.altitude_msl_m * 1000.0f), rel_mm,
        (int16_t)(gps.vel_ned[0] * 100.0f),
        (int16_t)(gps.vel_ned[1] * 100.0f),
        (int16_t)(gps.vel_ned[2] * 100.0f),
        hdg_cdeg);
    send_pkt(tx_buf, n);
  }

  /* 10 Hz (staggered phase 3): VFR_HUD (#74) */
  if ((tick_50hz % 5U) == 3U) {
    ahrs_state_t ahrs;
    altitude_state_t alt;
    gps_data_t gps;
    rc_input_data_t rc;
    bool have_ahrs = mahony_ahrs_get_state(&ahrs);
    bool have_alt = altitude_kf_get_state(&alt);
    gps_get_data(&gps);
    rc_input_get_data(&rc);
    float hdg = have_ahrs ? ahrs.yaw_deg : 0.0f;
    if (hdg < 0.0f) hdg += 360.0f;
    uint16_t thr_pct = rc.active ? (uint16_t)(rc.throttle * 100.0f) : 0U;
    if (thr_pct > 100U) thr_pct = 100U;
    size_t n = mavlink_v2_encode_vfr_hud(
        tx_buf, MAV_SYS_ID, MAV_COMP_ID, &tx_seq,
        0.0f, gps.ground_speed_m_s, (int16_t)hdg, thr_pct,
        have_alt ? alt.height_m : 0.0f,
        have_alt ? alt.climb_rate_ms : 0.0f);
    send_pkt(tx_buf, n);
  }

  /* 2 Hz (staggered phase 3): SYS_STATUS (#1) */
  if ((tick_50hz % 25U) == 3U) {
    battery_data_t batt;
    battery_get_data(&batt);
    float v_clamped = (batt.voltage_v > 0.0f) ? batt.voltage_v : 0.0f;
    uint16_t mv = batt.connected ? (uint16_t)(v_clamped * 1000.0f) : 0U;
    int16_t ca = batt.connected ? (int16_t)(batt.current_a * 100.0f) : -1;
    int8_t rem = batt.connected ? (int8_t)batt.percentage : -1;
    uint32_t sens_mask = 0x07U; /* Gyro + Accel + Mag */
    size_t n = mavlink_v2_encode_sys_status(
        tx_buf, MAV_SYS_ID, MAV_COMP_ID, &tx_seq,
        sens_mask, sens_mask, sens_mask, 200U, mv, ca, rem);
    send_pkt(tx_buf, n);
  }

  /* 10 Hz (staggered phase 4): RC_CHANNELS (#65) */
  if ((tick_50hz % 5U) == 4U) {
    rc_input_data_t rc;
    rc_input_get_data(&rc);
    uint8_t rssi = (rc.rssi > 254U) ? 254U : (uint8_t)rc.rssi;
    size_t n = mavlink_v2_encode_rc_channels(
        tx_buf, MAV_SYS_ID, MAV_COMP_ID, &tx_seq,
        uptime_ms, rc.raw_pwm, rc.channel_count, rssi);
    send_pkt(tx_buf, n);
  }

  tick_50hz++;
}

void mavlink_service_get_stats(mavlink_service_stats_t *out) {
  if (out == NULL) return;
  out->tx_packets          = tx_pkt_count;
  out->rx_packets          = parser.rx_ok_count;
  out->rx_crc_errors       = parser.rx_crc_err_count;
  out->param_stream_active = param_stream_active;
  out->tx_dropped          = tx_dropped;
  out->param_save_ok       = param_save_ok;
  out->param_save_fail     = param_save_fail;
  out->param_save_pending  = param_save_pending;
}

uint64_t mavlink_service_take_param_changes(void) {
  chSysLock();
  uint64_t m = param_changed_mask;
  param_changed_mask = 0U;
  chSysUnlock();
  return m;
}
